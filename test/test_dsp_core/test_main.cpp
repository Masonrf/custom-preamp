#include <unity.h>
#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define NO_TRACED
#include "AudioTools/CoreAudio/AudioLogger.h"
#undef LOGD
#define LOGD(...)
#include "AudioTools.h"
#include "AudioTools/CoreAudio/Analysis/QualityAnalysisStream.h"

#include "config.h"
#include "stereo_asrc.h"
#include "telemetry.h"
#include "../../src/host/audio/spsc_ring.h"

#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include "../../src/host/audio/spdif_input_esp32.h"
#include "../../src/host/audio/spdif_input_esp32.cpp"
#endif

namespace {

using namespace audio_tools;

// Exact Goertzel DFT tone magnitude in dBFS (0 dBFS = peak int32 full scale = 2^31 - 1)
double measureToneDbfs(const int32_t* interleaved, size_t frames, int ch, double sr, double freqHz) {
    if (frames < 16u) return -140.0;
    const double k     = (freqHz * static_cast<double>(frames)) / sr;
    const double omega = (2.0 * M_PI * k) / static_cast<double>(frames);
    const double coeff = 2.0 * cos(omega);
    double s1 = 0.0, s2 = 0.0;
    // Hann window for clean leakage suppression even on non-integer cycles
    double winSum = 0.0;
    const double invNm1 = 1.0 / static_cast<double>(frames - 1u);
    for (size_t n = 0; n < frames; ++n) {
        const double w = 0.5 * (1.0 - cos(2.0 * M_PI * static_cast<double>(n) * invNm1));
        winSum += w;
        const double x = (static_cast<double>(interleaved[n * 2u + static_cast<size_t>(ch)]) / 2147483648.0) * w;
        const double s0 = x + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    const double real = s1 - s2 * cos(omega);
    const double imag = s2 * sin(omega);
    const double mag  = 2.0 * sqrt(real * real + imag * imag) / winSum;
    return (mag > 1e-10) ? (20.0 * log10(mag)) : -200.0;
}

// ---------------------------------------------------------------------------
// 1. TelemetryPacket binary ABI & WebSocket JS DataView offset contract
// ---------------------------------------------------------------------------
void test_telemetry_packet_layout_and_offsets() {
    TEST_ASSERT_EQUAL_UINT32(64u, sizeof(TelemetryPacket));
    TEST_ASSERT_EQUAL_UINT8(0x50u, TELEMETRY_MAGIC);
    TEST_ASSERT_EQUAL_UINT8(1u, TELEMETRY_VERSION);

    TEST_ASSERT_EQUAL_UINT32(0u,  offsetof(TelemetryPacket, magic));
    TEST_ASSERT_EQUAL_UINT32(1u,  offsetof(TelemetryPacket, version));
    TEST_ASSERT_EQUAL_UINT32(2u,  offsetof(TelemetryPacket, state_rev));
    TEST_ASSERT_EQUAL_UINT32(4u,  offsetof(TelemetryPacket, status_flags));
    TEST_ASSERT_EQUAL_UINT32(5u,  offsetof(TelemetryPacket, fft_source));
    TEST_ASSERT_EQUAL_UINT32(6u,  offsetof(TelemetryPacket, cpu_core0_pct));
    TEST_ASSERT_EQUAL_UINT32(7u,  offsetof(TelemetryPacket, cpu_core1_pct));
    TEST_ASSERT_EQUAL_UINT32(8u,  offsetof(TelemetryPacket, free_heap_bytes));
    TEST_ASSERT_EQUAL_UINT32(12u, offsetof(TelemetryPacket, meter_rms));
    TEST_ASSERT_EQUAL_UINT32(22u, offsetof(TelemetryPacket, meter_peak));
    TEST_ASSERT_EQUAL_UINT32(32u, offsetof(TelemetryPacket, fft_bins));
}

// ---------------------------------------------------------------------------
// 2. SpscByteRing wraparound, alignment, overflow safety & dual-core stress
// ---------------------------------------------------------------------------
void test_spsc_ring_wraparound_alignment_and_full_rejection() {
    static SpscByteRing<1024u> ring;
    TEST_ASSERT_TRUE(ring.beginPsram());
    TEST_ASSERT_TRUE(ring.ready());
    ring.consumerClear();
    TEST_ASSERT_EQUAL_UINT32(0u, ring.available());
    TEST_ASSERT_EQUAL_UINT32(1024u, ring.availableForWrite());

    uint8_t src[768];
    uint8_t dst[1024];
    for (size_t i = 0; i < sizeof(src); ++i) src[i] = static_cast<uint8_t>(i & 0xFFu);

    // Push 768 B; pushing another 512 B must fail atomically (all-or-nothing)
    TEST_ASSERT_TRUE(ring.push(src, 768u));
    TEST_ASSERT_FALSE(ring.push(src, 512u));
    TEST_ASSERT_EQUAL_UINT32(768u, ring.available());

    // Aligned pop (8-byte stereo frame alignment): request 500 B -> must pop 496 B
    const size_t popped1 = ring.popAligned(dst, 500u, 8u);
    TEST_ASSERT_EQUAL_UINT32(496u, popped1);
    TEST_ASSERT_EQUAL_MEMORY(src, dst, 496u);

    // Push 700 B to force wraparound across the 1024 B boundary
    uint8_t src2[700];
    for (size_t i = 0; i < sizeof(src2); ++i) src2[i] = static_cast<uint8_t>((i * 7u + 13u) & 0xFFu);
    TEST_ASSERT_TRUE(ring.push(src2, 700u));
    TEST_ASSERT_EQUAL_UINT32(272u + 700u, ring.available());

    // Drain remainder of first block + wrapped second block (8-byte aligned: 968 B)
    const size_t popped2 = ring.popAligned(dst, 1024u, 8u);
    TEST_ASSERT_EQUAL_UINT32(968u, popped2);
    TEST_ASSERT_EQUAL_MEMORY(src + 496u, dst, 272u);
    TEST_ASSERT_EQUAL_MEMORY(src2, dst + 272u, 696u);

    ring.consumerClear();
    TEST_ASSERT_EQUAL_UINT32(0u, ring.available());
}

struct DualCoreStressCtx {
    SpscByteRing<8192u>   ring;
    std::atomic<bool>     prodDone{false};
    std::atomic<uint32_t> wordsSent{0};
    std::atomic<uint32_t> wordsVerified{0};
    std::atomic<uint32_t> mismatches{0};
};

void spscProducerTask(void* arg) {
    auto* ctx = static_cast<DualCoreStressCtx*>(arg);
    constexpr uint32_t kTotalWords = 65536u;  // 256 KB across cores
    uint32_t block[64];
    uint32_t seq = 0u;
    while (seq < kTotalWords) {
        for (uint32_t i = 0; i < 64u; ++i) {
            block[i] = (seq + i) ^ 0xA55A1234u;
        }
        while (!ctx->ring.push(reinterpret_cast<const uint8_t*>(block), sizeof(block))) {
            vTaskDelay(1);
        }
        seq += 64u;
        ctx->wordsSent.store(seq, std::memory_order_release);
    }
    ctx->prodDone.store(true, std::memory_order_release);
    vTaskDelete(nullptr);
}

void test_spsc_ring_dual_core_stress() {
    auto* ctx = new DualCoreStressCtx();
    TEST_ASSERT_NOT_NULL(ctx);
    TEST_ASSERT_TRUE(ctx->ring.beginPsram());

    // Spawn producer on Core 0 while Unity test runs on Core 1
    BaseType_t ok = xTaskCreatePinnedToCore(spscProducerTask, "ut_spsc_p", 3072, ctx, 3, nullptr, 0);
    TEST_ASSERT_EQUAL(pdPASS, ok);

    uint32_t rxBuf[128];
    uint32_t expectedSeq = 0u;
    const uint32_t startMs = millis();
    while (expectedSeq < 65536u && (millis() - startMs) < 5000u) {
        const size_t got = ctx->ring.popAligned(reinterpret_cast<uint8_t*>(rxBuf), sizeof(rxBuf), sizeof(uint32_t));
        const size_t words = got / sizeof(uint32_t);
        for (size_t i = 0; i < words; ++i) {
            const uint32_t want = expectedSeq ^ 0xA55A1234u;
            if (rxBuf[i] != want) {
                ctx->mismatches.fetch_add(1u, std::memory_order_relaxed);
            }
            ++expectedSeq;
        }
        if (got == 0u) {
            vTaskDelay(1);
        }
    }
    // Wait briefly for producer task to exit cleanly before deleting ctx
    while (!ctx->prodDone.load(std::memory_order_acquire) && (millis() - startMs) < 5000u) {
        vTaskDelay(1);
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    TEST_ASSERT_EQUAL_UINT32(65536u, expectedSeq);
    TEST_ASSERT_EQUAL_UINT32(0u, ctx->mismatches.load());
    delete ctx;
}

// ---------------------------------------------------------------------------
// 3. StereoAsrc (Cubic Hermite): rates, THD, stereo separation, drift & underflow
// ---------------------------------------------------------------------------
void runAsrcSineCheck(uint32_t inRate,
                      bool use16BitInput,
                      bool usePsram,
                      double freqL,
                      double freqR,
                      double dbLevel,
                      double maxThdDbc) {
    StereoAsrc asrc;
    TEST_ASSERT_TRUE(asrc.begin(1024u, inRate, AUDIO_SAMPLE_RATE, usePsram));
    TEST_ASSERT_FALSE(asrc.isPrimed());

    const double ampLin32 = pow(10.0, dbLevel / 20.0) * 2147483000.0;
    const double ampLin16 = pow(10.0, dbLevel / 20.0) * 32767.0;
    const double wL = 2.0 * M_PI * freqL / static_cast<double>(inRate);
    const double wR = 2.0 * M_PI * freqR / static_cast<double>(inRate);

    uint64_t inIdx = 0ull;
    static int32_t in32[256 * 2];
    static int16_t in16[256 * 2];
    static int32_t outBlock[256 * 2];

    auto feedFrames = [&](size_t frames) {
        size_t rem = frames;
        while (rem > 0u) {
            const size_t chunk = (rem > 256u) ? 256u : rem;
            if (use16BitInput) {
                for (size_t i = 0; i < chunk; ++i) {
                    in16[i * 2u + 0u] = static_cast<int16_t>(llround(ampLin16 * sin(wL * static_cast<double>(inIdx))));
                    in16[i * 2u + 1u] = static_cast<int16_t>(llround(ampLin16 * sin(wR * static_cast<double>(inIdx))));
                    ++inIdx;
                }
                asrc.writeStereo16(in16, chunk);
            } else {
                for (size_t i = 0; i < chunk; ++i) {
                    in32[i * 2u + 0u] = static_cast<int32_t>(llround(ampLin32 * sin(wL * static_cast<double>(inIdx))));
                    in32[i * 2u + 1u] = static_cast<int32_t>(llround(ampLin32 * sin(wR * static_cast<double>(inIdx))));
                    ++inIdx;
                }
                asrc.writeStereo(in32, chunk);
            }
            rem -= chunk;
        }
    };

    // Prime half-full (+margin)
    feedFrames(520u);
    TEST_ASSERT_TRUE(asrc.isPrimed());

    // Capture 4096 output frames after 1024-frame settle (~42.7 ms @ 96 kHz)
    constexpr size_t kSettleBlocks = 4u;
    constexpr size_t kMeasFrames   = 4096u;
    int32_t* cap = static_cast<int32_t*>(std::malloc(kMeasFrames * 2u * sizeof(int32_t)));
    TEST_ASSERT_NOT_NULL(cap);

    double exactFeedAccum = 0.0;
    const double framesPerOutBlock = 256.0 * static_cast<double>(inRate) / static_cast<double>(AUDIO_SAMPLE_RATE);
    size_t captured = 0u;
    for (size_t blk = 0; blk < kSettleBlocks + (kMeasFrames / 256u); ++blk) {
        exactFeedAccum += framesPerOutBlock;
        const size_t toFeed = static_cast<size_t>(exactFeedAccum);
        exactFeedAccum -= static_cast<double>(toFeed);
        if (toFeed > 0u) feedFrames(toFeed);

        TEST_ASSERT_TRUE(asrc.readStereo(outBlock, 256u));
        if (blk >= kSettleBlocks) {
            std::memcpy(cap + captured * 2u, outBlock, 256u * 2u * sizeof(int32_t));
            captured += 256u;
        }
    }

    const double fundL = measureToneDbfs(cap, captured, 0, AUDIO_SAMPLE_RATE, freqL);
    const double fundR = measureToneDbfs(cap, captured, 1, AUDIO_SAMPLE_RATE, freqR);
    const double h2L   = measureToneDbfs(cap, captured, 0, AUDIO_SAMPLE_RATE, freqL * 2.0) - fundL;
    const double h3L   = measureToneDbfs(cap, captured, 0, AUDIO_SAMPLE_RATE, freqL * 3.0) - fundL;
    const double xtalkL = measureToneDbfs(cap, captured, 0, AUDIO_SAMPLE_RATE, freqR);
    const double xtalkR = measureToneDbfs(cap, captured, 1, AUDIO_SAMPLE_RATE, freqL);

    std::free(cap);

    TEST_ASSERT_EQUAL_UINT32(0u, asrc.writeDrops());
    TEST_ASSERT_EQUAL_UINT32(0u, asrc.underflows());
    TEST_ASSERT_FLOAT_WITHIN(0.25f, static_cast<float>(dbLevel), static_cast<float>(fundL));
    TEST_ASSERT_FLOAT_WITHIN(0.25f, static_cast<float>(dbLevel), static_cast<float>(fundR));
    TEST_ASSERT_TRUE_MESSAGE(h2L < maxThdDbc, "ASRC H2 exceeded limit");
    TEST_ASSERT_TRUE_MESSAGE(h3L < maxThdDbc, "ASRC H3 exceeded limit");
    TEST_ASSERT_TRUE_MESSAGE(xtalkL < -95.0 && xtalkR < -95.0, "ASRC stereo crosstalk too high");
}

void test_asrc_48k_to_96k_sine_accuracy_and_thd() {
    runAsrcSineCheck(48000u, false, false, 1000.0, 2000.0, -6.0, -85.0);
}

void test_asrc_44k1_to_96k_fractional_ratio_and_write16() {
    // Exact Bluetooth A2DP path: 44.1 kHz / 16-bit -> 96 kHz / 32-bit
    runAsrcSineCheck(44100u, true, false, 1000.0, 1500.0, -6.0, -80.0);
}

void test_asrc_all_spdif_rates() {
    const uint32_t rates[] = {32000u, 44100u, 48000u, 88200u, 96000u};
    for (uint32_t r : rates) {
        runAsrcSineCheck(r, false, false, 1000.0, 2500.0, -12.0, -78.0);
    }
}

void test_asrc_drift_controller_tracks_ppm_skew() {
    // Test both +300 ppm (producer faster) and -300 ppm (producer slower)
    const double skews[] = {1.0003, 0.9997};
    for (double skew : skews) {
        StereoAsrc asrc;
        TEST_ASSERT_TRUE(asrc.begin(1024u, 48000u, AUDIO_SAMPLE_RATE, false));
        static int32_t zeros[256 * 2]{};
        static int32_t out[256 * 2];

        // Prime to 50%
        asrc.writeStereo(zeros, 256u);
        asrc.writeStereo(zeros, 256u);
        asrc.writeStereo(zeros, 16u);
        TEST_ASSERT_TRUE(asrc.isPrimed());

        double accum = 0.0;
        const double nominalPerBlock = 128.0 * skew;
        for (int blk = 0; blk < 2500; ++blk) {  // ~6.7 s simulated time for full PI convergence
            accum += nominalPerBlock;
            const size_t n = static_cast<size_t>(accum);
            accum -= static_cast<double>(n);
            if (n > 0u) asrc.writeStereo(zeros, n);
            TEST_ASSERT_TRUE(asrc.readStereo(out, 256u));
        }

        const float fill  = asrc.levelPercent();
        const float ratio = asrc.currentRatio();
        TEST_ASSERT_EQUAL_UINT32(0u, asrc.writeDrops());
        TEST_ASSERT_EQUAL_UINT32(0u, asrc.underflows());
        // Measured immediately after consuming a 128-frame block (12.5% of 1024-frame ring)
        TEST_ASSERT_TRUE_MESSAGE(fill >= 30.0f && fill <= 65.0f, "ASRC fill drifted outside 30..65%");
        if (skew > 1.0) {
            TEST_ASSERT_TRUE_MESSAGE(ratio > 1.00015f, "ASRC ratio did not increase for +300 ppm");
        } else {
            TEST_ASSERT_TRUE_MESSAGE(ratio < 0.99985f, "ASRC ratio did not decrease for -300 ppm");
        }
    }
}

void test_asrc_underflow_graceful_decay_and_reset() {
    StereoAsrc asrc;
    TEST_ASSERT_TRUE(asrc.begin(128u, 48000u, AUDIO_SAMPLE_RATE, false));

    // Fill constant DC (+0.5 FS) so we can verify smooth decay (not an instant jump to 0)
    int32_t dcIn[80 * 2];
    for (size_t i = 0; i < 80u * 2u; ++i) dcIn[i] = 1000000000;
    asrc.writeStereo(dcIn, 80u);
    TEST_ASSERT_TRUE(asrc.isPrimed());

    int32_t out[256 * 2];
    // First read drains all 80 frames (~160 out frames) and enters graceful decay on remaining ~96 frames
    TEST_ASSERT_TRUE(asrc.readStereo(out, 256u));
    TEST_ASSERT_GREATER_THAN_UINT32(0u, asrc.underflows());
    // End of block should have decayed well below initial 1e9, and step-to-step delta stays smooth
    TEST_ASSERT_LESS_THAN_INT32(500000000, std::abs(out[255 * 2]));
    int32_t maxStep = 0;
    for (size_t i = 1; i < 256u; ++i) {
        const int32_t d = std::abs(out[i * 2] - out[(i - 1u) * 2]);
        if (d > maxStep) maxStep = d;
    }
    TEST_ASSERT_LESS_THAN_INT32(150000000, maxStep);

    asrc.reset(48000u, AUDIO_SAMPLE_RATE);
    asrc.clearCounters();
    TEST_ASSERT_FALSE(asrc.isPrimed());
    TEST_ASSERT_EQUAL_UINT32(0u, asrc.availableFrames());
    TEST_ASSERT_EQUAL_UINT32(0u, asrc.underflows());
    TEST_ASSERT_EQUAL_UINT32(0u, asrc.writeDrops());
}

void test_asrc_psram_and_realtime_latency() {
    const bool hasPsram = psramFound();
    StereoAsrc asrc;
    TEST_ASSERT_TRUE(asrc.begin(1024u, 48000u, AUDIO_SAMPLE_RATE, hasPsram));

    static int32_t in[128 * 2];
    static int32_t out[256 * 2];
    for (size_t i = 0; i < 128u * 2u; ++i) in[i] = static_cast<int32_t>((i * 1234567) & 0x3FFFFFFF);
    for (int k = 0; k < 5; ++k) asrc.writeStereo(in, 128u);
    TEST_ASSERT_TRUE(asrc.isPrimed());

    constexpr int kBlocks = 50;
    const uint32_t t0 = micros();
    for (int b = 0; b < kBlocks; ++b) {
        asrc.writeStereo(in, 128u);
        asrc.readStereo(out, 256u);
    }
    const uint32_t avgUs = (micros() - t0) / static_cast<uint32_t>(kBlocks);
    Serial.printf("[BENCH] StereoAsrc 48k->96k (256 frm, psram=%d): %lu us/block\n",
                  hasPsram ? 1 : 0, static_cast<unsigned long>(avgUs));
    TEST_ASSERT_LESS_THAN_UINT32(500u, avgUs);
}

// ---------------------------------------------------------------------------
// 4. SPDIFHistogram BMC timing discovery across all 5 standard sample rates
// ---------------------------------------------------------------------------
#if defined(CONFIG_IDF_TARGET_ESP32S3)
void test_spdif_histogram_all_standard_rates() {
    constexpr uint32_t kRmtHz = 80000000u;
    const uint32_t rates[] = {32000u, 44100u, 48000u, 88200u, 96000u};

    for (uint32_t sr : rates) {
        SPDIFHistogram hist;
        hist.reset();
        // IEC 60958-1 BMC: 1 frame = 64 UI = 128 half-UI; 1T = 1/(128*fs), 2T = 2*1T, 3T = 3*1T
        const double t1 = static_cast<double>(kRmtHz) / (128.0 * static_cast<double>(sr));
        const uint32_t d1 = static_cast<uint32_t>(llround(t1));
        const uint32_t d2 = static_cast<uint32_t>(llround(t1 * 2.0));
        const uint32_t d3 = static_cast<uint32_t>(llround(t1 * 3.0));

        // Feed realistic BMC pulse mix (~60% 1T, ~30% 2T, ~10% 3T preambles) with +/-1 tick jitter
        for (int i = 0; i < 600; ++i) {
            hist.collectPulse(d1 + static_cast<uint32_t>((i % 3) - 1));
            hist.collectPulse(d1);
            hist.collectPulse(d2);
            if ((i % 4) == 0) hist.collectPulse(d3);
        }

        const bool ok = hist.analyzePulseTiming(kRmtHz);
        TEST_ASSERT_TRUE_MESSAGE(ok, "SPDIFHistogram failed to discover timing");
        TEST_ASSERT_EQUAL_UINT32(sr, hist.getTiming().detected_sample_rate);
    }
}
#endif

// ---------------------------------------------------------------------------
// 5. audio-tools InputMixer (1/4 weight) + VolumeStream (-80..0 dB) + QA Stream
// ---------------------------------------------------------------------------
class ConstBlockStream : public AudioStream {
public:
    void set(const int32_t* p, size_t bytes) {
        p_   = reinterpret_cast<const uint8_t*>(p);
        len_ = bytes;
        pos_ = 0u;
    }
    size_t readBytes(uint8_t* dst, size_t n) override {
        if (p_ == nullptr || pos_ >= len_) return 0u;
        size_t c = len_ - pos_;
        if (c > n) c = n;
        std::memcpy(dst, p_ + pos_, c);
        pos_ += c;
        return c;
    }
    int available() override { return static_cast<int>(len_ - pos_); }
private:
    const uint8_t* p_   = nullptr;
    size_t         len_ = 0u;
    size_t         pos_ = 0u;
};

class TestLogDbVol : public VolumeControl {
public:
    float getVolumeFactor(float norm) override {
        if (norm <= 0.0f) return 0.0f;
        if (norm >= 1.0f) return 1.0f;
        const float db = VOLUME_MIN_DB + norm * (VOLUME_MAX_DB - VOLUME_MIN_DB);
        return powf(10.0f, db / 20.0f);
    }
};

void test_volume_and_input_mixer_scaling() {
    constexpr size_t kFrames = 128u;
    constexpr int32_t kAmp   = 1000000000;  // ~-6.64 dBFS
    int32_t activeIn[kFrames * 2];
    int32_t silentIn[kFrames * 2]{};
    int32_t mixedOut[kFrames * 2]{};
    for (size_t i = 0; i < kFrames * 2; ++i) activeIn[i] = kAmp;

    ConstBlockStream s0, s1, s2, s3;
    s0.set(activeIn, sizeof(activeIn));
    s1.set(silentIn, sizeof(silentIn));
    s2.set(silentIn, sizeof(silentIn));
    s3.set(silentIn, sizeof(silentIn));

    InputMixer<int32_t> mixer;
    mixer.add(s0, 100);
    mixer.add(s1, 100);
    mixer.add(s2, 100);
    mixer.add(s3, 100);
    TEST_ASSERT_TRUE(mixer.begin(AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE)));

    // Single active input with 4 equal weights must yield exact 1/4 (-12.04 dB)
    const size_t got = mixer.readBytes(reinterpret_cast<uint8_t*>(mixedOut), sizeof(mixedOut));
    TEST_ASSERT_EQUAL_UINT32(sizeof(mixedOut), got);
    TEST_ASSERT_INT32_WITHIN(16, kAmp / 4, mixedOut[kFrames]);

    // VolumeStream with LogDbVolumeControl: 0.75 norm = -20 dB = 0.1x; 0.0 norm = hard mute (0)
    ConstBlockStream vIn;
    VolumeStream vol(vIn);
    TestLogDbVol logCtrl;
    auto vcfg = vol.defaultConfig();
    vcfg.sample_rate     = AUDIO_SAMPLE_RATE;
    vcfg.channels        = AUDIO_CHANNELS;
    vcfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    vcfg.allow_boost     = false;
    TEST_ASSERT_TRUE(vol.begin(vcfg));
    // Install custom VolumeControl AFTER begin() (begin() installs default SimulatedAudioPot)
    vol.setVolumeControl(logCtrl);

    vol.setVolume(0.75f, 0);  // -20 dB on L (0.1x)
    vol.setVolume(0.0f,  1);  // Hard mute on R (0.0x)
    int32_t volOut[kFrames * 2]{};
    // First block completes VolumeStream's 1-block linear de-zipper ramp; second block is steady-state
    for (int pass = 0; pass < 2; ++pass) {
        vIn.set(activeIn, sizeof(activeIn));
        TEST_ASSERT_EQUAL_UINT32(sizeof(volOut), vol.readBytes(reinterpret_cast<uint8_t*>(volOut), sizeof(volOut)));
    }
    TEST_ASSERT_INT32_WITHIN(500000, kAmp / 10, volOut[(kFrames - 1u) * 2u + 0u]);
    TEST_ASSERT_EQUAL_INT32(0, volOut[(kFrames - 1u) * 2u + 1u]);
}

void test_quality_analysis_stream_detectors() {
    QualityAnalysisStream qa;
    qa.setTonalityEnabled(false);
    qa.setNoiseFloorBlockSize(256);
    TEST_ASSERT_TRUE(qa.begin(AudioInfo(48000, 2, 32)));

    constexpr size_t kFrames = 512u;
    int32_t buf[kFrames * 2];
    const double w = 2.0 * M_PI * 1000.0 / 48000.0;
    const double amp = 0.25 * 2147483647.0;  // -12 dBFS

    // 1. Clean sine -> 0 clicks, 0 dropouts, 0 clips
    for (size_t i = 0; i < kFrames; ++i) {
        const int32_t v = static_cast<int32_t>(llround(amp * sin(w * static_cast<double>(i))));
        buf[i * 2u + 0u] = v;
        buf[i * 2u + 1u] = v;
    }
    qa.write(reinterpret_cast<const uint8_t*>(buf), sizeof(buf));
    TEST_ASSERT_EQUAL_UINT32(0u, qa.stats().click_count);
    TEST_ASSERT_EQUAL_UINT32(0u, qa.stats().dropout_count);
    TEST_ASSERT_EQUAL_UINT32(0u, qa.stats().clipping_count);

    // 2. Inject a single full-scale click impulse, a 16-frame silence dropout, and 8 clipped samples
    buf[50 * 2u] = INT32_MAX;
    for (size_t i = 120; i < 136; ++i) {
        buf[i * 2u + 0u] = 0;
        buf[i * 2u + 1u] = 0;
    }
    for (size_t i = 260; i < 268; ++i) {
        buf[i * 2u + 0u] = INT32_MAX;
        buf[i * 2u + 1u] = INT32_MAX;
    }
    qa.write(reinterpret_cast<const uint8_t*>(buf), sizeof(buf));
    TEST_ASSERT_GREATER_THAN_UINT32(0u, qa.stats().click_count);
    TEST_ASSERT_GREATER_THAN_UINT32(0u, qa.stats().dropout_count);
    TEST_ASSERT_GREATER_THAN_UINT32(0u, qa.stats().clipping_count);
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(400);
    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Error);

    UNITY_BEGIN();
    RUN_TEST(test_telemetry_packet_layout_and_offsets);
    RUN_TEST(test_spsc_ring_wraparound_alignment_and_full_rejection);
    RUN_TEST(test_spsc_ring_dual_core_stress);
    RUN_TEST(test_asrc_48k_to_96k_sine_accuracy_and_thd);
    RUN_TEST(test_asrc_44k1_to_96k_fractional_ratio_and_write16);
    RUN_TEST(test_asrc_all_spdif_rates);
    RUN_TEST(test_asrc_drift_controller_tracks_ppm_skew);
    RUN_TEST(test_asrc_underflow_graceful_decay_and_reset);
    RUN_TEST(test_asrc_psram_and_realtime_latency);
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    RUN_TEST(test_spdif_histogram_all_standard_rates);
#endif
    RUN_TEST(test_volume_and_input_mixer_scaling);
    RUN_TEST(test_quality_analysis_stream_detectors);
    UNITY_END();
}

void loop() {}
