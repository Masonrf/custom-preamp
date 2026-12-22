#pragma GCC optimize("O3")
#include "fft_processor.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>

#define NO_TRACED
#define USE_RESAMPLE_BUFFER false
#include "AudioTools/CoreAudio/AudioLogger.h"
#undef LOGD
#define LOGD(...)
#include "AudioTools.h"
#include "AudioTools/CoreAudio/AudioStreamsConverter.h"
#include "AudioTools/FFT/AudioRealFFT.h"

namespace {

using namespace audio_tools;

constexpr size_t   kBlockFrames       = 256u;  // Matches AudioEngine 96 kHz block size
constexpr size_t   kBlockSamples      = kBlockFrames * AUDIO_CHANNELS;

// 4096-pt @ 48 kHz mono requires 8192 contiguous stereo frames @ 96 kHz (32 blocks = 85.33 ms).
// Using 3 lock-free half-window PSRAM slots (3 x 4096 frames = 3 x 32 KB = 96 KB total) gives:
//   - 50% overlap (42.67 ms hop -> ~15-16 fps responsive spectrum updates)
//   - Zero capture dead-time while Core 0 computes the FFT on the previous 2 contiguous halves
//   - Zero dropped-block phase discontinuities inside any 4096-pt Kaiser window.
constexpr size_t   kCaptureFrames     = static_cast<size_t>(FFT_SIZE) * 2u;   // 8192 stereo frames @ 96 kHz
constexpr size_t   kHalfFrames        = kCaptureFrames / 2u;                  // 4096 stereo frames (42.67 ms hop)
constexpr size_t   kHalfSamples       = kHalfFrames * AUDIO_CHANNELS;         // 8192 int32_t samples
constexpr size_t   kHalfBytes         = kHalfSamples * sizeof(int32_t);       // 32768 B (32 KB per half slot)
constexpr size_t   kHalfSlotCount     = 3u;
constexpr size_t   kTotalCaptureBytes = kHalfBytes * kHalfSlotCount;          // 98304 B (96 KB, in PSRAM)
constexpr uint32_t kMinFftPeriodMs    = 60u;                                  // ~15-16 fps cap (matches 15 Hz LCD/WS)

constexpr float    kFftMinFreqHz      = 20.0f;
constexpr float    kFftMaxFreqHz      = 20000.0f;
constexpr float    kFftFloorDb        = FFT_FLOOR_DB;  // -100 dBFS
constexpr float    kFftCeilDb         = 0.0f;
constexpr float    kFftMinRawPower    = 1e-13f;        // Guard for log10f (-130 dBFS; digital silence stays at floor)
constexpr double   kKaiserBeta        = 13.5;          // ~-103 dB peak sidelobes (-6 dB/oct roll-off), cleanly below -100 dB floor

// Custom Kaiser-Bessel window subclass for audio-tools BufferedWindow (LUT precomputed once at boot).
// Uses double-precision modified Bessel I0(x) series for full accuracy with zero runtime trig overhead.
class KaiserWindow : public WindowFunction {
public:
    explicit KaiserWindow(double beta) : beta_(beta), invI0Beta_(1.0 / besselI0(beta)) {}

    const char* name() override { return "Kaiser(13.5)"; }

protected:
    float factor_internal(int idx) override {
        if (samples_minus_1 <= 0.0f) return 1.0f;
        const double t   = 2.0 * (static_cast<double>(idx) / static_cast<double>(samples_minus_1)) - 1.0;
        const double arg = 1.0 - t * t;
        if (arg <= 0.0) return static_cast<float>(invI0Beta_);
        return static_cast<float>(besselI0(beta_ * sqrt(arg)) * invI0Beta_);
    }

private:
    static double besselI0(double x) {
        const double halfX2 = 0.25 * x * x;
        double sum  = 1.0;
        double term = 1.0;
        for (int k = 1; k <= 64; ++k) {
            term *= halfX2 / static_cast<double>(k * k);
            sum  += term;
            if (term <= sum * 1e-15) break;
        }
        return sum;
    }

    double beta_;
    double invI0Beta_;
};

// Inverse squared reference magnitude for a 0 dBFS sine wave: 1 / (0.5 * sum(w[n]))^2.
// Computed dynamically at boot from the active window's exact coherent gain.
float                  g_fftInvRefPower   = 1.0f;

// Precomputed mapping from 32 log-spaced display bins (20 Hz..20 kHz) to raw 4096-pt FFT bins (11.72 Hz spacing)
struct LogBinMap {
    uint16_t startBin;    // First raw bin in range (inclusive)
    uint16_t endBin;      // Last raw bin in range (inclusive); if < startBin, use linear interp below
    uint16_t interpBin0;  // Lower raw bin for sub-bin interpolation
    uint16_t interpBin1;  // Upper raw bin for sub-bin interpolation
    float    interpFrac;  // Fractional weight [0..1] between interpBin0 and interpBin1
};

// 3-slot 50%-overlap contiguous capture pool (allocated in 32-byte-aligned PSRAM).
// Core 1 writes into slot g_writeSlot while Core 0 reads disjoint slots [g_pubSlotA, g_pubSlotB].
int32_t*               g_capturePool        = nullptr;
int32_t*               g_halfBuf[kHalfSlotCount]{nullptr, nullptr, nullptr};
uint8_t                g_writeSlot          = 0u;   // Core 1 only
uint8_t                g_prevSlot           = 0u;   // Core 1 only
bool                   g_havePrevHalf       = false;// Core 1 only
size_t                 g_captureWriteFrames = 0u;   // Core 1 only (0..kHalfFrames)
uint32_t               g_captureSrcGen      = 0u;   // Core 1 only: tracks source switches mid-capture
std::atomic<uint8_t>   g_pubSlotA{0};
std::atomic<uint8_t>   g_pubSlotB{1};
std::atomic<bool>      g_captureReady{false};
std::atomic<uint8_t>   g_captureSource{static_cast<uint8_t>(FftSource::Output)};

// Source selection & reset coordination
std::atomic<uint8_t>   g_fftSource{static_cast<uint8_t>(FftSource::Output)};
std::atomic<uint32_t>  g_sourceGen{0};

// Double-buffered, seqlock-guarded telemetry snapshot (Core 0 writer -> UI & Webserver readers)
FftSnapshot            g_snapBuf[2];
std::atomic<uint8_t>   g_snapReadIdx{0};
std::atomic<uint32_t>  g_snapSeq{0};      // Even = stable, odd = write in progress
std::atomic<uint32_t>  g_fftFrameCount{0};
std::atomic<uint32_t>  g_lastComputeUs{0};

// Precomputed 32-bin log mapping table
LogBinMap              g_logBins[FFT_LOG_BINS];

// audio-tools FFT processing chain (owned & run exclusively by Core 0 fft_core0 task)
KaiserWindow                 g_kaiserRaw{kKaiserBeta};
BufferedWindow               g_kaiserWindow{&g_kaiserRaw};
AudioRealFFT                 g_realFft;
ResampleStream               g_fftDecim;
ChannelFormatConverterStream g_fftMono;

TaskHandle_t                 g_fftTaskHandle = nullptr;
bool                         g_fftReady      = false;
FftSource                    g_activeTaskSrc = FftSource::Output;
uint32_t                     g_fftStartUs    = 0u;

void initLogBinTable() {
    const float binHz    = static_cast<float>(FFT_SAMPLE_RATE) / static_cast<float>(FFT_SIZE);
    const int   maxBin   = static_cast<int>(FFT_SIZE / 2u) - 1;  // 2047 (Nyquist-1)
    const float logRatio = kFftMaxFreqHz / kFftMinFreqHz;        // 1000.0

    for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
        const float fLo = kFftMinFreqHz * powf(logRatio, static_cast<float>(b) / static_cast<float>(FFT_LOG_BINS));
        const float fHi = kFftMinFreqHz * powf(logRatio, static_cast<float>(b + 1u) / static_cast<float>(FFT_LOG_BINS));

        int kStart = static_cast<int>(ceilf(fLo / binHz));
        int kEnd   = static_cast<int>(floorf(fHi / binHz));
        if (kStart < 1) kStart = 1;
        if (kEnd > maxBin) kEnd = maxBin;

        LogBinMap& m = g_logBins[b];
        if (kStart <= kEnd) {
            m.startBin   = static_cast<uint16_t>(kStart);
            m.endBin     = static_cast<uint16_t>(kEnd);
            m.interpBin0 = static_cast<uint16_t>(kStart);
            m.interpBin1 = static_cast<uint16_t>(kStart);
            m.interpFrac = 0.0f;
        } else {
            // Sub-bin width at low frequencies: linearly interpolate power at geometric center
            const float fMid = sqrtf(fLo * fHi);
            float kf = fMid / binHz;
            if (kf < 1.0f) kf = 1.0f;
            if (kf > static_cast<float>(maxBin)) kf = static_cast<float>(maxBin);
            int k0 = static_cast<int>(floorf(kf));
            int k1 = k0 + 1;
            if (k1 > maxBin) k1 = maxBin;
            m.startBin   = 1u;
            m.endBin     = 0u;  // Sentinel: endBin < startBin -> use interpolation
            m.interpBin0 = static_cast<uint16_t>(k0);
            m.interpBin1 = static_cast<uint16_t>(k1);
            m.interpFrac = kf - static_cast<float>(k0);
        }
    }
}

void publishSnapshot(const int8_t binsDb[FFT_LOG_BINS], FftSource src) {
    const uint8_t  curRead = g_snapReadIdx.load(std::memory_order_relaxed);
    const uint8_t  wIdx    = static_cast<uint8_t>(1u - curRead);
    const uint32_t nextFrm = g_fftFrameCount.load(std::memory_order_relaxed) + 1u;

    FftSnapshot& dst = g_snapBuf[wIdx];
    std::memcpy(dst.binsDb, binsDb, FFT_LOG_BINS);
    dst.source   = src;
    dst.frameSeq = nextFrm;

    const uint32_t seq = g_snapSeq.load(std::memory_order_relaxed);
    g_snapSeq.store(seq + 1u, std::memory_order_release);  // Odd: publishing
    g_snapReadIdx.store(wIdx, std::memory_order_release);
    g_fftFrameCount.store(nextFrm, std::memory_order_relaxed);
    g_snapSeq.store(seq + 2u, std::memory_order_release);  // Even: stable
}

void clearSnapshotForSource(FftSource src) {
    int8_t floorBins[FFT_LOG_BINS];
    std::memset(floorBins, static_cast<int8_t>(kFftFloorDb), sizeof(floorBins));
    publishSnapshot(floorBins, src);
}

// Invoked synchronously inside AudioRealFFT::write() whenever 4096 mono 48 kHz samples complete.
void onFftResult(AudioFFTBase& fft) {
    int8_t binsDb[FFT_LOG_BINS];
    // Post-mixer DAC output has a fixed -12.04 dB mixer denominator compensated by the
    // external +12 dB analog preamp stage; apply the same +12 dB display offset on Output FFT.
    const float offsetDb = (g_activeTaskSrc == FftSource::Output) ? OUTPUT_METER_OFFSET_DB : 0.0f;

    for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
        const LogBinMap& m = g_logBins[b];
        float avgPower = 0.0f;

        if (m.startBin <= m.endBin) {
            float sum = 0.0f;
            for (uint16_t k = m.startBin; k <= m.endBin; ++k) {
                sum += fft.magnitudeFast(static_cast<int>(k));
            }
            const float count = static_cast<float>(m.endBin - m.startBin + 1u);
            avgPower = sum / count;
        } else {
            const float p0 = fft.magnitudeFast(static_cast<int>(m.interpBin0));
            const float p1 = fft.magnitudeFast(static_cast<int>(m.interpBin1));
            avgPower = p0 + m.interpFrac * (p1 - p0);
        }

        const float normPower = avgPower * g_fftInvRefPower;
        float db = kFftFloorDb;
        if (normPower > kFftMinRawPower) {
            db = 10.0f * log10f(normPower) + offsetDb;
            if (db < kFftFloorDb) db = kFftFloorDb;
            if (db > kFftCeilDb)  db = kFftCeilDb;
        }
        binsDb[b] = static_cast<int8_t>(lroundf(db));
    }

    const uint32_t elapsedUs = static_cast<uint32_t>(micros() - g_fftStartUs);
    g_lastComputeUs.store(elapsedUs, std::memory_order_relaxed);
    publishSnapshot(binsDb, g_activeTaskSrc);
}

// Runs one complete contiguous 8192-stereo-frame (96 kHz) window across two 4096-frame halves
// through ChannelFormatConverterStream -> ResampleStream (2:1) -> AudioRealFFT (4096-pt @ 48 kHz).
void processCaptureHalves(const int32_t* halfA, const int32_t* halfB, FftSource src) {
    const AudioInfo mono96k(AUDIO_SAMPLE_RATE, 1, AUDIO_BITS_PER_SAMPLE);

    g_activeTaskSrc = src;
    g_realFft.reset();
    g_fftDecim.end();
    g_fftDecim.begin(mono96k, FFT_SAMPLE_RATE);

    g_fftStartUs = micros();
    // Feed in 256-frame (2048 B) chunks so ChannelFormatConverterStream's internal buffer stays small (1 KB).
    constexpr size_t kChunkBytes = kBlockFrames * AUDIO_CHANNELS * sizeof(int32_t);
    for (size_t offset = 0u; offset < kHalfFrames; offset += kBlockFrames) {
        g_fftMono.write(reinterpret_cast<const uint8_t*>(halfA + offset * AUDIO_CHANNELS), kChunkBytes);
    }
    for (size_t offset = 0u; offset < kHalfFrames; offset += kBlockFrames) {
        g_fftMono.write(reinterpret_cast<const uint8_t*>(halfB + offset * AUDIO_CHANNELS), kChunkBytes);
    }
}

void runSynthetic1kSelfTest() {
    // Generate a clean -6 dBFS 1 kHz stereo sine wave at 96 kHz across half slots 0 & 1
    constexpr float kAmp = 0.5f * 2147483647.0f;
    constexpr float kTwoPiFOverFs = 6.283185307179586f * 1000.0f / static_cast<float>(AUDIO_SAMPLE_RATE);
    for (size_t i = 0u; i < kCaptureFrames; ++i) {
        const int32_t s = static_cast<int32_t>(kAmp * sinf(kTwoPiFOverFs * static_cast<float>(i)));
        int32_t* dst = (i < kHalfFrames) ? g_halfBuf[0] : g_halfBuf[1];
        const size_t idx = (i < kHalfFrames) ? i : (i - kHalfFrames);
        dst[idx * 2u]      = s;
        dst[idx * 2u + 1u] = s;
    }

    // Use a pre-mixer tap (0 dB offset) so self-test verifies true un-offset FFT response
    processCaptureHalves(g_halfBuf[0], g_halfBuf[1], FftSource::Usb);

    const FftSnapshot& snap = g_snapBuf[g_snapReadIdx.load(std::memory_order_acquire)];
    int8_t peakDb = -120;
    uint8_t peakBin = 0u;
    int8_t floorMaxOther = -120;
    for (uint8_t b = 0u; b < FFT_LOG_BINS; ++b) {
        if (snap.binsDb[b] > peakDb) {
            peakDb = snap.binsDb[b];
            peakBin = b;
        }
    }
    for (uint8_t b = 0u; b < FFT_LOG_BINS; ++b) {
        if (abs(static_cast<int>(b) - static_cast<int>(peakBin)) >= 2 && snap.binsDb[b] > floorMaxOther) {
            floorMaxOther = snap.binsDb[b];
        }
    }
    Serial.printf("[FFT] 1 kHz -6dBFS self-test: peakBin=%u (%d dBFS), maxOtherBin=%d dBFS, compute=%lu us\n",
                  static_cast<unsigned>(peakBin),
                  static_cast<int>(peakDb),
                  static_cast<int>(floorMaxOther),
                  static_cast<unsigned long>(g_lastComputeUs.load(std::memory_order_relaxed)));

    // Reset snapshot & frame counter back to clean boot state
    std::memset(g_capturePool, 0, kTotalCaptureBytes);
    for (int i = 0; i < 2; ++i) {
        std::memset(g_snapBuf[i].binsDb, static_cast<int8_t>(kFftFloorDb), FFT_LOG_BINS);
        g_snapBuf[i].source   = static_cast<FftSource>(g_fftSource.load(std::memory_order_relaxed));
        g_snapBuf[i].frameSeq = 0u;
    }
    g_snapReadIdx.store(0u, std::memory_order_relaxed);
    g_snapSeq.store(0u, std::memory_order_relaxed);
    g_fftFrameCount.store(0u, std::memory_order_relaxed);
    g_lastComputeUs.store(0u, std::memory_order_relaxed);
}

void fftCore0Task(void* /*param*/) {
    uint32_t lastGen     = g_sourceGen.load(std::memory_order_acquire);
    uint32_t lastFrameMs = 0u;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));

        const uint32_t curGen = g_sourceGen.load(std::memory_order_acquire);
        if (curGen != lastGen) {
            lastGen = curGen;
            clearSnapshotForSource(static_cast<FftSource>(g_fftSource.load(std::memory_order_acquire)));
            g_captureReady.store(false, std::memory_order_release);
            continue;
        }

        if (!g_captureReady.load(std::memory_order_acquire)) {
            continue;
        }

        const uint8_t   slotA    = g_pubSlotA.load(std::memory_order_relaxed);
        const uint8_t   slotB    = g_pubSlotB.load(std::memory_order_relaxed);
        const FftSource frameSrc = static_cast<FftSource>(g_captureSource.load(std::memory_order_acquire));
        processCaptureHalves(g_halfBuf[slotA], g_halfBuf[slotB], frameSrc);

        // Release published slots immediately so Core 1 never drops the next 42.67 ms half-window
        g_captureReady.store(false, std::memory_order_release);

        // Enforce ~15-16 fps cap without holding the capture slots locked during sleep
        const uint32_t nowMs   = millis();
        const uint32_t elapsed = static_cast<uint32_t>(nowMs - lastFrameMs);
        if (lastFrameMs != 0u && elapsed < kMinFftPeriodMs) {
            vTaskDelay(pdMS_TO_TICKS(kMinFftPeriodMs - elapsed));
        }
        lastFrameMs = millis();
    }
}

}  // namespace

bool FftProcessor::begin() {
    initLogBinTable();

    for (int i = 0; i < 2; ++i) {
        std::memset(g_snapBuf[i].binsDb, static_cast<int8_t>(kFftFloorDb), FFT_LOG_BINS);
        g_snapBuf[i].source   = static_cast<FftSource>(g_fftSource.load(std::memory_order_relaxed));
        g_snapBuf[i].frameSeq = 0u;
    }
    g_snapReadIdx.store(0u, std::memory_order_relaxed);
    g_snapSeq.store(0u, std::memory_order_relaxed);
    g_fftFrameCount.store(0u, std::memory_order_relaxed);
    g_lastComputeUs.store(0u, std::memory_order_relaxed);
    g_writeSlot          = 0u;
    g_prevSlot           = 0u;
    g_havePrevHalf       = false;
    g_captureWriteFrames = 0u;
    g_captureReady.store(false, std::memory_order_relaxed);

    // Allocate 96 KB 3-slot half-window pool in 32-byte-aligned PSRAM (fallback to internal SRAM)
    if (g_capturePool == nullptr) {
        g_capturePool = static_cast<int32_t*>(
            heap_caps_aligned_alloc(32u, kTotalCaptureBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (g_capturePool == nullptr) {
            g_capturePool = static_cast<int32_t*>(
                heap_caps_aligned_alloc(32u, kTotalCaptureBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
    }
    const bool capOk = (g_capturePool != nullptr);
    if (capOk) {
        std::memset(g_capturePool, 0, kTotalCaptureBytes);
        for (size_t s = 0u; s < kHalfSlotCount; ++s) {
            g_halfBuf[s] = g_capturePool + s * kHalfSamples;
        }
    }

    // 1. AudioRealFFT: 4096-pt @ 48 kHz mono 32-bit with cached Kaiser(13.5) window (~15 fps, 50% overlap)
    auto fftCfg = g_realFft.defaultConfig(TX_MODE);
    fftCfg.sample_rate         = FFT_SAMPLE_RATE;
    fftCfg.channels            = 1;
    fftCfg.bits_per_sample     = AUDIO_BITS_PER_SAMPLE;
    fftCfg.length              = FFT_SIZE;
    fftCfg.stride              = FFT_SIZE;
    fftCfg.window_function     = &g_kaiserWindow;
    fftCfg.window_function_fft = &g_kaiserWindow;
    fftCfg.callback            = onFftResult;
    const bool fftOk = g_realFft.begin(fftCfg);

    // Calibrate 0 dBFS reference from the exact coherent gain sum(w[n]) of the cached window
    double winSum = 0.0;
    if (fftOk) {
        if (g_kaiserWindow.samples() != FFT_SIZE) {
            g_kaiserWindow.begin(FFT_SIZE);
        }
        for (int i = 0; i < FFT_SIZE; ++i) {
            winSum += static_cast<double>(g_kaiserWindow.factor(i));
        }
    }
    const float refMag = static_cast<float>(0.5 * winSum);
    g_fftInvRefPower   = (refMag > 0.0f) ? (1.0f / (refMag * refMag)) : 1.0f;
    const float cg     = static_cast<float>(winSum / static_cast<double>(FFT_SIZE));

    // 2. ResampleStream: 96 kHz mono -> 48 kHz mono (step_size = 96000 / 48000 = 2.0)
    const AudioInfo mono96k(AUDIO_SAMPLE_RATE, 1, AUDIO_BITS_PER_SAMPLE);
    g_fftDecim.setOutput(g_realFft);
    const bool decimOk = g_fftDecim.begin(mono96k, FFT_SAMPLE_RATE);

    // 3. ChannelFormatConverterStream: 96 kHz stereo -> 96 kHz mono (L/2 + R/2)
    const AudioInfo stereo96k(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
    g_fftMono.setOutput(g_fftDecim);
    const bool monoOk = g_fftMono.begin(stereo96k, 1);

    g_fftReady = capOk && fftOk && decimOk && monoOk;
    Serial.printf("[FFT] AudioRealFFT init: %s (%u-pt @ %lu Hz mono, 50%% overlap, %u log bins, window='%s' cg=%.3f, floor=%.0f dBFS, step=%.1f, cap=%zu B %s)\n",
                  g_fftReady ? "OK" : "FAILED",
                  static_cast<unsigned>(FFT_SIZE),
                  static_cast<unsigned long>(FFT_SAMPLE_RATE),
                  static_cast<unsigned>(FFT_LOG_BINS),
                  g_kaiserWindow.name(),
                  cg,
                  kFftFloorDb,
                  g_fftDecim.getStepSize(),
                  kTotalCaptureBytes,
                  (g_capturePool != nullptr && esp_ptr_external_ram(g_capturePool)) ? "PSRAM" : "SRAM");

    if (g_fftReady) {
        runSynthetic1kSelfTest();
    }
    return g_fftReady;
}

bool FftProcessor::startTask() {
    if (!g_fftReady) return false;

    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        fftCore0Task,
        "fft_core0",
        4096,
        nullptr,
        1,  // Low priority on Core 0 so UI/USB/SPDIF/Wi-Fi are never starved
        &g_fftTaskHandle,
        0,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ok != pdPASS) {
        ok = xTaskCreatePinnedToCore(
            fftCore0Task,
            "fft_core0",
            4096,
            nullptr,
            1,
            &g_fftTaskHandle,
            0);
    }
    Serial.printf("[FFT] Core 0 low-priority FFT task: %s\n", ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

void FftProcessor::setSource(FftSource src) {
    const uint8_t val = static_cast<uint8_t>(src);
    if (val > static_cast<uint8_t>(FftSource::Output)) return;
    const uint8_t prev = g_fftSource.exchange(val, std::memory_order_acq_rel);
    if (prev != val) {
        g_sourceGen.fetch_add(1u, std::memory_order_release);
        if (g_fftTaskHandle != nullptr) {
            xTaskNotifyGive(g_fftTaskHandle);
        }
    }
}

FftSource FftProcessor::source() const {
    return static_cast<FftSource>(g_fftSource.load(std::memory_order_acquire));
}

void FftProcessor::pushStereoBlock(const int32_t* interleavedStereo, size_t frameCount) {
    if (!g_fftReady || g_capturePool == nullptr || interleavedStereo == nullptr || frameCount == 0u) return;

    // If source tap changed mid-capture, discard partial window so two sources never mix
    const uint32_t curGen = g_sourceGen.load(std::memory_order_acquire);
    if (curGen != g_captureSrcGen) {
        g_captureSrcGen      = curGen;
        g_captureWriteFrames = 0u;
        g_havePrevHalf       = false;
    }

    size_t srcOffset = 0u;
    while (srcOffset < frameCount) {
        size_t toCopy = kHalfFrames - g_captureWriteFrames;
        const size_t rem = frameCount - srcOffset;
        if (rem < toCopy) toCopy = rem;

        std::memcpy(g_halfBuf[g_writeSlot] + g_captureWriteFrames * AUDIO_CHANNELS,
                    interleavedStereo + srcOffset * AUDIO_CHANNELS,
                    toCopy * AUDIO_CHANNELS * sizeof(int32_t));
        g_captureWriteFrames += toCopy;
        srcOffset            += toCopy;

        if (g_captureWriteFrames >= kHalfFrames) {
            g_captureWriteFrames = 0u;

            if (!g_havePrevHalf) {
                // First fresh half-window: store as previous half and advance to an idle slot
                if (g_captureReady.load(std::memory_order_acquire)) {
                    // Core 0 still busy on older slots; wait cleanly in our disjoint write slot
                    continue;
                }
                g_prevSlot     = g_writeSlot;
                g_havePrevHalf = true;
                g_writeSlot    = static_cast<uint8_t>((g_writeSlot + 1u) % kHalfSlotCount);
            } else if (!g_captureReady.load(std::memory_order_acquire)) {
                // Core 0 is idle: publish contiguous [g_prevSlot, g_writeSlot] and move to the 3rd disjoint slot
                g_pubSlotA.store(g_prevSlot, std::memory_order_relaxed);
                g_pubSlotB.store(g_writeSlot, std::memory_order_relaxed);
                g_captureSource.store(g_fftSource.load(std::memory_order_relaxed), std::memory_order_relaxed);
                g_captureReady.store(true, std::memory_order_release);
                if (g_fftTaskHandle != nullptr) {
                    xTaskNotifyGive(g_fftTaskHandle);
                }
                g_prevSlot  = g_writeSlot;
                g_writeSlot = static_cast<uint8_t>((g_writeSlot + 1u) % kHalfSlotCount);
            } else {
                // Core 0 still computing previous FFT: stay in disjoint g_writeSlot without touching published slots
                g_havePrevHalf = false;
            }
        }
    }
}

void FftProcessor::readSnapshot(FftSnapshot& out) const {
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint32_t seq1 = g_snapSeq.load(std::memory_order_acquire);
        if ((seq1 & 1u) != 0u) continue;
        const uint8_t rIdx = g_snapReadIdx.load(std::memory_order_acquire);
        out = g_snapBuf[rIdx];
        const uint32_t seq2 = g_snapSeq.load(std::memory_order_acquire);
        if (seq1 == seq2) return;
    }
    const uint8_t rIdx = g_snapReadIdx.load(std::memory_order_acquire);
    out = g_snapBuf[rIdx];
}

uint32_t FftProcessor::frameCount() const {
    return g_fftFrameCount.load(std::memory_order_relaxed);
}

uint32_t FftProcessor::lastComputeUs() const {
    return g_lastComputeUs.load(std::memory_order_relaxed);
}
