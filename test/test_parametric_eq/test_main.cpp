#include <unity.h>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "config.h"
#include "../../src/host/audio/eq_types.h"

#ifdef ARDUINO
#include <Arduino.h>
#define NO_TRACED
#include "AudioTools/CoreAudio/AudioLogger.h"
#undef LOGD
#define LOGD(...)
#include "AudioTools.h"
#include "../../src/host/audio/parametric_eq.h"
#include "../../src/host/audio/parametric_eq.cpp"
#endif

namespace {

constexpr double kFs = static_cast<double>(AUDIO_SAMPLE_RATE);

void buildStages(const EqConfig& cfg, EqStageCoeffs out[EQ_BAND_COUNT]) {
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        out[i] = eq_math::computeStageCoeffs(cfg.bands[i], kFs, cfg.bypassed);
    }
}

void test_default_flat_is_zero_and_skipped() {
    const EqConfig cfg = EqConfig::defaultFlat();
    EqStageCoeffs stages[EQ_BAND_COUNT];
    buildStages(cfg, stages);

    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        TEST_ASSERT_FALSE(stages[i].active);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 20.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 20000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, eq_math::computePeakPositiveBoostDb(stages, kFs));
}

void test_peak_boost_and_cut() {
    EqConfig cfg = EqConfig::defaultFlat();
    cfg.bands[5].type   = EqFilterType::Peak;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].gainDb = 12.0f;
    cfg.bands[5].q      = 2.0f;

    EqStageCoeffs stages[EQ_BAND_COUNT];
    buildStages(cfg, stages);
    TEST_ASSERT_TRUE(stages[5].active);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 12.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 0.0f,  eq_math::evaluateCombinedResponseDb(stages, kFs, 20.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 0.0f,  eq_math::evaluateCombinedResponseDb(stages, kFs, 20000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 12.0f, eq_math::computePeakPositiveBoostDb(stages, kFs));

    // Negative gain should produce exact -12 dB at fc and 0 dB positive pre-gain boost
    cfg.bands[5].gainDb = -12.0f;
    buildStages(cfg, stages);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -12.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f,   eq_math::computePeakPositiveBoostDb(stages, kFs));
}

void test_low_and_high_shelves() {
    EqConfig cfg = EqConfig::defaultFlat();
    cfg.bands[0].type   = EqFilterType::LowShelf;
    cfg.bands[0].freqHz = 100.0f;
    cfg.bands[0].gainDb = 6.0f;
    cfg.bands[0].q      = 0.7071f;

    EqStageCoeffs stages[EQ_BAND_COUNT];
    buildStages(cfg, stages);
    TEST_ASSERT_FLOAT_WITHIN(0.35f, 6.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 10.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.08f, 3.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 10000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 6.0f, eq_math::computePeakPositiveBoostDb(stages, kFs));

    cfg = EqConfig::defaultFlat();
    cfg.bands[9].type   = EqFilterType::HighShelf;
    cfg.bands[9].freqHz = 8000.0f;
    cfg.bands[9].gainDb = 6.0f;
    cfg.bands[9].q      = 0.7071f;
    buildStages(cfg, stages);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.08f, 3.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 8000.0f));
    TEST_ASSERT_TRUE(eq_math::evaluateCombinedResponseDb(stages, kFs, 20000.0f) > 5.0f);
}

void test_lowpass_highpass_notch_allpass() {
    EqConfig cfg = EqConfig::defaultFlat();
    EqStageCoeffs stages[EQ_BAND_COUNT];

    // Butterworth LowPass @ 1 kHz
    cfg.bands[5].type   = EqFilterType::LowPass;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].q      = 0.70710678f;
    buildStages(cfg, stages);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f,  eq_math::evaluateCombinedResponseDb(stages, kFs, 50.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.08f, -3.01f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_TRUE(eq_math::evaluateCombinedResponseDb(stages, kFs, 10000.0f) < -35.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f,  eq_math::computePeakPositiveBoostDb(stages, kFs));

    // Resonant LowPass (Q = 5.0) must report resonant positive boost (~+14 dB)
    cfg.bands[5].q = 5.0f;
    buildStages(cfg, stages);
    TEST_ASSERT_TRUE(eq_math::computePeakPositiveBoostDb(stages, kFs) > 13.5f);

    // Butterworth HighPass @ 1 kHz
    cfg = EqConfig::defaultFlat();
    cfg.bands[5].type   = EqFilterType::HighPass;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].q      = 0.70710678f;
    buildStages(cfg, stages);
    TEST_ASSERT_TRUE(eq_math::evaluateCombinedResponseDb(stages, kFs, 100.0f) < -35.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.08f, -3.01f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f,  eq_math::evaluateCombinedResponseDb(stages, kFs, 15000.0f));

    // Notch @ 1 kHz
    cfg = EqConfig::defaultFlat();
    cfg.bands[5].type   = EqFilterType::Notch;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].q      = 4.0f;
    buildStages(cfg, stages);
    TEST_ASSERT_TRUE(eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f) < -60.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 100.0f));

    // AllPass @ 1 kHz: unity magnitude across spectrum
    cfg = EqConfig::defaultFlat();
    cfg.bands[5].type   = EqFilterType::AllPass;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].q      = 2.5f;
    buildStages(cfg, stages);
    TEST_ASSERT_TRUE(stages[5].active);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 10000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, eq_math::computePeakPositiveBoostDb(stages, kFs));
}

void test_overlapping_bands_and_bypass() {
    EqConfig cfg = EqConfig::defaultFlat();
    cfg.bands[4].type   = EqFilterType::Peak;
    cfg.bands[4].freqHz = 1000.0f;
    cfg.bands[4].gainDb = 6.0f;
    cfg.bands[4].q      = 1.0f;
    cfg.bands[5].type   = EqFilterType::Peak;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].gainDb = 6.0f;
    cfg.bands[5].q      = 1.0f;

    EqStageCoeffs stages[EQ_BAND_COUNT];
    buildStages(cfg, stages);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 12.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 12.0f, eq_math::computePeakPositiveBoostDb(stages, kFs));

    // Per-band disable removes band 4
    cfg.bands[4].enabled = false;
    buildStages(cfg, stages);
    TEST_ASSERT_FALSE(stages[4].active);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 6.0f, eq_math::evaluateCombinedResponseDb(stages, kFs, 1000.0f));

    // Global bypass disables all bands
    cfg.bypassed = true;
    buildStages(cfg, stages);
    TEST_ASSERT_FALSE(stages[5].active);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, eq_math::computePeakPositiveBoostDb(stages, kFs));
}

void test_parameter_clamping_and_sanitization() {
    EqConfig raw = EqConfig::defaultFlat();
    raw.bands[0].freqHz = 1.0f;
    raw.bands[0].gainDb = 99.0f;
    raw.bands[0].q      = 0.001f;
    raw.bands[1].freqHz = 99000.0f;
    raw.bands[1].gainDb = -99.0f;
    raw.bands[1].q      = 50.0f;
    raw.bands[2].freqHz = NAN;
    raw.bands[2].gainDb = INFINITY;
    raw.bands[2].q      = -INFINITY;
    raw.bands[3].type   = eq_math::clampFilterType(255u);

    const EqConfig clean = eq_math::sanitizeConfig(raw);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, EQ_FREQ_MIN_HZ, clean.bands[0].freqHz);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, EQ_GAIN_MAX_DB, clean.bands[0].gainDb);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, EQ_Q_MIN,       clean.bands[0].q);

    TEST_ASSERT_FLOAT_WITHIN(0.01f, EQ_FREQ_MAX_HZ, clean.bands[1].freqHz);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, EQ_GAIN_MIN_DB, clean.bands[1].gainDb);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, EQ_Q_MAX,       clean.bands[1].q);

    TEST_ASSERT_TRUE(std::isfinite(clean.bands[2].freqHz));
    TEST_ASSERT_TRUE(std::isfinite(clean.bands[2].gainDb));
    TEST_ASSERT_TRUE(std::isfinite(clean.bands[2].q));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(EqFilterType::Peak),
                            static_cast<uint8_t>(clean.bands[3].type));
}

#ifdef ARDUINO

class BlockFeedStream : public audio_tools::AudioStream {
public:
    void setBlock(const int32_t* data, size_t bytes) {
        data_   = reinterpret_cast<const uint8_t*>(data);
        len_    = bytes;
        offset_ = 0u;
    }
    size_t readBytes(uint8_t* dst, size_t len) override {
        if (data_ == nullptr || offset_ >= len_) return 0u;
        size_t n = len_ - offset_;
        if (n > len) n = len;
        std::memcpy(dst, data_ + offset_, n);
        offset_ += n;
        return n;
    }
    int available() override { return static_cast<int>(len_ - offset_); }

private:
    const uint8_t* data_   = nullptr;
    size_t         len_    = 0u;
    size_t         offset_ = 0u;
};

// Runs a stereo sine (freqL on L, freqR on R) through ParametricEqStream in 256-frame blocks
// and measures steady-state RMS dBFS on both channels (discarding initial settling blocks).
void runEqSineMeasurement(audio_tools::ParametricEqStream& eq,
                          double freqL,
                          double freqR,
                          double ampDbfs,
                          double& outRmsDbL,
                          double& outRmsDbR,
                          int32_t& outMinSample,
                          int32_t& outMaxSample) {
    constexpr size_t kFrames       = 256u;
    constexpr size_t kSettleBlocks = 24u;   // ~64 ms filter settle at 96 kHz
    constexpr size_t kMeasBlocks   = 32u;   // ~85 ms measurement window
    static int32_t inBuf[kFrames * 2u];
    static int32_t outBuf[kFrames * 2u];

    BlockFeedStream feed;
    eq.setStream(feed);

    const double ampLin = pow(10.0, ampDbfs / 20.0) * 2147483647.0;
    const double wL     = 2.0 * M_PI * freqL / kFs;
    const double wR     = 2.0 * M_PI * freqR / kFs;

    double sumSqL = 0.0;
    double sumSqR = 0.0;
    size_t count  = 0u;
    int32_t minS  = INT32_MAX;
    int32_t maxS  = INT32_MIN;
    uint64_t sampleIdx = 0ull;

    for (size_t blk = 0; blk < kSettleBlocks + kMeasBlocks; ++blk) {
        for (size_t i = 0; i < kFrames; ++i) {
            const double sL = ampLin * sin(wL * static_cast<double>(sampleIdx));
            const double sR = ampLin * sin(wR * static_cast<double>(sampleIdx));
            inBuf[i * 2u + 0u] = static_cast<int32_t>(llround(sL));
            inBuf[i * 2u + 1u] = static_cast<int32_t>(llround(sR));
            ++sampleIdx;
        }
        feed.setBlock(inBuf, sizeof(inBuf));
        const size_t got = eq.readBytes(reinterpret_cast<uint8_t*>(outBuf), sizeof(outBuf));
        TEST_ASSERT_EQUAL_UINT32(sizeof(outBuf), static_cast<uint32_t>(got));

        if (blk >= kSettleBlocks) {
            for (size_t i = 0; i < kFrames; ++i) {
                const int32_t l = outBuf[i * 2u + 0u];
                const int32_t r = outBuf[i * 2u + 1u];
                if (l < minS) minS = l;
                if (r < minS) minS = r;
                if (l > maxS) maxS = l;
                if (r > maxS) maxS = r;
                const double nl = static_cast<double>(l) / 2147483648.0;
                const double nr = static_cast<double>(r) / 2147483648.0;
                sumSqL += nl * nl;
                sumSqR += nr * nr;
                ++count;
            }
        }
    }

    const double rmsL = sqrt(sumSqL / static_cast<double>(count));
    const double rmsR = sqrt(sumSqR / static_cast<double>(count));
    outRmsDbL    = (rmsL > 1e-12) ? (20.0 * log10(rmsL)) : -140.0;
    outRmsDbR    = (rmsR > 1e-12) ? (20.0 * log10(rmsR)) : -140.0;
    outMinSample = minS;
    outMaxSample = maxS;
}

audio_tools::ParametricEqStream g_testEq;

void test_stream_flat_is_bit_exact_passthrough() {
    auto& eq = g_testEq;
    TEST_ASSERT_TRUE(eq.begin(audio_tools::AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE)));
    eq.updateConfig(EqConfig::defaultFlat());

    constexpr size_t kFrames = 256u;
    static int32_t inBuf[kFrames * 2u];
    static int32_t outBuf[kFrames * 2u];
    for (size_t i = 0; i < kFrames * 2u; ++i) {
        inBuf[i] = static_cast<int32_t>((i * 12345679u) ^ 0x55AA33CCu);
    }

    BlockFeedStream feed;
    feed.setBlock(inBuf, sizeof(inBuf));
    eq.setStream(feed);
    const size_t got = eq.readBytes(reinterpret_cast<uint8_t*>(outBuf), sizeof(outBuf));
    TEST_ASSERT_EQUAL_UINT32(sizeof(outBuf), static_cast<uint32_t>(got));
    TEST_ASSERT_EQUAL_MEMORY(inBuf, outBuf, sizeof(inBuf));
}

void test_stream_notch_attenuates_target_passes_other_freq() {
    auto& eq = g_testEq;
    TEST_ASSERT_TRUE(eq.begin(audio_tools::AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE)));

    EqConfig cfg = EqConfig::defaultFlat();
    cfg.bands[5].type   = EqFilterType::Notch;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].q      = 2.0f;
    const float preBoost = eq.updateConfig(cfg);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, preBoost);

    // L = 1000 Hz (notched), R = 200 Hz (unaffected) at -12 dBFS peak (-15.01 dBFS RMS)
    double rmsL = 0.0, rmsR = 0.0;
    int32_t minS = 0, maxS = 0;
    runEqSineMeasurement(eq, 1000.0, 200.0, -12.0, rmsL, rmsR, minS, maxS);
    TEST_ASSERT_TRUE_MESSAGE(rmsL < -60.0, "1 kHz notch should attenuate 1 kHz by >45 dB");
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -15.01f, static_cast<float>(rmsR));
}

void test_stream_peak_boost_and_int32_saturation() {
    auto& eq = g_testEq;
    TEST_ASSERT_TRUE(eq.begin(audio_tools::AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE)));

    EqConfig cfg = EqConfig::defaultFlat();
    cfg.bands[5].type   = EqFilterType::Peak;
    cfg.bands[5].freqHz = 1000.0f;
    cfg.bands[5].gainDb = 12.0f;
    cfg.bands[5].q      = 2.0f;
    const float preBoost = eq.updateConfig(cfg);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 12.0f, preBoost);

    // -18 dBFS peak (-21.01 dBFS RMS) + 12 dB peak boost => -9.01 dBFS RMS on L, -21.01 dBFS on R (100 Hz)
    double rmsL = 0.0, rmsR = 0.0;
    int32_t minS = 0, maxS = 0;
    runEqSineMeasurement(eq, 1000.0, 100.0, -18.0, rmsL, rmsR, minS, maxS);
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -9.01f,  static_cast<float>(rmsL));
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -21.01f, static_cast<float>(rmsR));

    // Saturation test: drive 0 dBFS 1 kHz into +12 dB boost without pre-gain; must clip cleanly
    // without signed int32 wraparound (positive half-cycle stays positive at INT32_MAX).
    eq.resetState();
    constexpr size_t kFrames = 256u;
    static int32_t inBuf[kFrames * 2u];
    static int32_t outBuf[kFrames * 2u];
    BlockFeedStream feed;
    eq.setStream(feed);
    const double w = 2.0 * M_PI * 1000.0 / kFs;
    for (int blk = 0; blk < 12; ++blk) {
        for (size_t i = 0; i < kFrames; ++i) {
            const size_t n = static_cast<size_t>(blk) * kFrames + i;
            const double s = sin(w * static_cast<double>(n));
            const int32_t v = static_cast<int32_t>(llround(s * 2147483000.0));
            inBuf[i * 2u + 0u] = v;
            inBuf[i * 2u + 1u] = v;
        }
        feed.setBlock(inBuf, sizeof(inBuf));
        TEST_ASSERT_EQUAL_UINT32(sizeof(outBuf), eq.readBytes(reinterpret_cast<uint8_t*>(outBuf), sizeof(outBuf)));
        if (blk >= 8) {
            for (size_t i = 0; i < kFrames; ++i) {
                const size_t n = static_cast<size_t>(blk) * kFrames + i;
                const double s = sin(w * static_cast<double>(n));
                if (s > 0.7) {
                    TEST_ASSERT_TRUE_MESSAGE(outBuf[i * 2u] > 0, "Positive peak wrapped negative on saturation!");
                } else if (s < -0.7) {
                    TEST_ASSERT_TRUE_MESSAGE(outBuf[i * 2u] < 0, "Negative peak wrapped positive on saturation!");
                }
            }
        }
    }
}

void test_stream_lowpass_highpass_and_allpass() {
    auto& eq = g_testEq;
    TEST_ASSERT_TRUE(eq.begin(audio_tools::AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE)));

    // Butterworth LowPass @ 1 kHz: L = 100 Hz (pass), R = 10 kHz (cut > 35 dB)
    EqConfig cfg = EqConfig::defaultFlat();
    cfg.bands[2].type   = EqFilterType::LowPass;
    cfg.bands[2].freqHz = 1000.0f;
    cfg.bands[2].q      = 0.70710678f;
    eq.updateConfig(cfg);
    double rmsL = 0.0, rmsR = 0.0;
    int32_t minS = 0, maxS = 0;
    runEqSineMeasurement(eq, 100.0, 10000.0, -12.0, rmsL, rmsR, minS, maxS);
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -15.01f, static_cast<float>(rmsL));
    TEST_ASSERT_TRUE_MESSAGE(rmsR < -50.0, "LowPass @ 1 kHz should attenuate 10 kHz by >35 dB");

    // Butterworth HighPass @ 1 kHz: L = 100 Hz (cut > 35 dB), R = 10 kHz (pass)
    cfg = EqConfig::defaultFlat();
    cfg.bands[2].type   = EqFilterType::HighPass;
    cfg.bands[2].freqHz = 1000.0f;
    cfg.bands[2].q      = 0.70710678f;
    eq.updateConfig(cfg);
    runEqSineMeasurement(eq, 100.0, 10000.0, -12.0, rmsL, rmsR, minS, maxS);
    TEST_ASSERT_TRUE_MESSAGE(rmsL < -50.0, "HighPass @ 1 kHz should attenuate 100 Hz by >35 dB");
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -15.01f, static_cast<float>(rmsR));

    // AllPass @ 1 kHz: unity magnitude at both 100 Hz and 10 kHz
    cfg = EqConfig::defaultFlat();
    cfg.bands[2].type   = EqFilterType::AllPass;
    cfg.bands[2].freqHz = 1000.0f;
    cfg.bands[2].q      = 2.0f;
    eq.updateConfig(cfg);
    runEqSineMeasurement(eq, 100.0, 10000.0, -12.0, rmsL, rmsR, minS, maxS);
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -15.01f, static_cast<float>(rmsL));
    TEST_ASSERT_FLOAT_WITHIN(0.35f, -15.01f, static_cast<float>(rmsR));
}

void test_stream_ten_band_active_realtime_latency() {
    auto& eq = g_testEq;
    TEST_ASSERT_TRUE(eq.begin(audio_tools::AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE)));

    // Enable all 10 bands simultaneously (worst-case DSP load on Core 1)
    EqConfig cfg = EqConfig::defaultFlat();
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        cfg.bands[i].enabled = true;
        cfg.bands[i].type    = EqFilterType::Peak;
        cfg.bands[i].gainDb  = (i & 1u) ? -3.0f : 3.0f;
        cfg.bands[i].q       = 1.4f;
    }
    eq.updateConfig(cfg);

    EqStageCoeffs copied[EQ_BAND_COUNT]{};
    bool bypassed = true;
    float boostDb = -1.0f;
    eq.copyPublishedStages(copied, bypassed, boostDb);
    TEST_ASSERT_FALSE(bypassed);
    TEST_ASSERT_TRUE(boostDb >= 2.5f);
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        TEST_ASSERT_TRUE(copied[i].active);
    }

    constexpr size_t kFrames = 256u;
    constexpr int    kBlocks = 50;
    static int32_t inBuf[kFrames * 2u];
    static int32_t outBuf[kFrames * 2u];
    for (size_t i = 0; i < kFrames * 2u; ++i) {
        inBuf[i] = static_cast<int32_t>(sin(0.05 * static_cast<double>(i)) * 500000000.0);
    }
    BlockFeedStream feed;
    eq.setStream(feed);
    feed.setBlock(inBuf, sizeof(inBuf));
    eq.readBytes(reinterpret_cast<uint8_t*>(outBuf), sizeof(outBuf));  // Warm caches & sync bank

    const uint32_t t0 = micros();
    for (int b = 0; b < kBlocks; ++b) {
        feed.setBlock(inBuf, sizeof(inBuf));
        eq.readBytes(reinterpret_cast<uint8_t*>(outBuf), sizeof(outBuf));
    }
    const uint32_t avgUs = (micros() - t0) / static_cast<uint32_t>(kBlocks);
    Serial.printf("[BENCH] 10-band active ParametricEqStream (256 frm @ 96 kHz): %lu us/block (budget 2667 us)\n",
                  static_cast<unsigned long>(avgUs));
    TEST_ASSERT_LESS_THAN_UINT32(1500u, avgUs);
}

#endif  // ARDUINO

}  // namespace

#ifdef ARDUINO
void setup() {
    Serial.begin(115200);
    delay(400);
    UNITY_BEGIN();
    RUN_TEST(test_default_flat_is_zero_and_skipped);
    RUN_TEST(test_peak_boost_and_cut);
    RUN_TEST(test_low_and_high_shelves);
    RUN_TEST(test_lowpass_highpass_notch_allpass);
    RUN_TEST(test_overlapping_bands_and_bypass);
    RUN_TEST(test_parameter_clamping_and_sanitization);
    RUN_TEST(test_stream_flat_is_bit_exact_passthrough);
    RUN_TEST(test_stream_notch_attenuates_target_passes_other_freq);
    RUN_TEST(test_stream_peak_boost_and_int32_saturation);
    RUN_TEST(test_stream_lowpass_highpass_and_allpass);
    RUN_TEST(test_stream_ten_band_active_realtime_latency);
    UNITY_END();
}
void loop() {}
#else
int main(int /*argc*/, char** /*argv*/) {
    UNITY_BEGIN();
    RUN_TEST(test_default_flat_is_zero_and_skipped);
    RUN_TEST(test_peak_boost_and_cut);
    RUN_TEST(test_low_and_high_shelves);
    RUN_TEST(test_lowpass_highpass_notch_allpass);
    RUN_TEST(test_overlapping_bands_and_bypass);
    RUN_TEST(test_parameter_clamping_and_sanitization);
    return UNITY_END();
}
#endif
