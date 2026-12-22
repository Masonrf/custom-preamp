#pragma GCC optimize("O3")
#include "parametric_eq.h"

#include <cmath>
#include <cstring>

namespace audio_tools {

namespace {

constexpr float kInt32ToFloat = 1.0f / 2147483648.0f;
// 2147483520.0f is the largest exact IEEE-754 float strictly below INT32_MAX (0x7FFFFF80)
constexpr float kFloatToInt32Max = 2147483520.0f;
constexpr float kFloatToInt32Min = -2147483648.0f;

inline float sanitizeState(float v) {
    if (!std::isfinite(v) || std::fabs(v) < 1e-24f) {
        return 0.0f;
    }
    return v;
}

inline int32_t floatToInt32Sat(float sample) {
    float scaled = sample * 2147483648.0f;
    if (scaled >= kFloatToInt32Max) return INT32_MAX;
    if (scaled <= kFloatToInt32Min) return INT32_MIN;
    return static_cast<int32_t>(scaled);
}

}  // namespace

ParametricEqStream::ParametricEqStream() {
    info = AudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
    currentCfg_ = EqConfig::defaultFlat();
    clearAllStates();
    updateConfig(currentCfg_);
}

bool ParametricEqStream::begin(AudioInfo cfg) {
    info = cfg;
    return begin();
}

bool ParametricEqStream::begin() {
    if (info.sample_rate <= 0) {
        info.sample_rate = AUDIO_SAMPLE_RATE;
    }
    if (info.channels <= 0) {
        info.channels = AUDIO_CHANNELS;
    }
    if (info.bits_per_sample <= 0) {
        info.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    }
    clearAllStates();
    updateConfig(currentCfg_);
    syncCore1Bank();
    active_ = true;
    return true;
}

void ParametricEqStream::end() {
    active_ = false;
    clearAllStates();
}

void ParametricEqStream::setAudioInfo(AudioInfo cfg) {
    const int prevRate = info.sample_rate;
    ModifyingStream::setAudioInfo(cfg);
    if (cfg.sample_rate > 0 && cfg.sample_rate != prevRate) {
        updateConfig(currentCfg_);
    }
}

void ParametricEqStream::resetState() {
    clearAllStates();
}

void ParametricEqStream::clearAllStates() {
    std::memset(state_, 0, sizeof(state_));
    rtWasActive_ = false;
}

float ParametricEqStream::updateConfig(const EqConfig& cfg) {
    currentCfg_ = eq_math::sanitizeConfig(cfg);
    const double sr = (info.sample_rate > 0)
                          ? static_cast<double>(info.sample_rate)
                          : static_cast<double>(AUDIO_SAMPLE_RATE);

    const uint8_t curIdx  = publishedIdx_.load(std::memory_order_relaxed);
    const uint8_t nextIdx = static_cast<uint8_t>(1u - curIdx);

    CoeffBank& dst = banks_[nextIdx];
    dst.bypassed    = currentCfg_.bypassed;
    dst.sampleRate  = static_cast<uint32_t>(sr);
    dst.activeCount = 0;

    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        dst.stages[i] = eq_math::computeStageCoeffs(currentCfg_.bands[i], sr, currentCfg_.bypassed);
        if (dst.stages[i].active) {
            dst.activeIdx[dst.activeCount++] = i;
        }
    }

    dst.peakBoostDb = (dst.bypassed || dst.activeCount == 0)
                          ? 0.0f
                          : eq_math::computePeakPositiveBoostDb(dst.stages, sr);

    const uint32_t seq = publishSeq_.load(std::memory_order_relaxed);
    publishSeq_.store(seq + 1u, std::memory_order_release);  // Odd: swap in progress
    publishedIdx_.store(nextIdx, std::memory_order_release);
    publishSeq_.store(seq + 2u, std::memory_order_release);  // Even: published

    return dst.peakBoostDb;
}

void ParametricEqStream::syncCore1Bank() {
    const uint32_t seq1 = publishSeq_.load(std::memory_order_acquire);
    if (seq1 == rtAppliedSeq_ || (seq1 & 1u) != 0u) {
        return;  // Unchanged or Core 0 mid-swap: keep current rtBank_ with zero wait
    }

    const uint8_t idx = publishedIdx_.load(std::memory_order_acquire);
    CoeffBank candidate = banks_[idx];

    const uint32_t seq2 = publishSeq_.load(std::memory_order_acquire);
    if (seq1 != seq2) {
        return;  // Retry on next block; never spin on Core 1
    }

    // Reset integrator state only for stages transitioning off->on or changing topology
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        const EqStageCoeffs& prev = rtBank_.stages[i];
        const EqStageCoeffs& next = candidate.stages[i];
        if (!next.active || !prev.active || prev.type != next.type) {
            state_[i] = StageState{};
        }
    }

    rtBank_       = candidate;
    rtAppliedSeq_ = seq1;
}

void ParametricEqStream::processInPlace(int32_t* interleavedStereo, size_t frameCount) {
    if (interleavedStereo == nullptr || frameCount == 0u) return;

    syncCore1Bank();

    if (rtBank_.bypassed || rtBank_.activeCount == 0u) {
        if (rtWasActive_) {
            clearAllStates();
        }
        return;
    }
    rtWasActive_ = true;

    size_t offset = 0u;
    while (offset < frameCount) {
        size_t chunk = frameCount - offset;
        if (chunk > kMaxBlockFrames) chunk = kMaxBlockFrames;

        int32_t* io = interleavedStereo + offset * 2u;

        // 1. Convert block once from interleaved int32_t -> planar normalized float
        for (size_t n = 0u; n < chunk; ++n) {
            scratchL_[n] = static_cast<float>(io[n * 2u])      * kInt32ToFloat;
            scratchR_[n] = static_cast<float>(io[n * 2u + 1u]) * kInt32ToFloat;
        }

        // 2. Run only active Cytomic TPT SVF stages in float
        for (uint8_t a = 0u; a < rtBank_.activeCount; ++a) {
            const uint8_t b = rtBank_.activeIdx[a];
            const EqStageCoeffs& c = rtBank_.stages[b];
            StageState& st = state_[b];

            const float a1 = c.a1;
            const float a2 = c.a2;
            const float a3 = c.a3;
            const float m0 = c.m0;
            const float m1 = c.m1;
            const float m2 = c.m2;

            float ic1L = st.ic1L;
            float ic2L = st.ic2L;
            float ic1R = st.ic1R;
            float ic2R = st.ic2R;

            for (size_t n = 0u; n < chunk; ++n) {
                const float v0L = scratchL_[n];
                const float v3L = v0L - ic2L;
                const float v1L = a1 * ic1L + a2 * v3L;
                const float v2L = ic2L + a2 * ic1L + a3 * v3L;
                ic1L = 2.0f * v1L - ic1L;
                ic2L = 2.0f * v2L - ic2L;
                scratchL_[n] = m0 * v0L + m1 * v1L + m2 * v2L;

                const float v0R = scratchR_[n];
                const float v3R = v0R - ic2R;
                const float v1R = a1 * ic1R + a2 * v3R;
                const float v2R = ic2R + a2 * ic1R + a3 * v3R;
                ic1R = 2.0f * v1R - ic1R;
                ic2R = 2.0f * v2R - ic2R;
                scratchR_[n] = m0 * v0R + m1 * v1R + m2 * v2R;
            }

            st.ic1L = sanitizeState(ic1L);
            st.ic2L = sanitizeState(ic2L);
            st.ic1R = sanitizeState(ic1R);
            st.ic2R = sanitizeState(ic2R);
        }

        // 3. Convert once back to interleaved int32_t with saturation
        for (size_t n = 0u; n < chunk; ++n) {
            io[n * 2u]      = floatToInt32Sat(scratchL_[n]);
            io[n * 2u + 1u] = floatToInt32Sat(scratchR_[n]);
        }

        offset += chunk;
    }
}

size_t ParametricEqStream::readBytes(uint8_t* data, size_t len) {
    if (data == nullptr || p_in_ == nullptr || len == 0u) return 0u;
    const size_t got = p_in_->readBytes(data, len);
    if (active_ && got >= 8u && info.bits_per_sample == 32 && info.channels == 2) {
        processInPlace(reinterpret_cast<int32_t*>(data), got / (sizeof(int32_t) * 2u));
    }
    return got;
}

size_t ParametricEqStream::write(const uint8_t* data, size_t len) {
    if (data == nullptr || p_out_ == nullptr || len == 0u) return 0u;
    if (!active_ || info.bits_per_sample != 32 || info.channels != 2 || len < 8u) {
        return p_out_->write(data, len);
    }

    // Write path processes chunk-by-chunk into a local stack staging buffer without mutating caller's const input
    int32_t tmp[kMaxBlockFrames * 2u];
    size_t totalWritten = 0u;
    const size_t totalFrames = len / (sizeof(int32_t) * 2u);
    const int32_t* src = reinterpret_cast<const int32_t*>(data);

    size_t offset = 0u;
    while (offset < totalFrames) {
        size_t chunk = totalFrames - offset;
        if (chunk > kMaxBlockFrames) chunk = kMaxBlockFrames;
        const size_t chunkBytes = chunk * sizeof(int32_t) * 2u;
        std::memcpy(tmp, src + offset * 2u, chunkBytes);
        processInPlace(tmp, chunk);
        totalWritten += p_out_->write(reinterpret_cast<const uint8_t*>(tmp), chunkBytes);
        offset += chunk;
    }
    return totalWritten;
}

int ParametricEqStream::available() {
    return (p_in_ != nullptr) ? p_in_->available() : 0;
}

int ParametricEqStream::availableForWrite() {
    return (p_out_ != nullptr) ? p_out_->availableForWrite() : 0;
}

void ParametricEqStream::copyPublishedStages(EqStageCoeffs out[EQ_BAND_COUNT],
                                             bool& outBypassed,
                                             float& outPeakBoostDb) const {
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint32_t seq1 = publishSeq_.load(std::memory_order_acquire);
        if ((seq1 & 1u) != 0u) continue;
        const uint8_t idx = publishedIdx_.load(std::memory_order_acquire);
        const CoeffBank& b = banks_[idx];
        std::memcpy(out, b.stages, sizeof(b.stages));
        outBypassed    = b.bypassed;
        outPeakBoostDb = b.peakBoostDb;
        const uint32_t seq2 = publishSeq_.load(std::memory_order_acquire);
        if (seq1 == seq2) return;
    }
    const uint8_t idx = publishedIdx_.load(std::memory_order_acquire);
    const CoeffBank& b = banks_[idx];
    std::memcpy(out, b.stages, sizeof(b.stages));
    outBypassed    = b.bypassed;
    outPeakBoostDb = b.peakBoostDb;
}

float ParametricEqStream::peakBoostDb() const {
    EqStageCoeffs stages[EQ_BAND_COUNT];
    bool bypassed = false;
    float peakDb = 0.0f;
    copyPublishedStages(stages, bypassed, peakDb);
    return peakDb;
}

float ParametricEqStream::evaluateResponseDb(float freqHz) const {
    EqStageCoeffs stages[EQ_BAND_COUNT];
    bool bypassed = false;
    float peakDb = 0.0f;
    copyPublishedStages(stages, bypassed, peakDb);
    if (bypassed) return 0.0f;
    const double sr = (info.sample_rate > 0)
                          ? static_cast<double>(info.sample_rate)
                          : static_cast<double>(AUDIO_SAMPLE_RATE);
    return eq_math::evaluateCombinedResponseDb(stages, sr, freqHz);
}

}  // namespace audio_tools
