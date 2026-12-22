#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "AudioTools/CoreAudio/AudioStreams.h"
#include "config.h"
#include "eq_types.h"

namespace audio_tools {

// 10-band stereo Cytomic TPT State Variable Filter Parametric EQ implemented as a
// block-processed ModifyingStream:
//   - Computes coefficients in double on Core 0 and casts to float for Core 1 DSP
//   - Double-buffered, seqlock-guarded coefficient publication for strictly lock-free
//     Core 0 -> Core 1 updates between audio blocks (Core 1 never spins or allocates)
//   - Converts each block once between int32_t and float in static internal SRAM buffers
//   - Skips bypassed / 0 dB bands and saturates on conversion back to int32_t
//   - Exposes exact same coefficients for LCD & Webserver frequency-response plots
//     and automatic pre-gain boost calculation
class ParametricEqStream : public ModifyingStream {
public:
    static constexpr size_t kMaxBlockFrames = 256u;

    ParametricEqStream();

    void setStream(Stream& in) override {
        p_in_  = &in;
        p_out_ = &in;
    }

    void setOutput(Print& out) override {
        p_out_ = &out;
    }

    bool begin(AudioInfo cfg);
    bool begin() override;
    void end() override;

    size_t readBytes(uint8_t* data, size_t len) override;
    size_t write(const uint8_t* data, size_t len) override;
    int    available() override;
    int    availableForWrite() override;

    void setAudioInfo(AudioInfo cfg) override;

    // Core 0 update (call serialized under Core 0 audio control mutex):
    // Recomputes all 10 stage coefficients in double, evaluates combined peak boost,
    // and publishes the new bank lock-free to Core 1. Returns peak positive boost (>= 0 dB).
    float updateConfig(const EqConfig& cfg);

    // Thread-safe queries using the latest published Cytomic TPT SVF coefficients.
    float peakBoostDb() const;
    float evaluateResponseDb(float freqHz) const;
    void  copyPublishedStages(EqStageCoeffs out[EQ_BAND_COUNT],
                              bool& outBypassed,
                              float& outPeakBoostDb) const;

    // Clears filter integrator state (call only when stream is stopped/reset).
    void resetState();

private:
    struct CoeffBank {
        EqStageCoeffs stages[EQ_BAND_COUNT]{};
        uint8_t       activeIdx[EQ_BAND_COUNT]{};
        uint8_t       activeCount = 0;
        bool          bypassed    = false;
        float         peakBoostDb = 0.0f;
        uint32_t      sampleRate  = AUDIO_SAMPLE_RATE;
    };

    struct StageState {
        float ic1L = 0.0f;
        float ic2L = 0.0f;
        float ic1R = 0.0f;
        float ic2R = 0.0f;
    };

    void syncCore1Bank();
    void processInPlace(int32_t* interleavedStereo, size_t frameCount);
    void clearAllStates();

    Stream* p_in_  = nullptr;
    Print*  p_out_ = nullptr;
    bool    active_ = false;

    // Double-buffered coefficient bank (Core 0 writer -> Core 1 & UI/Web readers)
    CoeffBank             banks_[2]{};
    std::atomic<uint8_t>  publishedIdx_{0};
    std::atomic<uint32_t> publishSeq_{0};  // Even = stable, odd = Core 0 updating
    EqConfig              currentCfg_{};   // Core 0 shadow (for sample-rate re-computation)

    // Core 1 exclusive local copy, SVF integrator state, and static internal SRAM scratch
    CoeffBank             rtBank_{};
    uint32_t              rtAppliedSeq_ = 0;
    bool                  rtWasActive_  = false;
    StageState            state_[EQ_BAND_COUNT]{};
    float                 scratchL_[kMaxBlockFrames]{};
    float                 scratchR_[kMaxBlockFrames]{};
};

}  // namespace audio_tools
