#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

// ---------------------------------------------------------------------------
// IEC 61672-1 A-Weighting Filter (Stereo, Real-Pole Bilinear Cascade)
//
// Analog prototype:
//   H_A(s) = K * s^4 / ((s + w1)^2 * (s + w2) * (s + w3) * (s + w4)^2)
//   f1 = 20.598997 Hz (2x 1st-order HPF)
//   f2 = 107.65265 Hz (1x 1st-order HPF)
//   f3 = 737.86223 Hz (1x 1st-order HPF)
//   f4 = 12194.217 Hz (2x 1st-order LPF)
//   Normalized to exact 0.000 dB at 1000 Hz for the configured sample rate.
//
// Factored into 6 cascaded 1st-order bilinear stages (4 HPF + 2 LPF) so every
// pole stays 1st-order (no K1^2 coefficient quantization in 32-bit float even
// at 96 kHz) with only 7 multiplies + 12 adds per sample.
// ---------------------------------------------------------------------------
class StereoAWeightingFilter {
public:
    StereoAWeightingFilter() { configure(48000u); }

    void configure(uint32_t sampleRate) {
        if (sampleRate < 16000u) {
            sampleRate = 48000u;
        }
        if (sampleRate == sampleRate_) {
            return;
        }
        sampleRate_ = sampleRate;

        constexpr double kPi    = 3.14159265358979323846;
        constexpr double kF1    = 20.598997;
        constexpr double kF2    = 107.65265;
        constexpr double kF3    = 737.86223;
        constexpr double kF4    = 12194.217;
        constexpr double kRefHz = 1000.0;

        const double fs = static_cast<double>(sampleRate);
        const double k1 = std::tan(kPi * kF1 / fs);
        const double k2 = std::tan(kPi * kF2 / fs);
        const double k3 = std::tan(kPi * kF3 / fs);
        const double k4 = std::tan(kPi * kF4 / fs);

        const double p1 = (1.0 - k1) / (1.0 + k1);
        const double p2 = (1.0 - k2) / (1.0 + k2);
        const double p3 = (1.0 - k3) / (1.0 + k3);
        const double p4 = (1.0 - k4) / (1.0 + k4);

        // Evaluate exact combined magnitude at 1000 Hz so |H_A(e^jw1k)| == 1.0
        const double w       = 2.0 * kPi * kRefHz / fs;
        const double cw      = std::cos(w);
        const double sw      = std::sin(w);
        const double numHpSq = (1.0 - cw) * (1.0 - cw) + sw * sw;
        const double numLpSq = (1.0 + cw) * (1.0 + cw) + sw * sw;

        auto stageMagSq = [cw, sw](double numSq, double p) -> double {
            const double dr = 1.0 - p * cw;
            const double di = p * sw;
            return numSq / (dr * dr + di * di);
        };

        const double m1Sq     = stageMagSq(numHpSq, p1);
        const double m2Sq     = stageMagSq(numHpSq, p2);
        const double m3Sq     = stageMagSq(numHpSq, p3);
        const double m4Sq     = stageMagSq(numLpSq, p4);
        const double totalMag = std::sqrt(m1Sq * m1Sq * m2Sq * m3Sq * m4Sq * m4Sq);

        p1_   = static_cast<float>(p1);
        p2_   = static_cast<float>(p2);
        p3_   = static_cast<float>(p3);
        p4_   = static_cast<float>(p4);
        gain_ = (totalMag > 0.0) ? static_cast<float>(1.0 / totalMag) : 1.0f;

        reset();
    }

    void reset() {
        state_[0] = ChannelState{};
        state_[1] = ChannelState{};
        settled_  = true;
    }

    bool isSettled() const { return settled_; }
    uint32_t sampleRate() const { return sampleRate_; }

    // Single-pass interleaved stereo processing (1 sequential read of inStereo,
    // 1 sequential write of outStereo — minimizes PSRAM cache traffic).
    void processBlock(const int32_t* __restrict__ inStereo,
                      int32_t* __restrict__ outStereo,
                      size_t frameCount) {
        if (inStereo == nullptr || outStereo == nullptr || frameCount == 0u) {
            return;
        }

        constexpr float kMinI32 = -2147483648.0f;
        constexpr float kMaxI32 =  2147483520.0f;  // Largest float < 2^31

        const float p1 = p1_;
        const float p2 = p2_;
        const float p3 = p3_;
        const float p4 = p4_;
        const float g  = gain_;

        ChannelState sl = state_[0];
        ChannelState sr = state_[1];

        for (size_t i = 0; i < frameCount; ++i) {
            const float xl0 = static_cast<float>(inStereo[i * 2u + 0u]);
            const float xr0 = static_cast<float>(inStereo[i * 2u + 1u]);

            // Left channel
            const float yl1a = (xl0  - sl.x1a) + p1 * sl.y1a; sl.x1a = xl0;  sl.y1a = yl1a;
            const float yl1b = (yl1a - sl.x1b) + p1 * sl.y1b; sl.x1b = yl1a; sl.y1b = yl1b;
            const float yl2  = (yl1b - sl.x2)  + p2 * sl.y2;  sl.x2  = yl1b; sl.y2  = yl2;
            const float yl3  = (yl2  - sl.x3)  + p3 * sl.y3;  sl.x3  = yl2;  sl.y3  = yl3;
            const float yl4a = (yl3  + sl.x4a) + p4 * sl.y4a; sl.x4a = yl3;  sl.y4a = yl4a;
            const float yl4b = (yl4a + sl.x4b) + p4 * sl.y4b; sl.x4b = yl4a; sl.y4b = yl4b;
            float yl = yl4b * g;
            if (yl > kMaxI32) yl = kMaxI32;
            else if (yl < kMinI32) yl = kMinI32;

            // Right channel
            const float yr1a = (xr0  - sr.x1a) + p1 * sr.y1a; sr.x1a = xr0;  sr.y1a = yr1a;
            const float yr1b = (yr1a - sr.x1b) + p1 * sr.y1b; sr.x1b = yr1a; sr.y1b = yr1b;
            const float yr2  = (yr1b - sr.x2)  + p2 * sr.y2;  sr.x2  = yr1b; sr.y2  = yr2;
            const float yr3  = (yr2  - sr.x3)  + p3 * sr.y3;  sr.x3  = yr2;  sr.y3  = yr3;
            const float yr4a = (yr3  + sr.x4a) + p4 * sr.y4a; sr.x4a = yr3;  sr.y4a = yr4a;
            const float yr4b = (yr4a + sr.x4b) + p4 * sr.y4b; sr.x4b = yr4a; sr.y4b = yr4b;
            float yr = yr4b * g;
            if (yr > kMaxI32) yr = kMaxI32;
            else if (yr < kMinI32) yr = kMinI32;

            outStereo[i * 2u + 0u] = static_cast<int32_t>(yl);
            outStereo[i * 2u + 1u] = static_cast<int32_t>(yr);
        }

        auto flushChannel = [](ChannelState& s) -> bool {
            constexpr float kEps = 1e-3f;  // < -180 dBFS in int32 scale
            auto clampZero = [](float& v) {
                if (std::fabs(v) < kEps) v = 0.0f;
            };
            clampZero(s.y1a); clampZero(s.y1b);
            clampZero(s.y2);  clampZero(s.y3);
            clampZero(s.y4a); clampZero(s.y4b);
            return (s.x1a == 0.0f && s.y1a == 0.0f &&
                    s.x1b == 0.0f && s.y1b == 0.0f &&
                    s.x2  == 0.0f && s.y2  == 0.0f &&
                    s.x3  == 0.0f && s.y3  == 0.0f &&
                    s.x4a == 0.0f && s.y4a == 0.0f &&
                    s.x4b == 0.0f && s.y4b == 0.0f);
        };

        const bool lQuiet = flushChannel(sl);
        const bool rQuiet = flushChannel(sr);
        state_[0] = sl;
        state_[1] = sr;
        settled_  = lQuiet && rQuiet;
    }

private:
    struct ChannelState {
        float x1a = 0.0f, y1a = 0.0f;
        float x1b = 0.0f, y1b = 0.0f;
        float x2  = 0.0f, y2  = 0.0f;
        float x3  = 0.0f, y3  = 0.0f;
        float x4a = 0.0f, y4a = 0.0f;
        float x4b = 0.0f, y4b = 0.0f;
    };

    uint32_t     sampleRate_ = 0u;
    float        p1_         = 0.0f;
    float        p2_         = 0.0f;
    float        p3_         = 0.0f;
    float        p4_         = 0.0f;
    float        gain_       = 1.0f;
    bool         settled_    = true;
    ChannelState state_[2]{};
};
