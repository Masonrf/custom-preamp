#pragma once

#include <cmath>
#include <cstdint>

#include "config.h"

enum class EqFilterType : uint8_t {
    Peak = 0,
    LowShelf,
    HighShelf,
    LowPass,
    HighPass,
    Notch,
    AllPass,
    Count,
};

struct EqBandConfig {
    bool         enabled = true;
    EqFilterType type    = EqFilterType::Peak;
    float        freqHz  = 1000.0f;
    float        gainDb  = 0.0f;
    float        q       = 1.0f;
};

struct EqConfig {
    bool         bypassed = false;
    EqBandConfig bands[EQ_BAND_COUNT];

    static EqConfig defaultFlat() {
        static constexpr EqFilterType kDefTypes[EQ_BAND_COUNT] = {
            EqFilterType::LowShelf,
            EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak,
            EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak,
            EqFilterType::HighShelf,
        };
        static constexpr float kDefFreqs[EQ_BAND_COUNT] = {
            31.5f, 63.0f, 125.0f, 250.0f, 500.0f,
            1000.0f, 2000.0f, 4000.0f, 8000.0f, 16000.0f
        };
        static constexpr float kDefQs[EQ_BAND_COUNT] = {
            0.70f, 1.00f, 1.00f, 1.00f, 1.00f,
            1.00f, 1.00f, 1.00f, 1.00f, 0.70f
        };

        EqConfig cfg{};
        cfg.bypassed = false;
        for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
            cfg.bands[i].enabled = true;
            cfg.bands[i].type    = kDefTypes[i];
            cfg.bands[i].freqHz  = kDefFreqs[i];
            cfg.bands[i].gainDb  = 0.0f;
            cfg.bands[i].q       = kDefQs[i];
        }
        return cfg;
    }
};

// Precomputed Cytomic TPT SVF stage coefficients (computed in double, cast to float).
// Runtime DSP uses (a1, a2, a3, m0, m1, m2); LCD & Webserver frequency-response plots
// evaluate the exact same bilinear transfer function directly from (g, k, m0, m1, m2).
struct EqStageCoeffs {
    bool         active = false;
    EqFilterType type   = EqFilterType::Peak;
    float        freqHz = 1000.0f;
    float        q      = 1.0f;
    float        g      = 0.0f;
    float        k      = 1.0f;
    float        a1     = 1.0f;
    float        a2     = 0.0f;
    float        a3     = 0.0f;
    float        m0     = 1.0f;
    float        m1     = 0.0f;
    float        m2     = 0.0f;
};

namespace eq_math {

constexpr double kPi = 3.14159265358979323846;

inline EqFilterType clampFilterType(uint8_t raw) {
    if (raw >= static_cast<uint8_t>(EqFilterType::Count)) {
        return EqFilterType::Peak;
    }
    return static_cast<EqFilterType>(raw);
}

inline float clampFreqHz(float hz) {
    if (!std::isfinite(hz) || hz < EQ_FREQ_MIN_HZ) return EQ_FREQ_MIN_HZ;
    if (hz > EQ_FREQ_MAX_HZ) return EQ_FREQ_MAX_HZ;
    return hz;
}

inline float clampGainDb(float db) {
    if (!std::isfinite(db)) return 0.0f;
    if (db < EQ_GAIN_MIN_DB) return EQ_GAIN_MIN_DB;
    if (db > EQ_GAIN_MAX_DB) return EQ_GAIN_MAX_DB;
    return db;
}

inline float clampQ(float q) {
    if (!std::isfinite(q) || q < EQ_Q_MIN) return EQ_Q_MIN;
    if (q > EQ_Q_MAX) return EQ_Q_MAX;
    return q;
}

inline EqBandConfig sanitizeBand(const EqBandConfig& in) {
    EqBandConfig out{};
    out.enabled = in.enabled;
    out.type    = clampFilterType(static_cast<uint8_t>(in.type));
    out.freqHz  = clampFreqHz(in.freqHz);
    out.gainDb  = clampGainDb(in.gainDb);
    out.q       = clampQ(in.q);
    return out;
}

inline EqConfig sanitizeConfig(const EqConfig& in) {
    EqConfig out{};
    out.bypassed = in.bypassed;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        out.bands[i] = sanitizeBand(in.bands[i]);
    }
    return out;
}

inline bool bandUsesGain(EqFilterType type) {
    return type == EqFilterType::Peak ||
           type == EqFilterType::LowShelf ||
           type == EqFilterType::HighShelf;
}

// Compute Cytomic TPT State Variable Filter coefficients in double precision.
inline EqStageCoeffs computeStageCoeffs(const EqBandConfig& rawBand,
                                        double sampleRate,
                                        bool globalBypass) {
    const EqBandConfig b = sanitizeBand(rawBand);
    EqStageCoeffs c{};
    c.type   = b.type;
    c.freqHz = b.freqHz;
    c.q      = b.q;

    if (globalBypass || !b.enabled || sampleRate <= 0.0) {
        c.active = false;
        return c;
    }
    if (bandUsesGain(b.type) && std::fabs(static_cast<double>(b.gainDb)) < 0.01) {
        c.active = false;
        return c;
    }

    double fc = static_cast<double>(b.freqHz);
    const double maxFc = 0.48 * sampleRate;
    if (fc > maxFc) fc = maxFc;

    const double q  = static_cast<double>(b.q);
    const double g0 = std::tan(kPi * fc / sampleRate);
    const double A  = std::pow(10.0, static_cast<double>(b.gainDb) / 40.0);

    double g  = g0;
    double k  = 1.0 / q;
    double m0 = 1.0;
    double m1 = 0.0;
    double m2 = 0.0;

    switch (b.type) {
        case EqFilterType::Peak:
            g  = g0;
            k  = 1.0 / (q * A);
            m0 = 1.0;
            m1 = k * (A * A - 1.0);
            m2 = 0.0;
            break;

        case EqFilterType::LowShelf:
            g  = g0 / std::sqrt(A);
            k  = 1.0 / q;
            m0 = 1.0;
            m1 = k * (A - 1.0);
            m2 = A * A - 1.0;
            break;

        case EqFilterType::HighShelf:
            g  = g0 * std::sqrt(A);
            k  = 1.0 / q;
            m0 = A * A;
            m1 = k * (1.0 - A) * A;
            m2 = 1.0 - A * A;
            break;

        case EqFilterType::LowPass:
            g  = g0;
            k  = 1.0 / q;
            m0 = 0.0;
            m1 = 0.0;
            m2 = 1.0;
            break;

        case EqFilterType::HighPass:
            g  = g0;
            k  = 1.0 / q;
            m0 = 1.0;
            m1 = -k;
            m2 = -1.0;
            break;

        case EqFilterType::Notch:
            g  = g0;
            k  = 1.0 / q;
            m0 = 1.0;
            m1 = -k;
            m2 = 0.0;
            break;

        case EqFilterType::AllPass:
            g  = g0;
            k  = 1.0 / q;
            m0 = 1.0;
            m1 = -2.0 * k;
            m2 = 0.0;
            break;

        case EqFilterType::Count:
            c.active = false;
            return c;
    }

    const double a1 = 1.0 / (1.0 + g * (g + k));
    const double a2 = g * a1;
    const double a3 = g * a2;

    c.active = true;
    c.g      = static_cast<float>(g);
    c.k      = static_cast<float>(k);
    c.a1     = static_cast<float>(a1);
    c.a2     = static_cast<float>(a2);
    c.a3     = static_cast<float>(a3);
    c.m0     = static_cast<float>(m0);
    c.m1     = static_cast<float>(m1);
    c.m2     = static_cast<float>(m2);
    return c;
}

// Exact squared magnitude |H(e^{j*2*pi*f/Fs})|^2 evaluated directly from TPT SVF coefficients.
inline double evaluateStageMagSq(const EqStageCoeffs& c, double tanHalfOmega) {
    if (!c.active || c.g <= 0.0f) return 1.0;
    const double w          = tanHalfOmega / static_cast<double>(c.g);
    const double w2         = w * w;
    const double oneMinusW2 = 1.0 - w2;
    const double m0         = static_cast<double>(c.m0);
    const double m1         = static_cast<double>(c.m1);
    const double m2         = static_cast<double>(c.m2);
    const double k          = static_cast<double>(c.k);

    const double numRe = m0 * oneMinusW2 + m2;
    const double numIm = (m0 * k + m1) * w;
    const double denRe = oneMinusW2;
    const double denIm = k * w;
    const double den2  = denRe * denRe + denIm * denIm;
    if (den2 < 1e-30) return 1.0;
    return (numRe * numRe + numIm * numIm) / den2;
}

// Combined 10-band magnitude response in dB at frequency freqHz.
inline float evaluateCombinedResponseDb(const EqStageCoeffs stages[EQ_BAND_COUNT],
                                        double sampleRate,
                                        float freqHz) {
    if (sampleRate <= 0.0 || freqHz <= 0.0f) return 0.0f;
    double f = static_cast<double>(freqHz);
    const double maxF = 0.495 * sampleRate;
    if (f > maxF) f = maxF;

    const double u = std::tan(kPi * f / sampleRate);
    double totalMag2 = 1.0;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        if (stages[i].active) {
            totalMag2 *= evaluateStageMagSq(stages[i], u);
        }
    }
    if (totalMag2 <= 1e-12) return -120.0f;
    return static_cast<float>(10.0 * std::log10(totalMag2));
}

// Computes max(0 dB, max_f |H(f)|) across the audio band and all resonant band peaks
// so pre-gain attenuation prevents clipping before the EQ stage.
inline float computePeakPositiveBoostDb(const EqStageCoeffs stages[EQ_BAND_COUNT],
                                        double sampleRate) {
    if (sampleRate <= 0.0) return 0.0f;

    bool anyActive = false;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        if (stages[i].active) {
            anyActive = true;
            break;
        }
    }
    if (!anyActive) return 0.0f;

    double maxMag2 = 1.0;
    const double fMin = 10.0;
    const double fMax = std::fmin(24000.0, 0.45 * sampleRate);
    const double ratio = fMax / fMin;

    auto probe = [&](double f) {
        if (f < 1.0) f = 1.0;
        if (f > 0.49 * sampleRate) f = 0.49 * sampleRate;
        const double u = std::tan(kPi * f / sampleRate);
        double mag2 = 1.0;
        for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
            if (stages[i].active) {
                mag2 *= evaluateStageMagSq(stages[i], u);
            }
        }
        if (mag2 > maxMag2) maxMag2 = mag2;
    };

    // 1. Dense 256-point logarithmic sweep across full audio spectrum
    constexpr int kSweepPoints = 256;
    for (int p = 0; p <= kSweepPoints; ++p) {
        const double frac = static_cast<double>(p) / static_cast<double>(kSweepPoints);
        probe(fMin * std::pow(ratio, frac));
    }

    // 2. Exact band center frequencies & analytical resonant peak frequencies (high-Q safety)
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        if (!stages[i].active) continue;
        const double fc = static_cast<double>(stages[i].freqHz);
        const double q  = static_cast<double>(stages[i].q);
        probe(fc);
        probe(fc * 0.985);
        probe(fc * 1.015);
        if (q > 0.70710678) {
            const double rad = 1.0 - 1.0 / (2.0 * q * q);
            if (rad > 0.01) {
                const double s = std::sqrt(rad);
                if (stages[i].type == EqFilterType::LowPass) {
                    probe(fc * s);
                } else if (stages[i].type == EqFilterType::HighPass) {
                    probe(fc / s);
                }
            }
        }
    }

    if (maxMag2 <= 1.0) return 0.0f;
    return static_cast<float>(10.0 * std::log10(maxMag2));
}

}  // namespace eq_math
