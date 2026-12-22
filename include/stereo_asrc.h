#pragma once

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(ESP32)
#include <esp_heap_caps.h>
#else
#include <cstdlib>
#endif

// Lock-free single-producer / single-consumer (SPSC) stereo Asynchronous Sample Rate
// Converter (ASRC) with 4-point Cubic Hermite (Catmull-Rom) interpolation, Q32.32
// fixed-point phase accumulation, arbitrary input->output rate ratio support
// (e.g. 32/44.1/48/88.2/96 kHz -> 96 kHz in one pass), and an EMA+PI fill-level
// drift controller paced on the consumer (Core 1) crystal clock.
//
// Thread safety:
//   - Single producer (Core 0 feed task) calls writeStereo() / writeStereo16()
//   - Single consumer (Core 1 audio task) calls readStereo() and reset() (while producer is paused)
//   - Telemetry accessors (levelPercent(), currentRatio(), isPrimed(), underflows(), writeDrops())
//     are lock-free and safe from any core.
class StereoAsrc {
public:
    struct Frame {
        int32_t l;
        int32_t r;
    };

    StereoAsrc() = default;
    ~StereoAsrc() { end(); }

    StereoAsrc(const StereoAsrc&) = delete;
    StereoAsrc& operator=(const StereoAsrc&) = delete;

    // Allocates power-of-two stereo frame ring in internal SRAM (default) or Octal PSRAM.
    bool begin(size_t capacityFrames,
               uint32_t inSampleRate,
               uint32_t outSampleRate,
               bool usePsram = false) {
        if (capacityFrames < 64u || (capacityFrames & (capacityFrames - 1u)) != 0u) {
            return false;
        }
        if (inSampleRate == 0u || outSampleRate == 0u) {
            return false;
        }

        if (ring_ == nullptr || cap_ != capacityFrames) {
            end();
            const size_t bytes = capacityFrames * sizeof(Frame);
#if defined(ESP32)
            const uint32_t caps = usePsram ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                                           : (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            ring_ = static_cast<Frame*>(heap_caps_calloc(1u, bytes, caps));
            if (ring_ == nullptr) {
                ring_ = static_cast<Frame*>(heap_caps_calloc(1u, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
            }
#else
            (void)usePsram;
            ring_ = static_cast<Frame*>(std::calloc(1u, bytes));
#endif
            if (ring_ == nullptr) {
                return false;
            }
            cap_  = static_cast<uint32_t>(capacityFrames);
            mask_ = cap_ - 1u;
        }

        reset(inSampleRate, outSampleRate);
        return true;
    }

    void end() {
        if (ring_ != nullptr) {
#if defined(ESP32)
            heap_caps_free(ring_);
#else
            std::free(ring_);
#endif
            ring_ = nullptr;
        }
        cap_  = 0u;
        mask_ = 0u;
        primed_.store(false, std::memory_order_relaxed);
    }

    // Resets ring indices, Cubic Hermite history, phase accumulator, and PI controller.
    // Call only when producer is paused/stopped (or before tasks start).
    void reset(uint32_t inSampleRate, uint32_t outSampleRate) {
        if (inSampleRate == 0u)  inSampleRate  = 48000u;
        if (outSampleRate == 0u) outSampleRate = 96000u;

        inRate_       = inSampleRate;
        outRate_      = outSampleRate;
        nominalStep_  = static_cast<double>(inSampleRate) / static_cast<double>(outSampleRate);

        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        primed_.store(false, std::memory_order_release);

        std::memset(histL_, 0, sizeof(histL_));
        std::memset(histR_, 0, sizeof(histR_));
        histLoaded_    = false;
        fracQ32_       = 0ull;
        currentRatio_  = 1.0f;
        ratioAtomic_.store(1.0f, std::memory_order_relaxed);
        integral_      = 0.0f;
        emaFill_       = static_cast<float>(cap_) * 0.5f;
        blocksSincePi_ = 0u;
        updateStepQ32();
    }

    // Producer (Core 0): writes interleaved int32_t [L, R, L, R, ...] stereo frames.
    // Returns number of frames actually written (drops excess cleanly if full).
    size_t writeStereo(const int32_t* interleaved, size_t frameCount) {
        if (ring_ == nullptr || interleaved == nullptr || frameCount == 0u) {
            return 0u;
        }
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        const uint32_t used = head - tail;
        const uint32_t freeFrames = (used < cap_) ? (cap_ - used) : 0u;

        size_t toWrite = (frameCount <= freeFrames) ? frameCount : freeFrames;
        if (toWrite < frameCount) {
            writeDrops_.fetch_add(1u, std::memory_order_relaxed);
        }
        if (toWrite == 0u) {
            return 0u;
        }

        const uint32_t idx   = head & mask_;
        const uint32_t first = (toWrite <= (cap_ - idx)) ? static_cast<uint32_t>(toWrite) : (cap_ - idx);
        const Frame*   src   = reinterpret_cast<const Frame*>(interleaved);
        std::memcpy(&ring_[idx], src, first * sizeof(Frame));
        const uint32_t second = static_cast<uint32_t>(toWrite) - first;
        if (second > 0u) {
            std::memcpy(&ring_[0], src + first, second * sizeof(Frame));
        }

        head_.store(head + static_cast<uint32_t>(toWrite), std::memory_order_release);

        if (!primed_.load(std::memory_order_relaxed)) {
            const uint32_t newUsed = used + static_cast<uint32_t>(toWrite);
            if (newUsed >= (cap_ / 2u) + 4u) {
                primed_.store(true, std::memory_order_release);
            }
        }
        return toWrite;
    }

    // Producer (Core 0): writes interleaved int16_t [L, R, ...] stereo frames, left-shifted to 32-bit.
    size_t writeStereo16(const int16_t* interleaved, size_t frameCount) {
        if (ring_ == nullptr || interleaved == nullptr || frameCount == 0u) {
            return 0u;
        }
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        const uint32_t used = head - tail;
        const uint32_t freeFrames = (used < cap_) ? (cap_ - used) : 0u;

        size_t toWrite = (frameCount <= freeFrames) ? frameCount : freeFrames;
        if (toWrite < frameCount) {
            writeDrops_.fetch_add(1u, std::memory_order_relaxed);
        }
        if (toWrite == 0u) {
            return 0u;
        }

        for (size_t i = 0; i < toWrite; ++i) {
            Frame& dst = ring_[(head + static_cast<uint32_t>(i)) & mask_];
            dst.l = static_cast<int32_t>(interleaved[i * 2u + 0u]) << 16;
            dst.r = static_cast<int32_t>(interleaved[i * 2u + 1u]) << 16;
        }

        head_.store(head + static_cast<uint32_t>(toWrite), std::memory_order_release);

        if (!primed_.load(std::memory_order_relaxed)) {
            const uint32_t newUsed = used + static_cast<uint32_t>(toWrite);
            if (newUsed >= (cap_ / 2u) + 4u) {
                primed_.store(true, std::memory_order_release);
            }
        }
        return toWrite;
    }

    // Consumer (Core 1): generates exactly outFrames of interleaved int32_t stereo audio
    // using 4-point Cubic Hermite (Catmull-Rom) interpolation.
    // Returns true if primed & active, false if not primed yet (output zero-filled).
    bool readStereo(int32_t* outInterleaved, size_t outFrames) {
        if (outInterleaved == nullptr || outFrames == 0u) {
            return false;
        }
        if (ring_ == nullptr || !primed_.load(std::memory_order_acquire)) {
            std::memset(outInterleaved, 0, outFrames * 2u * sizeof(int32_t));
            return false;
        }

        uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        uint32_t avail = head - tail;

        // Pre-fill 4-frame Cubic Hermite history window [y-1, y0, y+1, y+2] on first read after prime
        if (!histLoaded_) {
            if (avail < 4u) {
                std::memset(outInterleaved, 0, outFrames * 2u * sizeof(int32_t));
                return false;
            }
            for (int k = 0; k < 4; ++k) {
                const Frame& f = ring_[tail & mask_];
                histL_[k] = static_cast<float>(f.l);
                histR_[k] = static_cast<float>(f.r);
                ++tail;
                --avail;
            }
            histLoaded_ = true;
            emaFill_    = static_cast<float>(avail);
            fracQ32_    = 0ull;
        }

        // Update EMA+PI drift controller every 8 output blocks (~21.3 ms at 96 kHz / 256 frames)
        if (++blocksSincePi_ >= kPiUpdateBlocks) {
            blocksSincePi_ = 0u;
            const float dtSec = static_cast<float>(outFrames * kPiUpdateBlocks) / static_cast<float>(outRate_);
            updateDriftController(static_cast<float>(avail), dtSec);
        }

        // Hot inner loop: Q32.32 phase accumulator + 4-point Catmull-Rom Cubic Hermite in hardware float
        constexpr float kInvQ32     = 2.3283064365386963e-10f;  // 1.0 / 2^32
        constexpr float kClipLimit  = 2147483520.0f;            // Largest float < INT32_MAX
        float hL0 = histL_[0], hL1 = histL_[1], hL2 = histL_[2], hL3 = histL_[3];
        float hR0 = histR_[0], hR1 = histR_[1], hR2 = histR_[2], hR3 = histR_[3];
        // Precompute Catmull-Rom cubic coefficients; only recomputed when phase advances >= 1 input frame
        // (halves coefficient math at 44.1/48 kHz -> 96 kHz upsampling!).
        float c1L = 0.5f * (hL2 - hL0);
        float c2L = hL0 - 2.5f * hL1 + 2.0f * hL2 - 0.5f * hL3;
        float c3L = 0.5f * (hL3 - hL0) + 1.5f * (hL1 - hL2);
        float c1R = 0.5f * (hR2 - hR0);
        float c2R = hR0 - 2.5f * hR1 + 2.0f * hR2 - 0.5f * hR3;
        float c3R = 0.5f * (hR3 - hR0) + 1.5f * (hR1 - hR2);

        uint64_t fracQ32 = fracQ32_;
        const uint64_t stepQ32 = stepQ32_;
        const uint32_t mask = mask_;
        const Frame* const ring = ring_;
        bool hitUnderflow = false;

        for (size_t i = 0; i < outFrames; ++i) {
            const float t = static_cast<float>(static_cast<uint32_t>(fracQ32)) * kInvQ32;

            float outL = ((c3L * t + c2L) * t + c1L) * t + hL1;
            float outR = ((c3R * t + c2R) * t + c1R) * t + hR1;

            if (outL > kClipLimit)       outL = kClipLimit;
            else if (outL < -kClipLimit) outL = -kClipLimit;
            if (outR > kClipLimit)       outR = kClipLimit;
            else if (outR < -kClipLimit) outR = -kClipLimit;

            outInterleaved[i * 2u + 0u] = static_cast<int32_t>(outL + (outL >= 0.0f ? 0.5f : -0.5f));
            outInterleaved[i * 2u + 1u] = static_cast<int32_t>(outR + (outR >= 0.0f ? 0.5f : -0.5f));

            fracQ32 += stepQ32;
            uint32_t adv = static_cast<uint32_t>(fracQ32 >> 32);
            fracQ32 &= 0xFFFFFFFFull;

            if (adv > 0u) {
                do {
                    if (avail > 0u) {
                        const Frame& next = ring[tail & mask];
                        ++tail;
                        --avail;
                        hL0 = hL1; hL1 = hL2; hL2 = hL3; hL3 = static_cast<float>(next.l);
                        hR0 = hR1; hR1 = hR2; hR2 = hR3; hR3 = static_cast<float>(next.r);
                    } else {
                        // Graceful decay on transient underflow (no hard pop to 0)
                        hitUnderflow = true;
                        hL0 = hL1; hL1 = hL2; hL2 = hL3; hL3 *= 0.9375f;
                        hR0 = hR1; hR1 = hR2; hR2 = hR3; hR3 *= 0.9375f;
                    }
                } while (--adv > 0u);

                c1L = 0.5f * (hL2 - hL0);
                c2L = hL0 - 2.5f * hL1 + 2.0f * hL2 - 0.5f * hL3;
                c3L = 0.5f * (hL3 - hL0) + 1.5f * (hL1 - hL2);
                c1R = 0.5f * (hR2 - hR0);
                c2R = hR0 - 2.5f * hR1 + 2.0f * hR2 - 0.5f * hR3;
                c3R = 0.5f * (hR3 - hR0) + 1.5f * (hR1 - hR2);
            }
        }

        histL_[0] = hL0; histL_[1] = hL1; histL_[2] = hL2; histL_[3] = hL3;
        histR_[0] = hR0; histR_[1] = hR1; histR_[2] = hR2; histR_[3] = hR3;
        fracQ32_  = fracQ32;
        tail_.store(tail, std::memory_order_release);

        if (hitUnderflow) {
            underflows_.fetch_add(1u, std::memory_order_relaxed);
        }
        return true;
    }

    // Lock-free telemetry accessors
    bool isPrimed() const { return primed_.load(std::memory_order_acquire); }

    uint32_t availableFrames() const {
        if (ring_ == nullptr) return 0u;
        return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire);
    }

    float levelPercent() const {
        if (cap_ == 0u) return 0.0f;
        const uint32_t used = availableFrames();
        return (100.0f * static_cast<float>(used)) / static_cast<float>(cap_);
    }

    float currentRatio() const { return ratioAtomic_.load(std::memory_order_relaxed); }
    uint32_t writeDrops() const { return writeDrops_.load(std::memory_order_relaxed); }
    uint32_t underflows() const { return underflows_.load(std::memory_order_relaxed); }
    void clearCounters() {
        writeDrops_.store(0u, std::memory_order_relaxed);
        underflows_.store(0u, std::memory_order_relaxed);
    }

private:
    static constexpr uint32_t kPiUpdateBlocks = 8u;     // ~21.3 ms @ 96 kHz / 256 frames
    static constexpr float    kEmaAlpha       = 0.15f;  // ~140 ms jitter-smoothing time constant
    static constexpr float    kKp             = 0.0050f;
    static constexpr float    kKi             = 0.0005f;
    static constexpr float    kMaxRange       = 0.0050f; // +/- 0.5% (+/- 5000 ppm) max pull
    static constexpr float    kMaxSlewPerSec  = 0.0050f; // Imperceptible pitch slew limit

    void updateDriftController(float availFrames, float dtSec) {
        if (cap_ == 0u || dtSec <= 0.0f) return;
        const float target = static_cast<float>(cap_) * 0.5f;
        emaFill_ += kEmaAlpha * (availFrames - emaFill_);

        // Positive err (buffer > 50% full) -> step slightly faster (> 1.0) to drain back to 50%
        float err = (emaFill_ - target) / target;
        if (err > 1.0f)  err = 1.0f;
        if (err < -1.0f) err = -1.0f;

        integral_ += err * kKi * dtSec;
        const float maxInt = kMaxRange * 0.8f;
        if (integral_ > maxInt)       integral_ = maxInt;
        else if (integral_ < -maxInt) integral_ = -maxInt;

        float targetRatio = 1.0f + kKp * err + integral_;
        if (targetRatio > 1.0f + kMaxRange)      targetRatio = 1.0f + kMaxRange;
        else if (targetRatio < 1.0f - kMaxRange) targetRatio = 1.0f - kMaxRange;

        const float maxDelta = kMaxSlewPerSec * dtSec;
        float delta = targetRatio - currentRatio_;
        if (delta > maxDelta)       delta = maxDelta;
        else if (delta < -maxDelta) delta = -maxDelta;

        currentRatio_ += delta;
        ratioAtomic_.store(currentRatio_, std::memory_order_relaxed);
        updateStepQ32();
    }

    void updateStepQ32() {
        const double step = nominalStep_ * static_cast<double>(currentRatio_);
        stepQ32_ = static_cast<uint64_t>(llround(step * 4294967296.0));
    }

    Frame*   ring_        = nullptr;
    uint32_t cap_         = 0u;
    uint32_t mask_        = 0u;
    uint32_t inRate_      = 48000u;
    uint32_t outRate_     = 96000u;
    double   nominalStep_ = 0.5;

    // Cross-core SPSC indices & flags
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
    std::atomic<bool>     primed_{false};
    std::atomic<float>    ratioAtomic_{1.0f};
    std::atomic<uint32_t> writeDrops_{0};
    std::atomic<uint32_t> underflows_{0};

    // Consumer-only hot state (never touched by producer once running)
    float    histL_[4]{};
    float    histR_[4]{};
    bool     histLoaded_    = false;
    uint64_t fracQ32_       = 0ull;
    uint64_t stepQ32_       = 0x80000000ull;  // Default 0.5 in Q32.32
    float    currentRatio_  = 1.0f;
    float    integral_      = 0.0f;
    float    emaFill_       = 0.0f;
    uint32_t blocksSincePi_ = 0u;
};
