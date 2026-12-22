#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <esp_heap_caps.h>

// Lock-free Single-Producer Single-Consumer (SPSC) byte ring buffer for
// real-time Core 1 -> Core 0 audio block handoff (USB TX capture & QA tap).
// CapacityBytes MUST be a power of two.
//   - Call beginPsram() once during setup() to place backing storage in Octal PSRAM
//     (preserving internal SRAM for Wi-Fi and real-time DMA buffers).
//   - push() is all-or-nothing (preserves sample/frame alignment on overrun).
//   - consumerClear() is safe from the consumer core only.
template <size_t CapacityBytes>
class SpscByteRing {
    static_assert((CapacityBytes >= 2u) && ((CapacityBytes & (CapacityBytes - 1u)) == 0u),
                  "SpscByteRing capacity must be a power of two");

public:
    static constexpr size_t kCapacity = CapacityBytes;
    static constexpr size_t kMask     = CapacityBytes - 1u;

    bool beginPsram() {
        if (buf_ != nullptr) return true;
        buf_ = static_cast<uint8_t*>(
            heap_caps_calloc(CapacityBytes, 1u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (buf_ == nullptr) {
            buf_ = static_cast<uint8_t*>(std::calloc(CapacityBytes, 1u));
        }
        head_.store(0u, std::memory_order_relaxed);
        tail_.store(0u, std::memory_order_relaxed);
        return buf_ != nullptr;
    }

    bool ready() const { return buf_ != nullptr; }

    size_t available() const {
        if (buf_ == nullptr) return 0u;
        const uint32_t h = head_.load(std::memory_order_acquire);
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        return static_cast<size_t>(h - t);
    }

    size_t availableForWrite() const {
        if (buf_ == nullptr) return 0u;
        const uint32_t h = head_.load(std::memory_order_relaxed);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        return CapacityBytes - static_cast<size_t>(h - t);
    }

    // Producer-only: atomically pushes len bytes or drops the entire block.
    bool push(const uint8_t* src, size_t len) {
        if (buf_ == nullptr || src == nullptr || len == 0u || len > CapacityBytes) return false;
        const uint32_t h    = head_.load(std::memory_order_relaxed);
        const uint32_t t    = tail_.load(std::memory_order_acquire);
        const size_t   used = static_cast<size_t>(h - t);
        if (CapacityBytes - used < len) {
            return false;
        }
        const size_t idx   = static_cast<size_t>(h) & kMask;
        const size_t first = CapacityBytes - idx;
        if (len <= first) {
            std::memcpy(buf_ + idx, src, len);
        } else {
            std::memcpy(buf_ + idx, src, first);
            std::memcpy(buf_, src + first, len - first);
        }
        head_.store(h + static_cast<uint32_t>(len), std::memory_order_release);
        return true;
    }

    // Consumer-only: pops up to maxLen bytes (rounded down to frameAlign bytes).
    size_t popAligned(uint8_t* dst, size_t maxLen, size_t frameAlign = 8u) {
        if (buf_ == nullptr || dst == nullptr || maxLen == 0u) return 0u;
        const uint32_t h     = head_.load(std::memory_order_acquire);
        const uint32_t t     = tail_.load(std::memory_order_relaxed);
        size_t         avail = static_cast<size_t>(h - t);
        if (avail > maxLen) avail = maxLen;
        if (frameAlign > 1u) {
            avail -= (avail % frameAlign);
        }
        if (avail == 0u) return 0u;

        const size_t idx   = static_cast<size_t>(t) & kMask;
        const size_t first = CapacityBytes - idx;
        if (avail <= first) {
            std::memcpy(dst, buf_ + idx, avail);
        } else {
            std::memcpy(dst, buf_ + idx, first);
            std::memcpy(dst + first, buf_, avail - first);
        }
        tail_.store(t + static_cast<uint32_t>(avail), std::memory_order_release);
        return avail;
    }

    // Consumer-only: drops all currently buffered bytes.
    void consumerClear() {
        const uint32_t h = head_.load(std::memory_order_acquire);
        tail_.store(h, std::memory_order_release);
    }

private:
    uint8_t*              buf_ = nullptr;
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};
