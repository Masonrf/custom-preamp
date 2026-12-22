#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "AudioTools/CoreAudio/AudioStreams.h"
#include "driver/rmt_rx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace audio_tools {

/**
 * @brief Configuration for SPDIFInputESP32 (derived from arduino-audio-tools SPDIF branch).
 */
struct SPDIFInputConfig {
    uint32_t rmt_resolution_hz        = 80000000u;  // 80 MHz (12.5 ns / tick)
    uint32_t rmt_mem_block_symbols    = 2048u;      // DMA buffer symbols (1024-symbol partial RX chunks)
    uint32_t symbol_buffer_size       = 4096u;      // Power-of-2 ISR->task symbol ring capacity
    uint32_t pcm_buffer_size          = 16384u;     // Power-of-2 PCM byte ring capacity (2048 stereo 32-bit frames)
    uint32_t decoder_task_stack       = 4096u;
    uint32_t decoder_task_priority    = 4u;
    uint32_t min_samples_for_analysis = 4096u;
    uint32_t timing_variance          = 3u;
    int      core                     = 0;          // Run RMT BMC decoder on Core 0
    int      input_pin                = 3;          // PIN_SPDIF_IN (GPIO 3)
    uint8_t  bits_per_sample          = 32u;        // 32-bit MSB-aligned (preserves full 24-bit S/PDIF) or 16-bit
    bool     rmt_with_dma             = true;
};

/**
 * @brief Pulse-width histogram analyzer for S/PDIF BMC timing discovery.
 * Derived from arduino-audio-tools SPDIFHistogram, extended to accurately lock
 * 32 / 44.1 / 48 / 88.2 / 96 kHz streams at 80 MHz RMT resolution.
 */
class SPDIFHistogram {
public:
    static constexpr int HISTOGRAM_BINS = 128;

    struct Timing {
        uint32_t histogram[HISTOGRAM_BINS] = {0};
        uint32_t total_samples             = 0;
        uint32_t detected_sample_rate      = 0;
        uint32_t short_pulse_ticks         = 0;
        uint32_t medium_pulse_ticks        = 0;
        uint32_t long_pulse_ticks          = 0;
        uint32_t min_valid_ticks           = 0;
        uint32_t short_medium_threshold    = 0;
        uint32_t medium_long_threshold     = 0;
        uint32_t max_valid_ticks           = 0;
        bool     timing_discovered         = false;
    };

    void reset();
    void collectPulse(uint32_t duration_ticks);
    bool analyzePulseTiming(uint32_t rmt_resolution_hz);

    const Timing& getTiming() const { return timing_; }

private:
    Timing timing_{};
};

/**
 * @brief S/PDIF AudioStream input for ESP32-S3 using RMT RX + DMA + partial RX.
 *
 * Based on arduino-audio-tools' SPDIF branch (`SPDIFInputESP32`), fixed for:
 *  - Emitting decoded stereo PCM into `pcm_buffer` (full 24-bit -> 32-bit MSB-aligned)
 *  - Accurate 32 / 44.1 / 48 / 88.2 / 96 kHz sample-rate discovery & notifications
 *  - Polarity-independent IEC 60958-1 preamble sync (B/M/W), even parity & PCM validity checks
 *  - IRAM-safe RMT RX ISR callback and automatic unlock/re-lock on disconnect or rate change
 */
class SPDIFInputESP32 : public AudioStream {
public:
    SPDIFInputESP32() = default;
    ~SPDIFInputESP32() override { end(); }

    SPDIFInputConfig defaultConfig() const { return SPDIFInputConfig(); }

    bool begin(SPDIFInputConfig cfg);
    bool begin() override;
    void end() override;

    size_t readBytes(uint8_t* buffer, size_t size) override;
    int    available() override;
    int    availableForWrite() override { return 0; }

    bool     isLocked() const { return locked_.load(std::memory_order_acquire); }
    uint32_t detectedSampleRate() const { return detected_rate_hz_.load(std::memory_order_acquire); }

private:
    struct DecoderState {
        bool     in_preamble    = false;
        bool     in_data        = false;
        bool     half_bit       = false;
        uint8_t  pre_code       = 0;
        uint8_t  pre_count      = 0;
        uint8_t  channel        = 0;
        uint8_t  bit_count      = 0;
        uint32_t subframe_data  = 0;
        int32_t  left_sample    = 0;
        bool     have_left      = false;
        uint32_t good_subframes = 0;
        uint32_t err_count      = 0;
        uint32_t lock_frames    = 0;
    };

    bool initHardware();
    void deinitHardware();
    void resetDecoder(const char* reason);
    void initThresholds(const SPDIFHistogram::Timing& timing);
    void processPulse(uint32_t dur);
    void pushPcmBytes(const uint8_t* data, size_t len);
    void flushBatch();

    static void spdifDecoderTaskCallback(void* arg);
    static bool IRAM_ATTR rmtRxDoneCallback(rmt_channel_handle_t channel,
                                            const rmt_rx_done_event_data_t* edata,
                                            void* user_ctx);

    SPDIFInputConfig      config_{};
    SPDIFHistogram        histogram_{};
    DecoderState          ds_{};
    uint8_t               lut_[SPDIFHistogram::HISTOGRAM_BINS]{};
    bool                  lut_initialized_ = false;
    bool                  stream_locked_   = false;
    uint32_t              active_rate_hz_  = 0;

    // RMT hardware & DMA buffer
    rmt_channel_handle_t  rx_channel_      = nullptr;
    rmt_receive_config_t  rx_config_{};
    rmt_symbol_word_t*    rmt_dma_buf_     = nullptr;

    // Lock-free SPSC ISR -> Task symbol ring (allocated in internal SRAM)
    rmt_symbol_word_t*    sym_ring_        = nullptr;
    uint32_t              sym_ring_cap_    = 0;
    uint32_t              sym_ring_mask_   = 0;
    std::atomic<uint32_t> sym_head_{0};
    std::atomic<uint32_t> sym_tail_{0};
    std::atomic<bool>     need_rearm_{false};

    // Lock-free SPSC Task -> Reader PCM byte ring (allocated in internal SRAM)
    uint8_t*              pcm_ring_        = nullptr;
    uint32_t              pcm_ring_cap_    = 0;
    uint32_t              pcm_ring_mask_   = 0;
    std::atomic<uint32_t> pcm_head_{0};
    std::atomic<uint32_t> pcm_tail_{0};

    // Stereo frame batch staging
    static constexpr size_t kBatchFrames = 64u;
    int32_t               pcm_batch_[kBatchFrames * 2u]{};
    size_t                batch_count_     = 0;

    TaskHandle_t          decoder_task_    = nullptr;
    std::atomic<bool>     running_{false};
    std::atomic<bool>     task_exited_{true};
    std::atomic<bool>     locked_{false};
    std::atomic<uint32_t> detected_rate_hz_{0};
};

using SPDIFInput = SPDIFInputESP32;

}  // namespace audio_tools
