#include "spdif_input_esp32.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>

#include <cmath>
#include <cstring>

namespace audio_tools {

namespace {

constexpr uint32_t kCandidateRates[]   = {32000u, 44100u, 48000u, 88200u, 96000u};
constexpr size_t   kCandidateRateCount = sizeof(kCandidateRates) / sizeof(kCandidateRates[0]);

// Packed 4-pulse IEC 60958-1 preamble codes (2 bits per pulse: 1=1T, 2=2T, 3=3T)
constexpr uint8_t  kPreambleB          = 0xD7u;  // 3T, 1T, 1T, 3T -> Left (block start)
constexpr uint8_t  kPreambleM          = 0xF5u;  // 3T, 3T, 1T, 1T -> Left
constexpr uint8_t  kPreambleW          = 0xE6u;  // 3T, 2T, 1T, 2T -> Right

constexpr uint32_t kLockMinFrames      = 64u;
constexpr uint32_t kSignalTimeoutMs    = 120u;

uint32_t roundUpPow2(uint32_t v) {
    if (v < 64u) return 64u;
    --v;
    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    return v + 1u;
}

}  // namespace

// ---------------------------------------------------------------------------
// SPDIFHistogram
// ---------------------------------------------------------------------------
void SPDIFHistogram::reset() {
    timing_ = Timing{};
}

void SPDIFHistogram::collectPulse(uint32_t duration_ticks) {
    if (duration_ticks > 0u && duration_ticks < static_cast<uint32_t>(HISTOGRAM_BINS)) {
        ++timing_.histogram[duration_ticks];
        ++timing_.total_samples;
    }
}

bool SPDIFHistogram::analyzePulseTiming(uint32_t rmt_resolution_hz) {
    if (timing_.total_samples == 0u || rmt_resolution_hz == 0u) return false;

    uint32_t best_rate = 0u;
    float    best_err  = 1e30f;

    for (size_t r = 0; r < kCandidateRateCount; ++r) {
        const uint32_t rate = kCandidateRates[r];
        const float t1 = static_cast<float>(rmt_resolution_hz) / (128.0f * static_cast<float>(rate));

        auto scoreBand = [&](float center_mult, float lo_factor, float hi_factor, float& err_accum) -> uint32_t {
            int lo = static_cast<int>(floorf(t1 * lo_factor));
            int hi = static_cast<int>(ceilf(t1 * hi_factor));
            if (lo < 2) lo = 2;
            if (hi >= HISTOGRAM_BINS) hi = HISTOGRAM_BINS - 1;
            const float center = t1 * center_mult;
            uint32_t sum = 0u;
            for (int i = lo; i <= hi; ++i) {
                const uint32_t cnt = timing_.histogram[i];
                if (cnt > 0u) {
                    const float d = static_cast<float>(i) - center;
                    err_accum += static_cast<float>(cnt) * (d * d);
                    sum += cnt;
                }
            }
            return sum;
        };

        float sq_err = 0.0f;
        const uint32_t c1 = scoreBand(1.0f, 0.65f, 1.35f, sq_err);
        const uint32_t c2 = scoreBand(2.0f, 1.65f, 2.35f, sq_err);
        const uint32_t c3 = scoreBand(3.0f, 2.65f, 3.35f, sq_err);
        const uint32_t matched = c1 + c2 + c3;

        if (c1 > (timing_.total_samples / 10u) &&
            c2 > (timing_.total_samples / 10u) &&
            c3 > (timing_.total_samples / 100u) &&
            matched >= (timing_.total_samples * 90u) / 100u) {
            // Normalize mean squared error by t1^2 so 44.1 vs 48 kHz and 88.2 vs 96 kHz
            // are cleanly discriminated even when wide +/-35% bands overlap.
            const float norm_err = sq_err / (static_cast<float>(matched) * t1 * t1);
            if (norm_err < best_err) {
                best_err  = norm_err;
                best_rate = rate;
            }
        }
    }

    if (best_rate == 0u) {
        reset();
        return false;
    }

    const float t1 = static_cast<float>(rmt_resolution_hz) / (128.0f * static_cast<float>(best_rate));
    int min_valid = static_cast<int>(roundf(0.55f * t1));
    int th12      = static_cast<int>(roundf(1.50f * t1));
    int th23      = static_cast<int>(roundf(2.50f * t1));
    int max_valid = static_cast<int>(roundf(3.55f * t1));
    if (min_valid < 2) min_valid = 2;
    if (max_valid >= HISTOGRAM_BINS) max_valid = HISTOGRAM_BINS - 1;

    timing_.detected_sample_rate   = best_rate;
    timing_.short_pulse_ticks      = static_cast<uint32_t>(roundf(t1));
    timing_.medium_pulse_ticks     = static_cast<uint32_t>(roundf(2.0f * t1));
    timing_.long_pulse_ticks       = static_cast<uint32_t>(roundf(3.0f * t1));
    timing_.min_valid_ticks        = static_cast<uint32_t>(min_valid);
    timing_.short_medium_threshold = static_cast<uint32_t>(th12);
    timing_.medium_long_threshold  = static_cast<uint32_t>(th23);
    timing_.max_valid_ticks        = static_cast<uint32_t>(max_valid);
    timing_.timing_discovered      = true;
    return true;
}

// ---------------------------------------------------------------------------
// SPDIFInputESP32
// ---------------------------------------------------------------------------
bool SPDIFInputESP32::begin(SPDIFInputConfig cfg) {
    config_ = cfg;
    return begin();
}

bool SPDIFInputESP32::begin() {
    if (running_.load(std::memory_order_acquire)) return true;
    if (config_.input_pin < 0) {
        Serial.println("[SPDIF] Input pin not configured");
        return false;
    }

    if (config_.bits_per_sample != 16u && config_.bits_per_sample != 32u) {
        config_.bits_per_sample = 32u;
    }

    histogram_.reset();
    ds_              = DecoderState{};
    lut_initialized_ = false;
    stream_locked_   = false;
    active_rate_hz_  = 0u;
    batch_count_     = 0u;
    locked_.store(false, std::memory_order_relaxed);
    detected_rate_hz_.store(0u, std::memory_order_relaxed);
    sym_head_.store(0u, std::memory_order_relaxed);
    sym_tail_.store(0u, std::memory_order_relaxed);
    pcm_head_.store(0u, std::memory_order_relaxed);
    pcm_tail_.store(0u, std::memory_order_relaxed);
    need_rearm_.store(false, std::memory_order_relaxed);

    if (!initHardware()) {
        deinitHardware();
        return false;
    }

    running_.store(true, std::memory_order_release);
    task_exited_.store(false, std::memory_order_release);
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        spdifDecoderTaskCallback,
        "spdif_decoder",
        config_.decoder_task_stack,
        this,
        config_.decoder_task_priority,
        &decoder_task_,
        config_.core,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ok != pdPASS) {
        ok = xTaskCreatePinnedToCore(
            spdifDecoderTaskCallback,
            "spdif_decoder",
            config_.decoder_task_stack,
            this,
            config_.decoder_task_priority,
            &decoder_task_,
            config_.core);
    }
    if (ok != pdPASS) {
        running_.store(false, std::memory_order_release);
        task_exited_.store(true, std::memory_order_release);
        deinitHardware();
        Serial.println("[SPDIF] Decoder task creation FAILED");
        return false;
    }

    rx_config_.signal_range_min_ns = 30u;    // < 81 ns (1T @ 96 kHz)
    rx_config_.signal_range_max_ns = 2500u;  // > 732 ns (3T @ 32 kHz)
    rx_config_.flags.en_partial_rx = 1u;

    esp_err_t err = rmt_enable(rx_channel_);
    if (err == ESP_OK) {
        err = rmt_receive(rx_channel_,
                          rmt_dma_buf_,
                          config_.rmt_mem_block_symbols * sizeof(rmt_symbol_word_t),
                          &rx_config_);
    }
    if (err != ESP_OK) {
        Serial.printf("[SPDIF] RMT enable/receive FAILED (err=%d)\n", static_cast<int>(err));
        end();
        return false;
    }

    Serial.printf("[SPDIF] SPDIFInputESP32 init: OK (GPIO %d, %lu MHz, DMA=%lu sym, symRing=%lu, pcmRing=%lu B, %u-bit)\n",
                  config_.input_pin,
                  static_cast<unsigned long>(config_.rmt_resolution_hz / 1000000u),
                  static_cast<unsigned long>(config_.rmt_mem_block_symbols),
                  static_cast<unsigned long>(sym_ring_cap_),
                  static_cast<unsigned long>(pcm_ring_cap_),
                  static_cast<unsigned>(config_.bits_per_sample));
    return true;
}

void SPDIFInputESP32::end() {
    running_.store(false, std::memory_order_release);
    if (rx_channel_ != nullptr) {
        rmt_disable(rx_channel_);
    }
    if (decoder_task_ != nullptr) {
        xTaskNotifyGive(decoder_task_);
        // Wait for decoder task to self-exit cleanly (avoid FreeRTOS double-delete panic)
        const uint32_t t0 = millis();
        while (!task_exited_.load(std::memory_order_acquire) &&
               static_cast<uint32_t>(millis() - t0) < 200u) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (!task_exited_.load(std::memory_order_acquire)) {
            vTaskDelete(decoder_task_);
            task_exited_.store(true, std::memory_order_release);
        }
        decoder_task_ = nullptr;
    }
    deinitHardware();
    locked_.store(false, std::memory_order_release);
    detected_rate_hz_.store(0u, std::memory_order_release);
}

int SPDIFInputESP32::available() {
    if (pcm_ring_ == nullptr) return 0;
    const uint32_t head = pcm_head_.load(std::memory_order_acquire);
    const uint32_t tail = pcm_tail_.load(std::memory_order_relaxed);
    return static_cast<int>(head - tail);
}

size_t SPDIFInputESP32::readBytes(uint8_t* buffer, size_t size) {
    if (pcm_ring_ == nullptr || buffer == nullptr || size == 0u) return 0u;

    const uint32_t tail = pcm_tail_.load(std::memory_order_relaxed);
    const uint32_t head = pcm_head_.load(std::memory_order_acquire);
    const uint32_t avail = head - tail;
    if (avail == 0u) return 0u;

    const size_t to_read = (size < avail) ? size : avail;
    const size_t idx     = tail & pcm_ring_mask_;
    const size_t first   = (to_read <= (pcm_ring_cap_ - idx)) ? to_read : (pcm_ring_cap_ - idx);
    const size_t second  = to_read - first;

    std::memcpy(buffer, pcm_ring_ + idx, first);
    if (second > 0u) {
        std::memcpy(buffer + first, pcm_ring_, second);
    }

    pcm_tail_.store(tail + static_cast<uint32_t>(to_read), std::memory_order_release);
    return to_read;
}

bool SPDIFInputESP32::initHardware() {
    sym_ring_cap_  = roundUpPow2(config_.symbol_buffer_size);
    sym_ring_mask_ = sym_ring_cap_ - 1u;
    pcm_ring_cap_  = roundUpPow2(config_.pcm_buffer_size);
    pcm_ring_mask_ = pcm_ring_cap_ - 1u;

    rmt_dma_buf_ = static_cast<rmt_symbol_word_t*>(
        heap_caps_malloc(config_.rmt_mem_block_symbols * sizeof(rmt_symbol_word_t),
                         MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    sym_ring_ = static_cast<rmt_symbol_word_t*>(
        heap_caps_malloc(sym_ring_cap_ * sizeof(rmt_symbol_word_t), MALLOC_CAP_INTERNAL));
    // pcm_ring_ is Core 0 task-to-task only (never accessed in ISR/DMA) -> place in Octal PSRAM
    pcm_ring_ = static_cast<uint8_t*>(
        heap_caps_malloc(pcm_ring_cap_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (pcm_ring_ == nullptr) {
        pcm_ring_ = static_cast<uint8_t*>(
            heap_caps_malloc(pcm_ring_cap_, MALLOC_CAP_INTERNAL));
    }

    if (rmt_dma_buf_ == nullptr || sym_ring_ == nullptr || pcm_ring_ == nullptr) {
        Serial.println("[SPDIF] Internal SRAM buffer allocation FAILED");
        return false;
    }

    rmt_rx_channel_config_t chan_cfg{};
    chan_cfg.gpio_num          = static_cast<gpio_num_t>(config_.input_pin);
    chan_cfg.clk_src           = RMT_CLK_SRC_DEFAULT;
    chan_cfg.resolution_hz     = config_.rmt_resolution_hz;
    chan_cfg.mem_block_symbols = config_.rmt_mem_block_symbols;
    chan_cfg.intr_priority     = 0;
    chan_cfg.flags.invert_in   = 0;
    chan_cfg.flags.with_dma    = config_.rmt_with_dma ? 1u : 0u;
    chan_cfg.flags.allow_pd    = 0;

    esp_err_t err = rmt_new_rx_channel(&chan_cfg, &rx_channel_);
    if (err != ESP_OK) {
        Serial.printf("[SPDIF] rmt_new_rx_channel(GPIO %d) FAILED (err=%d)\n",
                      config_.input_pin, static_cast<int>(err));
        return false;
    }

    rmt_rx_event_callbacks_t cbs{};
    cbs.on_recv_done = rmtRxDoneCallback;
    err = rmt_rx_register_event_callbacks(rx_channel_, &cbs, this);
    if (err != ESP_OK) {
        Serial.printf("[SPDIF] rmt_rx_register_event_callbacks FAILED (err=%d)\n",
                      static_cast<int>(err));
        return false;
    }

    return true;
}

void SPDIFInputESP32::deinitHardware() {
    if (rx_channel_ != nullptr) {
        rmt_disable(rx_channel_);
        rmt_del_channel(rx_channel_);
        rx_channel_ = nullptr;
    }
    if (rmt_dma_buf_ != nullptr) {
        heap_caps_free(rmt_dma_buf_);
        rmt_dma_buf_ = nullptr;
    }
    if (sym_ring_ != nullptr) {
        heap_caps_free(sym_ring_);
        sym_ring_ = nullptr;
    }
    if (pcm_ring_ != nullptr) {
        heap_caps_free(pcm_ring_);
        pcm_ring_ = nullptr;
    }
}

void SPDIFInputESP32::resetDecoder(const char* reason) {
    const bool was_locked = stream_locked_;
    histogram_.reset();
    ds_              = DecoderState{};
    lut_initialized_ = false;
    stream_locked_   = false;
    active_rate_hz_  = 0u;
    batch_count_     = 0u;
    locked_.store(false, std::memory_order_release);
    detected_rate_hz_.store(0u, std::memory_order_release);
    if (was_locked && reason != nullptr) {
        Serial.printf("[SPDIF] Unlocked (%s)\n", reason);
    }
}

void SPDIFInputESP32::initThresholds(const SPDIFHistogram::Timing& timing) {
    std::memset(lut_, 0, sizeof(lut_));
    for (uint32_t i = timing.min_valid_ticks; i <= timing.max_valid_ticks; ++i) {
        if (i <= timing.short_medium_threshold) {
            lut_[i] = 1u;  // 1T
        } else if (i <= timing.medium_long_threshold) {
            lut_[i] = 2u;  // 2T
        } else {
            lut_[i] = 3u;  // 3T
        }
    }
    lut_initialized_ = true;
}

void SPDIFInputESP32::pushPcmBytes(const uint8_t* data, size_t len) {
    if (pcm_ring_ == nullptr || len == 0u) return;

    const uint32_t head = pcm_head_.load(std::memory_order_relaxed);
    const uint32_t tail = pcm_tail_.load(std::memory_order_acquire);
    const uint32_t used = head - tail;
    const uint32_t free_bytes = (used >= pcm_ring_cap_) ? 0u : (pcm_ring_cap_ - used);

    const size_t frame_bytes = static_cast<size_t>((config_.bits_per_sample / 8u) * 2u);
    size_t to_write = (len <= free_bytes) ? len : (free_bytes - (free_bytes % frame_bytes));
    if (to_write == 0u) return;

    const size_t idx    = head & pcm_ring_mask_;
    const size_t first  = (to_write <= (pcm_ring_cap_ - idx)) ? to_write : (pcm_ring_cap_ - idx);
    const size_t second = to_write - first;

    std::memcpy(pcm_ring_ + idx, data, first);
    if (second > 0u) {
        std::memcpy(pcm_ring_, data + first, second);
    }
    pcm_head_.store(head + static_cast<uint32_t>(to_write), std::memory_order_release);
}

void SPDIFInputESP32::flushBatch() {
    if (batch_count_ == 0u || !stream_locked_) {
        batch_count_ = 0u;
        return;
    }
    if (config_.bits_per_sample == 32u) {
        pushPcmBytes(reinterpret_cast<const uint8_t*>(pcm_batch_),
                     batch_count_ * 2u * sizeof(int32_t));
    } else {
        int16_t tmp16[kBatchFrames * 2u];
        for (size_t i = 0; i < batch_count_ * 2u; ++i) {
            tmp16[i] = static_cast<int16_t>(pcm_batch_[i] >> 16);
        }
        pushPcmBytes(reinterpret_cast<const uint8_t*>(tmp16),
                     batch_count_ * 2u * sizeof(int16_t));
    }
    batch_count_ = 0u;
}

void SPDIFInputESP32::processPulse(uint32_t dur) {
    if (dur == 0u) return;

    const auto& timing = histogram_.getTiming();
    if (!timing.timing_discovered) {
        histogram_.collectPulse(dur);
        if (timing.total_samples >= config_.min_samples_for_analysis) {
            if (histogram_.analyzePulseTiming(config_.rmt_resolution_hz)) {
                initThresholds(histogram_.getTiming());
                active_rate_hz_ = histogram_.getTiming().detected_sample_rate;
                ds_ = DecoderState{};
            }
        }
        return;
    }

    if (!lut_initialized_) {
        initThresholds(timing);
    }

    const uint8_t cls = (dur < static_cast<uint32_t>(SPDIFHistogram::HISTOGRAM_BINS)) ? lut_[dur] : 0u;
    if (cls == 0u) {
        ds_.in_preamble = false;
        ds_.in_data     = false;
        ++ds_.err_count;
        return;
    }

    if (ds_.in_preamble) {
        ds_.pre_code = static_cast<uint8_t>((ds_.pre_code << 2) | cls);
        ++ds_.pre_count;
        if (ds_.pre_count == 4u) {
            ds_.in_preamble = false;
            if (ds_.pre_code == kPreambleB || ds_.pre_code == kPreambleM) {
                ds_.channel       = 0u;
                ds_.in_data       = true;
                ds_.bit_count     = 0u;
                ds_.subframe_data = 0u;
                ds_.half_bit      = false;
            } else if (ds_.pre_code == kPreambleW) {
                ds_.channel       = 1u;
                ds_.in_data       = true;
                ds_.bit_count     = 0u;
                ds_.subframe_data = 0u;
                ds_.half_bit      = false;
            } else {
                ++ds_.err_count;
            }
        }
        return;
    }

    if (ds_.in_data) {
        if (cls == 3u) {
            ds_.in_data     = false;
            ds_.in_preamble = true;
            ds_.pre_code    = 3u;
            ds_.pre_count   = 1u;
            ++ds_.err_count;
            return;
        }
        if (cls == 2u) {
            if (ds_.half_bit) {
                ds_.in_data  = false;
                ds_.half_bit = false;
                ++ds_.err_count;
                return;
            }
            ++ds_.bit_count;
        } else {
            if (!ds_.half_bit) {
                ds_.half_bit = true;
                return;
            }
            ds_.subframe_data |= (1u << ds_.bit_count);
            ++ds_.bit_count;
            ds_.half_bit = false;
        }

        if (ds_.bit_count == 28u) {
            ds_.in_data = false;
            if (__builtin_parity(ds_.subframe_data) == 0) {
                ++ds_.good_subframes;
                const bool valid_pcm = ((ds_.subframe_data & (1u << 24)) == 0u);
                const int32_t sample32 = valid_pcm ? static_cast<int32_t>(ds_.subframe_data << 8) : 0;

                if (ds_.channel == 0u) {
                    ds_.left_sample = sample32;
                    ds_.have_left   = true;
                } else if (ds_.have_left) {
                    ds_.have_left = false;
                    if (!stream_locked_) {
                        ++ds_.lock_frames;
                        if (ds_.lock_frames >= kLockMinFrames) {
                            stream_locked_ = true;
                            detected_rate_hz_.store(active_rate_hz_, std::memory_order_release);
                            locked_.store(true, std::memory_order_release);
                            AudioInfo new_info(active_rate_hz_, 2, config_.bits_per_sample);
                            setAudioInfo(new_info);
                            Serial.printf("[SPDIF] Locked: %lu Hz (%u-bit stereo PCM)\n",
                                          static_cast<unsigned long>(active_rate_hz_),
                                          static_cast<unsigned>(config_.bits_per_sample));
                        }
                    }
                    if (stream_locked_) {
                        pcm_batch_[batch_count_ * 2u]      = ds_.left_sample;
                        pcm_batch_[batch_count_ * 2u + 1u] = sample32;
                        ++batch_count_;
                        if (batch_count_ >= kBatchFrames) {
                            flushBatch();
                        }
                    }
                }
            } else {
                ++ds_.err_count;
            }
        }
        return;
    }

    if (cls == 3u) {
        ds_.in_preamble = true;
        ds_.pre_code    = 3u;
        ds_.pre_count   = 1u;
    }
}

void SPDIFInputESP32::spdifDecoderTaskCallback(void* arg) {
    auto* self = static_cast<SPDIFInputESP32*>(arg);
    uint32_t last_activity_ms = millis();

    while (self->running_.load(std::memory_order_acquire)) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (!self->running_.load(std::memory_order_acquire)) break;

        if (self->need_rearm_.exchange(false, std::memory_order_acq_rel)) {
            if (self->rx_channel_ != nullptr && self->rmt_dma_buf_ != nullptr) {
                rmt_receive(self->rx_channel_,
                            self->rmt_dma_buf_,
                            self->config_.rmt_mem_block_symbols * sizeof(rmt_symbol_word_t),
                            &self->rx_config_);
            }
        }

        const uint32_t tail  = self->sym_tail_.load(std::memory_order_relaxed);
        const uint32_t head  = self->sym_head_.load(std::memory_order_acquire);
        const uint32_t avail = head - tail;

        if (avail > 0u) {
            last_activity_ms = millis();
            for (uint32_t i = 0; i < avail; ++i) {
                const rmt_symbol_word_t sym = self->sym_ring_[(tail + i) & self->sym_ring_mask_];
                self->processPulse(sym.duration0);
                self->processPulse(sym.duration1);
            }
            self->sym_tail_.store(tail + avail, std::memory_order_release);
            self->flushBatch();

            const uint32_t total = self->ds_.good_subframes + self->ds_.err_count;
            if (self->histogram_.getTiming().timing_discovered && total >= 512u) {
                if (self->ds_.err_count * 4u > total) {
                    self->resetDecoder("sync/rate change");
                } else {
                    self->ds_.good_subframes = 0u;
                    self->ds_.err_count      = 0u;
                }
            }
        } else {
            const uint32_t now_ms = millis();
            if ((self->histogram_.getTiming().timing_discovered ||
                 self->histogram_.getTiming().total_samples > 0u) &&
                static_cast<uint32_t>(now_ms - last_activity_ms) >= kSignalTimeoutMs) {
                self->resetDecoder("no signal");
            }
        }
    }
    self->task_exited_.store(true, std::memory_order_release);
    vTaskDelete(nullptr);
}

bool IRAM_ATTR SPDIFInputESP32::rmtRxDoneCallback(rmt_channel_handle_t /*channel*/,
                                                  const rmt_rx_done_event_data_t* edata,
                                                  void* user_ctx) {
    auto* self = static_cast<SPDIFInputESP32*>(user_ctx);
    if (edata->flags.is_last) {
        self->need_rearm_.store(true, std::memory_order_release);
    }

    const size_t n = edata->num_symbols;
    if (n > 0u && edata->received_symbols != nullptr && self->sym_ring_ != nullptr) {
        const uint32_t head = self->sym_head_.load(std::memory_order_relaxed);
        const uint32_t tail = self->sym_tail_.load(std::memory_order_acquire);
        const uint32_t used = head - tail;
        const uint32_t free_slots = (used >= self->sym_ring_cap_) ? 0u : (self->sym_ring_cap_ - used);
        const uint32_t count = (n < free_slots) ? static_cast<uint32_t>(n) : free_slots;

        const rmt_symbol_word_t* src = edata->received_symbols;
        for (uint32_t i = 0; i < count; ++i) {
            self->sym_ring_[(head + i) & self->sym_ring_mask_] = src[i];
        }
        self->sym_head_.store(head + count, std::memory_order_release);
    }

    BaseType_t higher_priority_woken = pdFALSE;
    if (self->decoder_task_ != nullptr) {
        vTaskNotifyGiveFromISR(self->decoder_task_, &higher_priority_woken);
    }
    return higher_priority_woken == pdTRUE;
}

}  // namespace audio_tools
