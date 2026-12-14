#pragma GCC optimize("O3")
#include "audio_engine.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <driver/rtc_io.h>

// Disable ResampleStream's internal out_buffer so ResampleStream::flush() does
// not call p_out->flush() on AdaptiveResamplingStream's internal TransformationReader
// QueueStream (in audio-tools v1.3.0, QueueStream::flush() calls clear() and wipes out
// previously resampled audio on every 1024-byte flush, chopping USB/SPDIF blocks).
#define USE_RESAMPLE_BUFFER false

#include "AudioTools.h"
#include "AudioTools/Communication/AdaptiveResamplingStream.h"
#include "AudioTools/Communication/USB/USBAudioStream.h"
#include "AudioTools/Concurrency/RTOS/MutexRTOS.h"
#include "AudioTools/Concurrency/SynchronizedBuffer.h"

#include "config.h"
#include "pins_host.h"
#include "spdif_input_esp32.h"
#include "telemetry.h"

namespace {

using namespace audio_tools;

constexpr size_t   kBlockFrames       = 256u;  // 256 stereo 32-bit frames = 2048 B (~2.67 ms at 96 kHz)
constexpr size_t   kBlockSamples      = kBlockFrames * AUDIO_CHANNELS;
constexpr size_t   kBlockBytes        = kBlockSamples * sizeof(int32_t);
constexpr size_t   kUsbAsrcRingBytes  = 32768u;  // 4096 stereo 32-bit frames (~42.7 ms at 96 kHz; ±21.3 ms margin around 50%)
constexpr size_t   kSpdifAsrcRingBytes= 32768u;  // 4096 stereo 32-bit frames (~42.7 ms at 96 kHz; ±21.3 ms margin around 50%)
constexpr size_t   kFeedChunkBytes    = 2048u;   // 256 stereo 32-bit frames (~2.67 ms at 96 kHz)
constexpr uint32_t kUsbIdleTimeoutMs  = 80u;

// Digital sources (BT, USB, SPDIF): any non-zero sample triggers detection.
// Analog ADC (Source 1): -80 dBFS in signed 32-bit magnitude: 10^(-80/20) * 2^31 = 214,748.
constexpr uint32_t kDigitalDetectThresholdAbs = AUDIO_DETECT_DIGITAL_MIN_ABS;
constexpr uint32_t kAnalogDetectThresholdAbs  = 214748u;
constexpr float    kHalfPi                    = 1.5707963267948966f;

const AudioInfo kHostAudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);

// ---------------------------------------------------------------------------
// Logarithmic -80 dB .. 0 dB VolumeControl for audio_tools::VolumeStream
// Maps normalized vol [0.00 .. 1.00] -> -80 dB .. 0 dB, muting to 0.0 at <= 0.0
// ---------------------------------------------------------------------------
class DbLogVolumeControl : public VolumeControl {
public:
    float getVolumeFactor(float volume) override {
        if (volume <= 0.0f) return 0.0f;
        if (volume >= 1.0f) return 1.0f;
        const float db = VOLUME_MIN_DB + volume * (VOLUME_MAX_DB - VOLUME_MIN_DB);
        return powf(10.0f, db / 20.0f);
    }
};

// Lightweight zero-copy AudioStream adapter over a static per-block buffer for InputMixer / VolumeStream
class BlockReadStream : public AudioStream {
public:
    void setBlock(const int32_t* data, size_t byteLen) {
        buf_ = reinterpret_cast<const uint8_t*>(data);
        len_ = byteLen;
        pos_ = 0u;
    }

    size_t readBytes(uint8_t* dst, size_t len) override {
        if (buf_ == nullptr || pos_ >= len_ || len == 0u) return 0u;
        const size_t avail = len_ - pos_;
        const size_t n = (len < avail) ? len : avail;
        std::memcpy(dst, buf_ + pos_, n);
        pos_ += n;
        return n;
    }

    int available() override {
        return (buf_ == nullptr || pos_ >= len_) ? 0 : static_cast<int>(len_ - pos_);
    }

private:
    const uint8_t* buf_ = nullptr;
    size_t         len_ = 0u;
    size_t         pos_ = 0u;
};

// ---------------------------------------------------------------------------
// Hardware Audio Streams & audio-tools v1.3.0 Processing Objects
// ---------------------------------------------------------------------------
I2SStream          g_codecI2s;   // I2S_NUM_0: TI TAC5242 full-duplex (RXTX_MODE) leader
I2SStream          g_btI2s;      // I2S_NUM_1: ESP32-BT RX_MODE leader
USBAudioStream     g_usbStream;  // audio-tools v1.3.0 USBAudioStream (USBAudioDeviceESP32)
SPDIFInput         g_spdifIn;    // RMT RX on GPIO 3 (SPDIFInputESP32)

// USB Rate Converter + ASRC (Core 0 usb_feed -> Core 1 audio_rt)
// Keep stepRangePercent <= 0.5% so AdaptiveResamplingBuffer's TransformationReader never
// crosses its 1% byte_factor_changed threshold (which resizes read buffer to non-8-byte multiples).
RingBuffer<uint8_t>         g_usbAsrcRing{kUsbAsrcRingBytes};
MutexRecursiveRTOS          g_usbAsrcMutex;
SynchronizedBuffer<uint8_t> g_usbAsrcSyncBuf{g_usbAsrcRing, g_usbAsrcMutex, true};
AdaptiveResamplingStream    g_usbAsrc{g_usbAsrcSyncBuf, 0.5f};
ResampleStream              g_usbRateConv{g_usbAsrc};

// S/PDIF Rate Converter + ASRC (Core 0 spdif_feed -> Core 1 audio_rt)
RingBuffer<uint8_t>         g_spdifAsrcRing{kSpdifAsrcRingBytes};
MutexRecursiveRTOS          g_spdifAsrcMutex;
SynchronizedBuffer<uint8_t> g_spdifAsrcSyncBuf{g_spdifAsrcRing, g_spdifAsrcMutex, true};
AdaptiveResamplingStream    g_spdifAsrc{g_spdifAsrcSyncBuf, 0.5f};
ResampleStream              g_spdifRateConv{g_spdifAsrc};

// Per-input VolumeStream + InputMixer<int32_t> + Master VolumeStream + VolumeMeters
DbLogVolumeControl    g_dbVolumeCtrl;
BlockReadStream       g_inputBlockStreams[AUDIO_INPUT_COUNT];
VolumeStream          g_inputVolStreams[AUDIO_INPUT_COUNT];
InputMixer<int32_t>   g_inputMixer;
BlockReadStream       g_mixBlockStream;
VolumeStream          g_masterVolStream;
VolumeMeter           g_inputMeters[AUDIO_INPUT_COUNT];
VolumeMeter           g_outMeter;
FftProcessor          g_fft;

// Static internal-SRAM audio block buffers for Core 1 (never PSRAM, never heap-allocated)
int32_t g_inputBufs[AUDIO_INPUT_COUNT][kBlockSamples];
int32_t g_mixBuf[kBlockSamples];
int32_t g_outBuf[kBlockSamples];

// Lock-free double-buffered snapshot of BT/Analog/Output blocks for Core 0 VolumeMeter task
// (keeps 3x VolumeMeter float/mod loops off Core 1, saving ~585 us/block = ~22% CPU1).
struct MeterSnapshot {
    int32_t bt[kBlockSamples];
    int32_t ana[kBlockSamples];
    int32_t out[kBlockSamples];
    size_t  frameCount;
    bool    jackIn;
};
MeterSnapshot          g_meterSnap[2];
std::atomic<uint8_t>   g_meterWriteIdx{0};
std::atomic<bool>      g_meterSnapReady{false};
TaskHandle_t           g_meterTaskHandle = nullptr;

// Cross-core USB & S/PDIF coordination
std::atomic<bool>     g_usbReady{false};
std::atomic<bool>     g_usbFeedActive{false};
std::atomic<uint32_t> g_usbPendingRate{AUDIO_SAMPLE_RATE};
std::atomic<bool>     g_usbReconfigRequested{false};
std::atomic<bool>     g_usbResetRequested{false};
std::atomic<bool>     g_usbFeedPaused{false};
std::atomic<uint32_t> g_usbAsrcWriteDrops{0};
std::atomic<uint32_t> g_usbAsrcUnderflows{0};
std::atomic<uint32_t> g_usbResets{0};

class UsbRateObserver : public AudioInfoSupport {
public:
    void setAudioInfo(AudioInfo info) override {
        if (info.sample_rate > 0) {
            g_usbPendingRate.store(static_cast<uint32_t>(info.sample_rate), std::memory_order_release);
            g_usbReconfigRequested.store(true, std::memory_order_release);
        }
    }
    AudioInfo audioInfo() override {
        return AudioInfo(g_usbPendingRate.load(std::memory_order_acquire),
                         AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
    }
};

UsbRateObserver g_usbRateObserver;

std::atomic<bool>     g_spdifReady{false};
std::atomic<bool>     g_spdifFeedActive{false};
std::atomic<uint32_t> g_spdifPendingRate{AUDIO_SAMPLE_RATE};
std::atomic<bool>     g_spdifReconfigRequested{false};
std::atomic<bool>     g_spdifResetRequested{false};
std::atomic<bool>     g_spdifFeedPaused{false};

class SpdifRateObserver : public AudioInfoSupport {
public:
    void setAudioInfo(AudioInfo info) override {
        if (info.sample_rate > 0) {
            g_spdifPendingRate.store(static_cast<uint32_t>(info.sample_rate), std::memory_order_release);
            g_spdifReconfigRequested.store(true, std::memory_order_release);
        }
    }
    AudioInfo audioInfo() override {
        return AudioInfo(g_spdifPendingRate.load(std::memory_order_acquire),
                         AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
    }
};

SpdifRateObserver g_spdifRateObserver;

// Telemetry & lock-free Core 0 -> Core 1 mixer/volume parameters
std::atomic<uint32_t> g_blocksTransferred{0};
std::atomic<uint32_t> g_inputPeakLeftAbs[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_inputPeakRightAbs[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_outPeakLeftAbs{0};
std::atomic<uint32_t> g_outPeakRightAbs{0};
std::atomic<uint8_t>  g_sourceSignalMask{0};
std::atomic<uint8_t>  g_inputMuteMask{0};
std::atomic<bool>     g_analogJackConnected{false};

// Core 0 writes normalized [0.0..1.0] channel volumes for VolumeStream; Core 1 applies on dirty
std::atomic<float>    g_targetInVolL[AUDIO_INPUT_COUNT];
std::atomic<float>    g_targetInVolR[AUDIO_INPUT_COUNT];
std::atomic<float>    g_targetMasterVolNorm{0.75f};  // -20 dB default
std::atomic<bool>     g_mixParamsDirty{true};

// Core 0 control shadow so setInputMuted() preserves vol/pan
float  g_shadowInVolDb[AUDIO_INPUT_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
int8_t g_shadowInPan[AUDIO_INPUT_COUNT]   = {0, 0, 0, 0};
bool   g_shadowInMuted[AUDIO_INPUT_COUNT] = {false, false, false, false};

inline uint32_t meterFloatToAbs32(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 2147483648.0f) return 0x80000000u;
    return static_cast<uint32_t>(v);
}

inline void updateAtomicMax(std::atomic<uint32_t>& target, uint32_t value) {
    uint32_t prev = target.load(std::memory_order_relaxed);
    while (value > prev &&
           !target.compare_exchange_weak(prev, value, std::memory_order_relaxed)) {
    }
}

float dbToNormVol(float db, bool muted) {
    if (muted || db <= VOLUME_MIN_DB) return 0.0f;
    if (db >= VOLUME_MAX_DB) return 1.0f;
    return (db - VOLUME_MIN_DB) / (VOLUME_MAX_DB - VOLUME_MIN_DB);
}

void applyInputMixAtomics(uint8_t idx) {
    const float  volDb  = g_shadowInVolDb[idx];
    const int8_t panPct = g_shadowInPan[idx];
    const bool   muted  = g_shadowInMuted[idx] || (volDb <= VOLUME_MIN_DB);

    float p = static_cast<float>(panPct) / 100.0f;
    if (p < -1.0f) p = -1.0f;
    if (p > 1.0f)  p = 1.0f;

    // Constant-power stereo balance with unity (0 dB) gain at center
    float dbL = volDb;
    float dbR = volDb;
    if (p > 0.0f) {
        const float c = cosf(p * kHalfPi);
        dbL = (c <= 1e-4f) ? VOLUME_MIN_DB : (volDb + 20.0f * log10f(c));
    } else if (p < 0.0f) {
        const float c = cosf(-p * kHalfPi);
        dbR = (c <= 1e-4f) ? VOLUME_MIN_DB : (volDb + 20.0f * log10f(c));
    }

    g_targetInVolL[idx].store(dbToNormVol(dbL, muted), std::memory_order_relaxed);
    g_targetInVolR[idx].store(dbToNormVol(dbR, muted), std::memory_order_relaxed);

    const uint8_t bit = static_cast<uint8_t>(1u << idx);
    if (muted) {
        g_inputMuteMask.fetch_or(bit, std::memory_order_relaxed);
    } else {
        g_inputMuteMask.fetch_and(static_cast<uint8_t>(~bit), std::memory_order_relaxed);
    }
    g_mixParamsDirty.store(true, std::memory_order_release);
}

inline void analyzeSourceBlock(AudioInputSource src,
                               const int32_t* samples,
                               size_t frameCount,
                               bool enabled) {
    const uint8_t idx = static_cast<uint8_t>(src);
    const uint8_t bit = static_cast<uint8_t>(1u << idx);
    const bool muted  = (g_inputMuteMask.load(std::memory_order_relaxed) & bit) != 0u;

    if (!enabled || muted || samples == nullptr || frameCount == 0u) {
        return;
    }

    const size_t byteLen = frameCount * AUDIO_CHANNELS * sizeof(int32_t);
    g_inputMeters[idx].write(reinterpret_cast<const uint8_t*>(samples), byteLen);
    const uint32_t peakL = meterFloatToAbs32(g_inputMeters[idx].volume(0));
    const uint32_t peakR = meterFloatToAbs32(g_inputMeters[idx].volume(1));
    updateAtomicMax(g_inputPeakLeftAbs[idx], peakL);
    updateAtomicMax(g_inputPeakRightAbs[idx], peakR);

    const uint32_t thresholdAbs = (src == AudioInputSource::Analog)
                                      ? kAnalogDetectThresholdAbs
                                      : kDigitalDetectThresholdAbs;
    if (peakL >= thresholdAbs || peakR >= thresholdAbs) {
        g_sourceSignalMask.fetch_or(bit, std::memory_order_relaxed);
    }
}

// ---------------------------------------------------------------------------
// Core 0: Runs audio_tools::VolumeMeter for BT, Analog, and Output blocks
// ---------------------------------------------------------------------------
void meterCore0Task(void* /*param*/) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (!g_meterSnapReady.exchange(false, std::memory_order_acq_rel)) {
            continue;
        }
        const uint8_t rIdx = static_cast<uint8_t>(1u - g_meterWriteIdx.load(std::memory_order_acquire));
        const MeterSnapshot& snap = g_meterSnap[rIdx];
        if (snap.frameCount == 0u) continue;

        analyzeSourceBlock(AudioInputSource::Bluetooth, snap.bt,  snap.frameCount, true);
        analyzeSourceBlock(AudioInputSource::Analog,    snap.ana, snap.frameCount, snap.jackIn);

        const size_t byteLen = snap.frameCount * AUDIO_CHANNELS * sizeof(int32_t);
        g_outMeter.write(reinterpret_cast<const uint8_t*>(snap.out), byteLen);
        updateAtomicMax(g_outPeakLeftAbs,  meterFloatToAbs32(g_outMeter.volume(0)));
        updateAtomicMax(g_outPeakRightAbs, meterFloatToAbs32(g_outMeter.volume(1)));
    }
}

// ---------------------------------------------------------------------------
// Core 0: Drains audio-tools USBAudioStream -> ResampleStream (to 96 kHz) -> AdaptiveResamplingStream
// ---------------------------------------------------------------------------
void usbFeedTask(void* /*param*/) {
    static uint8_t feedBuf[kFeedChunkBytes];
    bool     wasStreaming = false;
    uint32_t activeRate   = AUDIO_SAMPLE_RATE;
    uint32_t lastRxMs     = 0u;

    uint8_t  usbMeterDecim = 0u;
    for (;;) {
        const bool streaming = g_usbStream.isStreamingActiveRx();
        if (streaming != wasStreaming) {
            wasStreaming = streaming;
            Serial.printf("[USB] Audio stream %s (%lu Hz / 32-bit stereo)\n",
                          streaming ? "STARTED" : "STOPPED",
                          static_cast<unsigned long>(activeRate));
            if (!streaming) {
                g_usbFeedActive.store(false, std::memory_order_release);
                g_usbResetRequested.store(true, std::memory_order_release);
            }
        }

        if (g_usbReconfigRequested.exchange(false, std::memory_order_acq_rel)) {
            const uint32_t newRate = g_usbPendingRate.load(std::memory_order_acquire);
            if (newRate > 0u && newRate != activeRate) {
                activeRate = newRate;
                AudioInfo inInfo(activeRate, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
                g_usbRateConv.end();
                g_usbRateConv.begin(inInfo, AUDIO_SAMPLE_RATE);
                Serial.printf("[USB] ResampleStream configured: %lu Hz -> %lu Hz (32-bit stereo)\n",
                              static_cast<unsigned long>(activeRate),
                              static_cast<unsigned long>(AUDIO_SAMPLE_RATE));
            }
            g_usbResetRequested.store(true, std::memory_order_release);
        }

        if (g_usbResetRequested.load(std::memory_order_acquire)) {
            g_usbFeedPaused.store(true, std::memory_order_release);
            while (!streaming && g_usbStream.available() > 0) {
                size_t toDrop = static_cast<size_t>(g_usbStream.available());
                if (toDrop > sizeof(feedBuf)) toDrop = sizeof(feedBuf);
                g_usbStream.readBytes(feedBuf, toDrop);
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        g_usbFeedPaused.store(false, std::memory_order_release);

        bool gotAny = false;
        while (g_usbStream.available() >= 8) {
            size_t toRead = static_cast<size_t>(g_usbStream.available());
            if (toRead > sizeof(feedBuf)) toRead = sizeof(feedBuf);
            toRead &= ~static_cast<size_t>(7u);  // Whole 8-byte stereo int32 frames
            const size_t got = g_usbStream.readBytes(feedBuf, toRead);
            if (got == 0u) break;
            if ((++usbMeterDecim & 3u) == 0u) {
                analyzeSourceBlock(AudioInputSource::Usb,
                                   reinterpret_cast<const int32_t*>(feedBuf),
                                   got / (AUDIO_CHANNELS * sizeof(int32_t)),
                                   true);
            }
            if (activeRate == AUDIO_SAMPLE_RATE) {
                const size_t wr = g_usbAsrc.write(feedBuf, got);
                if (wr < got) {
                    g_usbAsrcWriteDrops.fetch_add(1u, std::memory_order_relaxed);
                }
            } else {
                g_usbRateConv.write(feedBuf, got);
            }
            g_usbFeedActive.store(true, std::memory_order_release);
            lastRxMs = millis();
            gotAny = true;
        }

        if (!gotAny) {
            if (g_usbFeedActive.load(std::memory_order_relaxed) &&
                static_cast<uint32_t>(millis() - lastRxMs) >= kUsbIdleTimeoutMs) {
                g_usbFeedActive.store(false, std::memory_order_release);
                g_usbResetRequested.store(true, std::memory_order_release);
            }
            // Sleep 10 ms when USB is idle/not streaming (100 Hz) and 2 ms when streaming (~500 Hz, low ripple)
            vTaskDelay(pdMS_TO_TICKS(streaming ? 2 : 10));
        }
    }
}

// ---------------------------------------------------------------------------
// Core 0: Drains SPDIFInputESP32 -> ResampleStream (to 96 kHz) -> AdaptiveResamplingStream
// ---------------------------------------------------------------------------
void spdifFeedTask(void* /*param*/) {
    static uint8_t feedBuf[kFeedChunkBytes];
    bool     wasLocked       = false;
    uint32_t activeRate      = AUDIO_SAMPLE_RATE;
    uint8_t  spdifMeterDecim = 0u;

    for (;;) {
        const bool locked = g_spdifIn.isLocked();
        if (locked != wasLocked) {
            wasLocked = locked;
            if (!locked) {
                g_spdifFeedActive.store(false, std::memory_order_release);
                g_spdifResetRequested.store(true, std::memory_order_release);
            }
        }

        if (g_spdifReconfigRequested.exchange(false, std::memory_order_acq_rel)) {
            const uint32_t newRate = g_spdifPendingRate.load(std::memory_order_acquire);
            if (newRate > 0u && newRate != activeRate) {
                activeRate = newRate;
                AudioInfo inInfo(activeRate, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
                g_spdifRateConv.end();
                g_spdifRateConv.begin(inInfo, AUDIO_SAMPLE_RATE);
                Serial.printf("[SPDIF] ResampleStream configured: %lu Hz -> %lu Hz (32-bit stereo)\n",
                              static_cast<unsigned long>(activeRate),
                              static_cast<unsigned long>(AUDIO_SAMPLE_RATE));
            }
            g_spdifResetRequested.store(true, std::memory_order_release);
        }

        if (g_spdifResetRequested.load(std::memory_order_acquire)) {
            g_spdifFeedPaused.store(true, std::memory_order_release);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        g_spdifFeedPaused.store(false, std::memory_order_release);

        const int avail = g_spdifIn.available();
        if (locked && avail >= 8) {
            size_t toRead = static_cast<size_t>(avail);
            if (toRead > sizeof(feedBuf)) toRead = sizeof(feedBuf);
            toRead &= ~static_cast<size_t>(7u);  // Whole 8-byte stereo int32 frames
            const size_t got = g_spdifIn.readBytes(feedBuf, toRead);
            if (got > 0u) {
                if ((++spdifMeterDecim & 3u) == 0u) {
                    analyzeSourceBlock(AudioInputSource::Spdif,
                                       reinterpret_cast<const int32_t*>(feedBuf),
                                       got / (AUDIO_CHANNELS * sizeof(int32_t)),
                                       true);
                }
                if (activeRate == AUDIO_SAMPLE_RATE) {
                    g_spdifAsrc.write(feedBuf, got);
                } else {
                    g_spdifRateConv.write(feedBuf, got);
                }
                g_spdifFeedActive.store(true, std::memory_order_release);
                continue;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ---------------------------------------------------------------------------
// Core 1: Real-time 96 kHz / 32-bit 4-input InputMixer + VolumeStream + Codec DAC TX
// ---------------------------------------------------------------------------
void audioRealtimeTask(void* /*param*/) {
    // Re-prime Codec DAC TX DMA right as the real-time loop starts (after setup()
    // delays such as hardware startup unmute have elapsed) so TX starts with a
    // 2-block (~5.33 ms) cushion and never underruns on GPIO 7.
    std::memset(g_outBuf, 0, sizeof(g_outBuf));
    for (int i = 0; i < 2; ++i) {
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), kBlockBytes);
    }

    for (;;) {
        // 0. Service pending async ASRC resets once Core 0 feed tasks are paused
        if (g_usbResetRequested.load(std::memory_order_acquire) &&
            g_usbFeedPaused.load(std::memory_order_acquire)) {
            g_usbResetRequested.store(false, std::memory_order_release);
            g_usbResets.fetch_add(1u, std::memory_order_relaxed);
            g_usbAsrc.end();
            g_usbAsrcSyncBuf.reset();
            g_usbAsrc.begin(kHostAudioInfo);
        }
        if (g_spdifResetRequested.load(std::memory_order_acquire) &&
            g_spdifFeedPaused.load(std::memory_order_acquire)) {
            g_spdifResetRequested.store(false, std::memory_order_release);
            g_spdifAsrc.end();
            g_spdifAsrcSyncBuf.reset();
            g_spdifAsrc.begin(kHostAudioInfo);
        }

        // 1. Read Analog Codec ADC RX (I2S_NUM_0, full-duplex leader) — paces the 96 kHz
        //    loop in lockstep with Codec DAC TX (I2S_NUM_0) so TX never drifts or underruns.
        const size_t anaBytes = g_codecI2s.readBytes(
            reinterpret_cast<uint8_t*>(g_inputBufs[1]),
            kBlockBytes);
        if (anaBytes == 0u) {
            continue;
        }
        const size_t frameCount = anaBytes / (sizeof(int32_t) * AUDIO_CHANNELS);
        const size_t blockBytes = frameCount * sizeof(int32_t) * AUDIO_CHANNELS;

        // 2. Read Bluetooth I2S (I2S_NUM_1, leader RX; bounded 5 ms wait)
        size_t btBytes = g_btI2s.readBytes(
            reinterpret_cast<uint8_t*>(g_inputBufs[0]),
            blockBytes);
        btBytes &= ~static_cast<size_t>(7u);  // Keep 8-byte stereo int32 frame alignment
        if (btBytes < blockBytes) {
            std::memset(reinterpret_cast<uint8_t*>(g_inputBufs[0]) + btBytes, 0, blockBytes - btBytes);
        }

        // Gated by hardware analog jack detect: muted when jack is unplugged.
        const bool jackIn = g_analogJackConnected.load(std::memory_order_relaxed);
        if (!jackIn) {
            std::memset(g_inputBufs[1], 0, blockBytes);
        }

        // 3. Read USB Audio from AdaptiveResamplingStream (strictly non-blocking)
        bool usbActive = false;
        if (g_usbReady.load(std::memory_order_relaxed) &&
            g_usbFeedActive.load(std::memory_order_acquire) &&
            !g_usbResetRequested.load(std::memory_order_acquire) &&
            g_usbAsrc.isPrimed()) {
            size_t got = g_usbAsrc.readBytes(reinterpret_cast<uint8_t*>(g_inputBufs[2]), blockBytes);
            got &= ~static_cast<size_t>(7u);
            if (got < blockBytes) {
                g_usbAsrcUnderflows.fetch_add(1u, std::memory_order_relaxed);
                std::memset(reinterpret_cast<uint8_t*>(g_inputBufs[2]) + got, 0, blockBytes - got);
            }
            usbActive = (got > 0u);
        } else {
            std::memset(g_inputBufs[2], 0, blockBytes);
        }

        // 4. Read S/PDIF Audio from AdaptiveResamplingStream (strictly non-blocking)
        bool spdifActive = false;
        if (g_spdifReady.load(std::memory_order_relaxed) &&
            g_spdifFeedActive.load(std::memory_order_acquire) &&
            !g_spdifResetRequested.load(std::memory_order_acquire) &&
            g_spdifAsrc.isPrimed()) {
            size_t got = g_spdifAsrc.readBytes(reinterpret_cast<uint8_t*>(g_inputBufs[3]), blockBytes);
            got &= ~static_cast<size_t>(7u);
            if (got < blockBytes) {
                std::memset(reinterpret_cast<uint8_t*>(g_inputBufs[3]) + got, 0, blockBytes - got);
            }
            spdifActive = (got > 0u);
        } else {
            std::memset(g_inputBufs[3], 0, blockBytes);
        }

        // 5. Apply updated per-input & master VolumeStream levels on Core 1
        if (g_mixParamsDirty.exchange(false, std::memory_order_acq_rel)) {
            for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
                g_inputVolStreams[i].setVolume(g_targetInVolL[i].load(std::memory_order_relaxed), 0);
                g_inputVolStreams[i].setVolume(g_targetInVolR[i].load(std::memory_order_relaxed), 1);
            }
            g_masterVolStream.setVolume(g_targetMasterVolNorm.load(std::memory_order_relaxed));
        }

        // Keep all 4 InputMixer weights permanently locked at 100 (fixed 1/4 = -12.04 dB
        // denominator) to match the external +12 dB analog preamp stage on the codec output.
        // Disconnected/unprimed sources are zero-filled above and muted sources have 0.0 volume.
        const uint8_t muteMask = g_inputMuteMask.load(std::memory_order_relaxed);
        const bool srcPresent[AUDIO_INPUT_COUNT] = {true, jackIn, usbActive, spdifActive};
        bool anyActive = false;
        for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
            g_inputBlockStreams[i].setBlock(g_inputBufs[i], blockBytes);
            if (srcPresent[i] && ((muteMask & (1u << i)) == 0u)) {
                anyActive = true;
            }
        }

        // 6. Mix all 4 inputs via audio_tools::InputMixer<int32_t> (fixed 1/4 gain)
        if (anyActive) {
            const size_t mixed = g_inputMixer.readBytes(reinterpret_cast<uint8_t*>(g_mixBuf), blockBytes);
            if (mixed < blockBytes) {
                std::memset(reinterpret_cast<uint8_t*>(g_mixBuf) + mixed, 0, blockBytes - mixed);
            }
        } else {
            std::memset(g_mixBuf, 0, blockBytes);
        }

        // 8. Apply Master Volume via audio_tools::VolumeStream
        g_mixBlockStream.setBlock(g_mixBuf, blockBytes);
        const size_t outBytes = g_masterVolStream.readBytes(reinterpret_cast<uint8_t*>(g_outBuf), blockBytes);
        if (outBytes < blockBytes) {
            std::memset(reinterpret_cast<uint8_t*>(g_outBuf) + outBytes, 0, blockBytes - outBytes);
        }

        // 9. Write post-volume audio to Codec DAC TX (I2S_NUM_0)
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), blockBytes);

        // 10. Publish BT/Analog/Output blocks to Core 0 VolumeMeter task every 4th block (~93.8 Hz,
        //     ~5x faster than 20 Hz UI meters while cutting Core 0 VolumeMeter CPU load by 75%).
        const uint32_t blkIdx = g_blocksTransferred.load(std::memory_order_relaxed);
        if ((blkIdx & 3u) == 0u &&
            !g_meterSnapReady.load(std::memory_order_acquire) &&
            g_meterTaskHandle != nullptr) {
            const uint8_t wIdx = g_meterWriteIdx.load(std::memory_order_relaxed);
            MeterSnapshot& snap = g_meterSnap[wIdx];
            std::memcpy(snap.bt,  g_inputBufs[0], blockBytes);
            if (jackIn) {
                std::memcpy(snap.ana, g_inputBufs[1], blockBytes);
            }
            std::memcpy(snap.out, g_outBuf, blockBytes);
            snap.frameCount = frameCount;
            snap.jackIn     = jackIn;
            g_meterWriteIdx.store(static_cast<uint8_t>(1u - wIdx), std::memory_order_release);
            g_meterSnapReady.store(true, std::memory_order_release);
            xTaskNotifyGive(g_meterTaskHandle);
        }

        // 11. Feed selected 96 kHz stereo tap to Core 0 FFT processor (lock-free, non-blocking)
        const int32_t* fftTap = g_outBuf;
        switch (g_fft.source()) {
            case FftSource::Bluetooth: fftTap = g_inputBufs[0]; break;
            case FftSource::Analog:    fftTap = g_inputBufs[1]; break;
            case FftSource::Usb:       fftTap = g_inputBufs[2]; break;
            case FftSource::Spdif:     fftTap = g_inputBufs[3]; break;
            case FftSource::Output:
            default:                   fftTap = g_outBuf;       break;
        }
        g_fft.pushStereoBlock(fftTap, frameCount);

        g_blocksTransferred.fetch_add(1u, std::memory_order_relaxed);
    }
}

}  // namespace

bool AudioEngine::begin() {
    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputPeakLeftAbs[i].store(0u, std::memory_order_relaxed);
        g_inputPeakRightAbs[i].store(0u, std::memory_order_relaxed);
        applyInputMixAtomics(i);
    }
    g_outPeakLeftAbs.store(0u, std::memory_order_relaxed);
    g_outPeakRightAbs.store(0u, std::memory_order_relaxed);
    g_sourceSignalMask.store(0u, std::memory_order_relaxed);

    // 1. I2S_NUM_0: TI TAC5242 Codec in full-duplex (RXTX_MODE) leader configuration
    //    Ensure GPIO 15 (XTAL_32K_P / RTC_GPIO15) is detached from RTC IO mux before I2S RX init.
    rtc_gpio_deinit(static_cast<gpio_num_t>(PIN_CODEC_I2S_DIN));
    auto codecCfg = g_codecI2s.defaultConfig(RXTX_MODE);
    codecCfg.port_no         = 0;
    codecCfg.is_master       = true;
    codecCfg.i2s_format      = I2S_STD_FORMAT;
    codecCfg.sample_rate     = AUDIO_SAMPLE_RATE;
    codecCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    codecCfg.channels        = AUDIO_CHANNELS;
    codecCfg.pin_bck         = PIN_CODEC_I2S_BCLK;
    codecCfg.pin_ws          = PIN_CODEC_I2S_WCLK;
    codecCfg.pin_data        = PIN_CODEC_I2S_DOUT;
    codecCfg.pin_data_rx     = PIN_CODEC_I2S_DIN;
    codecCfg.pin_mck         = -1;  // Codec derives clocks from BCLK in Target I2S mode
    codecCfg.buffer_count    = 4;
    codecCfg.buffer_size     = kBlockFrames;  // 256 frames per DMA descriptor (<= 511 max)
    codecCfg.auto_clear      = true;
    codecCfg.use_apll        = false;

    const bool codecOk = g_codecI2s.begin(codecCfg);
    Serial.printf("[AUDIO] Codec I2S0 (RXTX leader) init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DOUT=%d DIN=%d)\n",
                  codecOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_CODEC_I2S_BCLK,
                  PIN_CODEC_I2S_WCLK,
                  PIN_CODEC_I2S_DOUT,
                  PIN_CODEC_I2S_DIN);
    if (!codecOk) {
        return false;
    }

    // Prime Codec DAC TX DMA with silence so clocks are active and output is quiet
    std::memset(g_outBuf, 0, sizeof(g_outBuf));
    for (int i = 0; i < 4; ++i) {
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), sizeof(g_outBuf));
    }

    // 2. I2S_NUM_1: Bluetooth I2S in RX_MODE leader configuration
    // NOTE: GPIO 8 (PIN_BT_I2S_DOUT) is intentionally unused and kept driven LOW.
    auto btCfg = g_btI2s.defaultConfig(RX_MODE);
    btCfg.port_no         = 1;
    btCfg.is_master       = true;
    btCfg.i2s_format      = I2S_STD_FORMAT;
    btCfg.sample_rate     = AUDIO_SAMPLE_RATE;
    btCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    btCfg.channels        = AUDIO_CHANNELS;
    btCfg.pin_bck         = PIN_BT_I2S_BCLK;
    btCfg.pin_ws          = PIN_BT_I2S_WCLK;
    btCfg.pin_data        = -1;  // Unused TX pin
    btCfg.pin_data_rx     = PIN_BT_I2S_DIN;
    btCfg.pin_mck         = -1;
    btCfg.buffer_count    = 4;
    btCfg.buffer_size     = kBlockFrames;  // 256 frames per DMA descriptor (<= 511 max)
    btCfg.auto_clear      = true;
    btCfg.use_apll        = false;

    const bool btOk = g_btI2s.begin(btCfg);
    if (btOk) {
        static_cast<I2SDriverESP32V1*>(g_btI2s.driver())->setWaitTimeReadMs(5);
    }
    Serial.printf("[AUDIO] BT I2S1 (RX leader) init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DIN=%d)\n",
                  btOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_BT_I2S_BCLK,
                  PIN_BT_I2S_WCLK,
                  PIN_BT_I2S_DIN);
    if (!btOk) {
        return false;
    }

    // 3. USB Audio (audio-tools USBAudioStream -> ResampleStream -> AdaptiveResamplingStream)
    //    Initialize USBAudioStream from Core 0 so the ESP32-S3 USB-OTG DWC2 ISR is pinned
    //    to Core 0 instead of Core 1 (keeping 1000 USB ISRs/s off the real-time audio core).
    //    Critically-damped PID & ±0.5% range prevent bang-bang limit cycling (default p=0.005
    //    slams step_size into ±2% rails on a 4% fill error) and stay inside TransformationReader's
    //    1% byte_factor_changed deadband (avoiding non-8-byte read buffer resizes).
    g_usbAsrc.setStepRangePercent(0.5f);
    g_usbAsrc.setStartFillPercent(50.0f);
    g_usbAsrc.setPIDParameters(0.00015f, 0.00001f, 0.00005f);
    g_usbAsrc.setMinRecalculateInterval(20);
    g_usbAsrc.setMaxStepChangeRate(0.01f);
    const bool usbAsrcOk = g_usbAsrc.begin(kHostAudioInfo);
    const bool usbConvOk = g_usbRateConv.begin(kHostAudioInfo, AUDIO_SAMPLE_RATE);

    g_usbStream.addNotifyAudioChange(g_usbRateObserver);
    struct UsbCore0InitCtx {
        SemaphoreHandle_t done;
        bool              ok;
    } usbInitCtx{xSemaphoreCreateBinary(), false};

    xTaskCreatePinnedToCore(
        [](void* arg) {
            auto* ctx = static_cast<UsbCore0InitCtx*>(arg);
            auto usbCfg = g_usbStream.defaultConfig(RX_MODE);
            usbCfg.sample_rate              = AUDIO_SAMPLE_RATE;
            usbCfg.channels                 = AUDIO_CHANNELS;
            usbCfg.bits_per_sample          = AUDIO_BITS_PER_SAMPLE;
            usbCfg.enable_ep_out            = true;
            usbCfg.enable_ep_in             = false;
            usbCfg.enable_feedback_ep       = false;
            usbCfg.enable_multi_sample_rate = false;
            usbCfg.volume_active            = true;
            usbCfg.vid                      = 0x303Au;
            usbCfg.pid                      = 0x40A1u;
            usbCfg.product                  = DEFAULT_DEVICE_NAME;
            usbCfg.manufacturer             = "Preamp ESP32";
            usbCfg.self_powered             = true;
            usbCfg.begin_usb                = true;
            ctx->ok = g_usbStream.begin(usbCfg);
            xSemaphoreGive(ctx->done);
            vTaskDelete(nullptr);
        },
        "usb_init", 4096, &usbInitCtx, 4, nullptr, 0);

    if (usbInitCtx.done != nullptr) {
        xSemaphoreTake(usbInitCtx.done, pdMS_TO_TICKS(3000));
        vSemaphoreDelete(usbInitCtx.done);
    }
    const bool usbStreamOk = usbInitCtx.ok;
    const bool usbOk       = usbAsrcOk && usbConvOk && usbStreamOk;
    g_usbReady.store(usbOk, std::memory_order_release);
    Serial.printf("[USB] USBAudioStream + AdaptiveResamplingStream init: %s (product='%s', %lu Hz/%u-bit, ring=%zu B)\n",
                  usbOk ? "OK" : "FAILED",
                  DEFAULT_DEVICE_NAME,
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  kUsbAsrcRingBytes);

    // 4. S/PDIF Input (SPDIFInputESP32 -> ResampleStream -> AdaptiveResamplingStream)
    g_spdifAsrc.setStepRangePercent(0.5f);
    g_spdifAsrc.setStartFillPercent(50.0f);
    g_spdifAsrc.setPIDParameters(0.00015f, 0.00001f, 0.00005f);
    g_spdifAsrc.setMinRecalculateInterval(20);
    g_spdifAsrc.setMaxStepChangeRate(0.01f);
    const bool spdifAsrcOk = g_spdifAsrc.begin(kHostAudioInfo);
    const bool spdifConvOk = g_spdifRateConv.begin(kHostAudioInfo, AUDIO_SAMPLE_RATE);

    g_spdifIn.addNotifyAudioChange(g_spdifRateObserver);
    auto spdifCfg = g_spdifIn.defaultConfig();
    spdifCfg.input_pin       = PIN_SPDIF_IN;
    spdifCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    spdifCfg.core            = 0;
    const bool spdifHwOk     = g_spdifIn.begin(spdifCfg);
    const bool spdifOk       = spdifAsrcOk && spdifConvOk && spdifHwOk;
    g_spdifReady.store(spdifOk, std::memory_order_release);
    Serial.printf("[SPDIF] SPDIFInputESP32 + AdaptiveResamplingStream init: %s (GPIO %d, ring=%zu B)\n",
                  spdifOk ? "OK" : "FAILED",
                  PIN_SPDIF_IN,
                  kSpdifAsrcRingBytes);

    // 5. Configure audio-tools VolumeMeters, per-input VolumeStreams, InputMixer<int32_t>, and Master VolumeStream
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputMeters[i].begin(kHostAudioInfo);
    }
    g_outMeter.begin(kHostAudioInfo);

    g_inputMixer.setRetryCount(0);
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputVolStreams[i].setStream(g_inputBlockStreams[i]);
        auto vcfg = g_inputVolStreams[i].defaultConfig();
        vcfg.copyFrom(kHostAudioInfo);
        vcfg.volume = 1.0f;
        g_inputVolStreams[i].begin(vcfg);
        g_inputVolStreams[i].setVolumeControl(g_dbVolumeCtrl);
        g_inputVolStreams[i].setVolume(g_targetInVolL[i].load(std::memory_order_relaxed), 0);
        g_inputVolStreams[i].setVolume(g_targetInVolR[i].load(std::memory_order_relaxed), 1);
        g_inputMixer.add(g_inputVolStreams[i], 100);
    }
    g_inputMixer.begin(kHostAudioInfo);

    // Pre-size InputMixer internal vectors once on setup so Core 1 never allocates
    std::memset(g_inputBufs, 0, sizeof(g_inputBufs));
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputBlockStreams[i].setBlock(g_inputBufs[i], kBlockBytes);
    }
    g_inputMixer.readBytes(reinterpret_cast<uint8_t*>(g_mixBuf), kBlockBytes);

    g_masterVolStream.setStream(g_mixBlockStream);
    auto mcfg = g_masterVolStream.defaultConfig();
    mcfg.copyFrom(kHostAudioInfo);
    mcfg.volume = g_targetMasterVolNorm.load(std::memory_order_relaxed);
    g_masterVolStream.begin(mcfg);
    g_masterVolStream.setVolumeControl(g_dbVolumeCtrl);
    g_masterVolStream.setVolume(g_targetMasterVolNorm.load(std::memory_order_relaxed));

    // 6. Initialize Core 0 FFT processor (ChannelFormatConverterStream -> ResampleStream 48k -> AudioRealFFT 2048-pt)
    g_fft.begin();

    Serial.printf("[AUDIO] All inputs ready (BT=OK, ANA=OK, USB=%s, SPDIF=%s; VolumeMeter + InputMixer + VolumeStream + ASRC + FFT)\n",
                  usbOk ? "OK" : "FAILED",
                  spdifOk ? "OK" : "FAILED");
    return true;
}

bool AudioEngine::startTask() {
    xTaskCreatePinnedToCore(meterCore0Task, "meter_core0", 3072, nullptr, 2, &g_meterTaskHandle, 0);
    g_fft.startTask();
    if (g_usbReady.load(std::memory_order_acquire)) {
        xTaskCreatePinnedToCore(usbFeedTask, "usb_feed", 4096, nullptr, 4, nullptr, 0);
    }
    if (g_spdifReady.load(std::memory_order_acquire)) {
        xTaskCreatePinnedToCore(spdifFeedTask, "spdif_feed", 4096, nullptr, 4, nullptr, 0);
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        audioRealtimeTask,
        "audio_rt",
        6144,
        nullptr,
        5,
        nullptr,
        1);
    Serial.printf("[AUDIO] Core 1 audio-tools mixer task (BT+ANA+USB+SPDIF -> InputMixer -> VolumeStream -> DAC): %s\n",
                  ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

void AudioEngine::setAnalogJackConnected(bool connected) {
    g_analogJackConnected.store(connected, std::memory_order_relaxed);
}

void AudioEngine::setInputMuted(uint8_t inputIdx, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    g_shadowInMuted[inputIdx] = muted;
    applyInputMixAtomics(inputIdx);
}

void AudioEngine::setInputMix(uint8_t inputIdx, float volumeDb, int8_t panPct, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    if (volumeDb < VOLUME_MIN_DB) volumeDb = VOLUME_MIN_DB;
    if (volumeDb > VOLUME_MAX_DB) volumeDb = VOLUME_MAX_DB;
    if (panPct < -100) panPct = -100;
    if (panPct > 100)  panPct = 100;

    g_shadowInVolDb[inputIdx] = volumeDb;
    g_shadowInPan[inputIdx]   = panPct;
    g_shadowInMuted[inputIdx] = muted;
    applyInputMixAtomics(inputIdx);
}

void AudioEngine::setMasterVolume(float volumeDb, bool muted) {
    g_targetMasterVolNorm.store(dbToNormVol(volumeDb, muted), std::memory_order_relaxed);
    g_mixParamsDirty.store(true, std::memory_order_release);
}

void AudioEngine::setFftSource(FftSource src) {
    g_fft.setSource(src);
}

void AudioEngine::readFftSnapshot(FftSnapshot& out) const {
    g_fft.readSnapshot(out);
}

FftSource AudioEngine::fftSource() const {
    return g_fft.source();
}

uint32_t AudioEngine::fftFrameCount() const {
    return g_fft.frameCount();
}

uint32_t AudioEngine::fftLastComputeUs() const {
    return g_fft.lastComputeUs();
}

AudioPassthroughStats AudioEngine::readAndResetStats() {
    AudioPassthroughStats stats{};
    stats.blocksTransferred = g_blocksTransferred.load(std::memory_order_relaxed);
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        stats.inputPeakLeftAbs[i]  = g_inputPeakLeftAbs[i].exchange(0u, std::memory_order_relaxed);
        stats.inputPeakRightAbs[i] = g_inputPeakRightAbs[i].exchange(0u, std::memory_order_relaxed);
    }
    stats.outPeakLeftAbs   = g_outPeakLeftAbs.exchange(0u, std::memory_order_relaxed);
    stats.outPeakRightAbs  = g_outPeakRightAbs.exchange(0u, std::memory_order_relaxed);
    stats.sourceSignalMask = g_sourceSignalMask.exchange(0u, std::memory_order_relaxed);
    return stats;
}

uint32_t AudioEngine::blocksTransferred() const {
    return g_blocksTransferred.load(std::memory_order_relaxed);
}

bool AudioEngine::isUsbMounted() const {
    return g_usbReady.load(std::memory_order_relaxed) && g_usbStream.mounted();
}

bool AudioEngine::isUsbStreaming() const {
    return g_usbReady.load(std::memory_order_relaxed) && g_usbStream.isStreamingActiveRx();
}

uint32_t AudioEngine::usbSampleRateHz() const {
    return g_usbReady.load(std::memory_order_relaxed)
               ? g_usbPendingRate.load(std::memory_order_relaxed)
               : 0u;
}

bool AudioEngine::isSpdifLocked() const {
    return g_spdifReady.load(std::memory_order_relaxed) && g_spdifIn.isLocked();
}

uint32_t AudioEngine::spdifSampleRateHz() const {
    return g_spdifReady.load(std::memory_order_relaxed) ? g_spdifIn.detectedSampleRate() : 0u;
}

UsbDiagStats AudioEngine::usbDiagStats() const {
    UsbDiagStats d{};
    d.asrcLevelPct      = g_usbAsrc.levelPercentActual();
    d.asrcWriteDrops    = g_usbAsrcWriteDrops.load(std::memory_order_relaxed);
    d.asrcUnderflows    = g_usbAsrcUnderflows.load(std::memory_order_relaxed);
    d.usbRxDroppedBytes = g_usbReady.load(std::memory_order_relaxed)
                              ? USBAudioDeviceESP32::getActualInstance().getRxDroppedBytes()
                              : 0u;
    d.usbResets         = g_usbResets.load(std::memory_order_relaxed);
    return d;
}
