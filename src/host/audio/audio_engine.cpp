#include "audio_engine.h"

#include <Arduino.h>
#include <esp_idf_version.h>
#include <atomic>
#include <cmath>
#include <cstring>

// Compatibility shim for arduino-audio-tools SPDIF branch (v1.2.0) on ESP-IDF 6.x
// where i2s_port_t was removed from driver/i2s_types.h.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
using i2s_port_t = int;
#endif

#include "AudioTools.h"

#include "config.h"
#include "pins_host.h"
#include "telemetry.h"

namespace {

using namespace audio_tools;

constexpr size_t kBlockFrames  = 256;  // 256 stereo 32-bit frames = 2048 B (~2.67 ms at 96 kHz)
constexpr size_t kBlockSamples = kBlockFrames * AUDIO_CHANNELS;

// Digital sources (BT, USB, SPDIF): any non-zero sample triggers detection.
// Analog ADC (Source 1): -80 dBFS in signed 32-bit magnitude: 10^(-80/20) * 2^31 = 214,748.
constexpr uint32_t kDigitalDetectThresholdAbs = AUDIO_DETECT_DIGITAL_MIN_ABS;
constexpr uint32_t kAnalogDetectThresholdAbs  = 214748u;

I2SStream g_codecI2s;  // I2S_NUM_0: TI TAC5242 full-duplex (RXTX_MODE) leader
I2SStream g_btI2s;     // I2S_NUM_1: ESP32-BT RX_MODE leader

// Static internal-SRAM audio block buffers for Core 1 (never PSRAM, never heap-allocated)
int32_t g_passthroughBuf[kBlockSamples];
int32_t g_analogRxBuf[kBlockSamples];

std::atomic<uint32_t> g_blocksTransferred{0};
std::atomic<uint32_t> g_inputPeakLeftAbs[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_inputPeakRightAbs[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_outPeakLeftAbs{0};
std::atomic<uint32_t> g_outPeakRightAbs{0};
std::atomic<uint8_t>  g_sourceSignalMask{0};
std::atomic<uint8_t>  g_inputMuteMask{0};
std::atomic<bool>     g_analogJackConnected{false};
std::atomic<float>    g_targetMasterGain{0.1f};  // Linear gain (0.0..1.0); default -20 dB

// Smooth master gain ramp (~5 ms at 96 kHz -> 1 / 480 per sample) to avoid zipper noise
constexpr float kGainRampStepPerFrame = 1.0f / 480.0f;

inline uint32_t absSample32(int32_t s) {
    return (s < 0) ? static_cast<uint32_t>(-(static_cast<int64_t>(s)))
                   : static_cast<uint32_t>(s);
}

inline void updateAtomicMax(std::atomic<uint32_t>& target, uint32_t value) {
    uint32_t prev = target.load(std::memory_order_relaxed);
    while (value > prev &&
           !target.compare_exchange_weak(prev, value, std::memory_order_relaxed)) {
    }
}

inline void analyzeSourceBlock(AudioInputSource src,
                               const int32_t* samples,
                               size_t frameCount,
                               bool enabled,
                               uint32_t* outPeakL = nullptr,
                               uint32_t* outPeakR = nullptr) {
    const uint8_t idx = static_cast<uint8_t>(src);
    const uint8_t bit = static_cast<uint8_t>(1u << idx);
    const bool muted  = (g_inputMuteMask.load(std::memory_order_relaxed) & bit) != 0u;

    uint32_t peakL = 0;
    uint32_t peakR = 0;
    if (enabled && !muted && samples != nullptr && frameCount > 0u) {
        for (size_t i = 0; i < frameCount; ++i) {
            const uint32_t magL = absSample32(samples[i * 2]);
            const uint32_t magR = absSample32(samples[i * 2 + 1]);
            if (magL > peakL) peakL = magL;
            if (magR > peakR) peakR = magR;
        }
        updateAtomicMax(g_inputPeakLeftAbs[idx], peakL);
        updateAtomicMax(g_inputPeakRightAbs[idx], peakR);

        const uint32_t thresholdAbs = (src == AudioInputSource::Analog)
                                          ? kAnalogDetectThresholdAbs
                                          : kDigitalDetectThresholdAbs;
        if (peakL >= thresholdAbs || peakR >= thresholdAbs) {
            g_sourceSignalMask.fetch_or(bit, std::memory_order_relaxed);
        }
    }

    if (outPeakL != nullptr) *outPeakL = peakL;
    if (outPeakR != nullptr) *outPeakR = peakR;
}

void audioPassthroughTask(void* /*param*/) {
    float currentGain = g_targetMasterGain.load(std::memory_order_relaxed);

    for (;;) {
        // 1. Read Bluetooth I2S (I2S_NUM_1) block — paces the 96 kHz synchronous loop
        const size_t bytesRead = g_btI2s.readBytes(
            reinterpret_cast<uint8_t*>(g_passthroughBuf),
            sizeof(g_passthroughBuf));

        if (bytesRead == 0) {
            continue;
        }

        const size_t frameCount = bytesRead / (sizeof(int32_t) * AUDIO_CHANNELS);

        // 2. Analyze Bluetooth input (Source 0, pre-volume)
        analyzeSourceBlock(AudioInputSource::Bluetooth, g_passthroughBuf, frameCount, true);

        // 3. Apply Master Volume / Mute with smooth per-frame ramping, and measure
        //    output L/R peaks strictly post-volume before writing to Codec DAC TX.
        const float targetGain = g_targetMasterGain.load(std::memory_order_relaxed);
        uint32_t outPeakL = 0;
        uint32_t outPeakR = 0;

        if (currentGain == 0.0f && targetGain == 0.0f) {
            std::memset(g_passthroughBuf, 0, bytesRead);
        } else if (currentGain == 1.0f && targetGain == 1.0f) {
            for (size_t i = 0; i < frameCount; ++i) {
                const uint32_t magL = absSample32(g_passthroughBuf[i * 2]);
                const uint32_t magR = absSample32(g_passthroughBuf[i * 2 + 1]);
                if (magL > outPeakL) outPeakL = magL;
                if (magR > outPeakR) outPeakR = magR;
            }
        } else {
            for (size_t i = 0; i < frameCount; ++i) {
                if (currentGain < targetGain) {
                    currentGain += kGainRampStepPerFrame;
                    if (currentGain > targetGain) currentGain = targetGain;
                } else if (currentGain > targetGain) {
                    currentGain -= kGainRampStepPerFrame;
                    if (currentGain < targetGain) currentGain = targetGain;
                }

                const int32_t sL = static_cast<int32_t>(static_cast<float>(g_passthroughBuf[i * 2]) * currentGain);
                const int32_t sR = static_cast<int32_t>(static_cast<float>(g_passthroughBuf[i * 2 + 1]) * currentGain);
                g_passthroughBuf[i * 2]     = sL;
                g_passthroughBuf[i * 2 + 1] = sR;

                const uint32_t magL = absSample32(sL);
                const uint32_t magR = absSample32(sR);
                if (magL > outPeakL) outPeakL = magL;
                if (magR > outPeakR) outPeakR = magR;
            }
        }

        // 4. Write post-volume audio to Codec DAC TX (I2S_NUM_0) and publish post-volume output peaks
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_passthroughBuf), bytesRead);
        updateAtomicMax(g_outPeakLeftAbs, outPeakL);
        updateAtomicMax(g_outPeakRightAbs, outPeakR);

        // 5. Read Codec ADC RX (I2S_NUM_0, full-duplex leader) for Analog input (Source 1)
        //    Gated by hardware analog jack detect (muted when jack is open/unplugged).
        const size_t anaBytes = g_codecI2s.readBytes(
            reinterpret_cast<uint8_t*>(g_analogRxBuf),
            sizeof(g_analogRxBuf));
        const size_t anaFrames = anaBytes / (sizeof(int32_t) * AUDIO_CHANNELS);
        const bool jackIn = g_analogJackConnected.load(std::memory_order_relaxed);
        analyzeSourceBlock(AudioInputSource::Analog, g_analogRxBuf, anaFrames, jackIn);

        // Sources 2 (USB) and 3 (SPDIF) use the same analyzeSourceBlock() hook once enabled.

        g_blocksTransferred.fetch_add(1u, std::memory_order_relaxed);
    }
}

}  // namespace

bool AudioEngine::begin() {
    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputPeakLeftAbs[i].store(0u, std::memory_order_relaxed);
        g_inputPeakRightAbs[i].store(0u, std::memory_order_relaxed);
    }
    g_outPeakLeftAbs.store(0u, std::memory_order_relaxed);
    g_outPeakRightAbs.store(0u, std::memory_order_relaxed);
    g_sourceSignalMask.store(0u, std::memory_order_relaxed);

    // 1. I2S_NUM_0: TI TAC5242 Codec in full-duplex (RXTX_MODE) leader configuration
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
    codecCfg.buffer_size     = 512;  // 4*512 / 8 = 256 frames per DMA descriptor
    codecCfg.auto_clear      = true;
    codecCfg.use_apll        = false;

    const bool codecOk = g_codecI2s.begin(codecCfg);
    if (codecOk) {
        // Bound Codec RX wait so ADC monitoring never stalls the BT -> DAC loop
        static_cast<I2SDriverESP32V1*>(g_codecI2s.driver())->setWaitTimeReadMs(5);
    }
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
    std::memset(g_passthroughBuf, 0, sizeof(g_passthroughBuf));
    for (int i = 0; i < 4; ++i) {
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_passthroughBuf), sizeof(g_passthroughBuf));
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
    btCfg.buffer_size     = 512;  // 256 frames per DMA descriptor
    btCfg.auto_clear      = true;
    btCfg.use_apll        = false;

    const bool btOk = g_btI2s.begin(btCfg);
    Serial.printf("[AUDIO] BT I2S1 (RX leader) init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DIN=%d)\n",
                  btOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_BT_I2S_BCLK,
                  PIN_BT_I2S_WCLK,
                  PIN_BT_I2S_DIN);
    Serial.printf("[AUDIO] Per-source audio detection active (digital=non-zero, analog=%.0f dBFS, hold=%lu ms, sources=%u)\n",
                  AUDIO_DETECT_ANALOG_THRESHOLD_DB,
                  static_cast<unsigned long>(AUDIO_DETECT_HOLD_MS),
                  AUDIO_INPUT_COUNT);
    return btOk;
}

bool AudioEngine::startTask() {
    BaseType_t ok = xTaskCreatePinnedToCore(
        audioPassthroughTask,
        "audio_rt",
        4096,
        nullptr,
        5,
        nullptr,
        1);
    Serial.printf("[AUDIO] Core 1 passthrough + detect task (BT I2S1 + Codec ADC -> Codec DAC): %s\n",
                  ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

void AudioEngine::setAnalogJackConnected(bool connected) {
    g_analogJackConnected.store(connected, std::memory_order_relaxed);
}

void AudioEngine::setInputMuted(uint8_t inputIdx, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    const uint8_t bit = static_cast<uint8_t>(1u << inputIdx);
    if (muted) {
        g_inputMuteMask.fetch_or(bit, std::memory_order_relaxed);
    } else {
        g_inputMuteMask.fetch_and(static_cast<uint8_t>(~bit), std::memory_order_relaxed);
    }
}

void AudioEngine::setMasterVolume(float volumeDb, bool muted) {
    float linear = 0.0f;
    if (!muted && volumeDb > VOLUME_MIN_DB) {
        if (volumeDb >= VOLUME_MAX_DB) {
            linear = 1.0f;
        } else {
            linear = powf(10.0f, volumeDb / 20.0f);
        }
    }
    g_targetMasterGain.store(linear, std::memory_order_relaxed);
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
