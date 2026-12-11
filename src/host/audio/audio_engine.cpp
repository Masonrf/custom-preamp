#include "audio_engine.h"

#include <Arduino.h>
#include <esp_idf_version.h>
#include <atomic>
#include <cstring>

// Compatibility shim for arduino-audio-tools SPDIF branch (v1.2.0) on ESP-IDF 6.x
// where i2s_port_t was removed from driver/i2s_types.h.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
using i2s_port_t = int;
#endif

#include "AudioTools.h"

#include "config.h"
#include "pins_host.h"

namespace {

using namespace audio_tools;

constexpr size_t kBlockFrames  = 256;  // 256 stereo 32-bit frames = 2048 B (~2.67 ms at 96 kHz)
constexpr size_t kBlockSamples = kBlockFrames * AUDIO_CHANNELS;

I2SStream g_codecI2s;  // I2S_NUM_0: TI TAC5242 full-duplex (RXTX_MODE) leader
I2SStream g_btI2s;     // I2S_NUM_1: ESP32-BT RX_MODE leader

// Static internal-SRAM audio block buffer for Core 1 (never PSRAM, never heap-allocated)
int32_t g_passthroughBuf[kBlockSamples];

std::atomic<uint32_t> g_blocksTransferred{0};
std::atomic<uint32_t> g_peakLeftAbs{0};
std::atomic<uint32_t> g_peakRightAbs{0};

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

void audioPassthroughTask(void* /*param*/) {
    for (;;) {
        const size_t bytesRead = g_btI2s.readBytes(
            reinterpret_cast<uint8_t*>(g_passthroughBuf),
            sizeof(g_passthroughBuf));

        if (bytesRead == 0) {
            continue;
        }

        // Write straight through to Codec DAC I2S TX
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_passthroughBuf), bytesRead);

        // Lightweight stereo L/R peak tracking for Core 0 UI/telemetry
        const size_t frameCount = bytesRead / (sizeof(int32_t) * AUDIO_CHANNELS);
        uint32_t peakL = 0;
        uint32_t peakR = 0;
        for (size_t i = 0; i < frameCount; ++i) {
            const uint32_t magL = absSample32(g_passthroughBuf[i * 2]);
            const uint32_t magR = absSample32(g_passthroughBuf[i * 2 + 1]);
            if (magL > peakL) peakL = magL;
            if (magR > peakR) peakR = magR;
        }

        updateAtomicMax(g_peakLeftAbs, peakL);
        updateAtomicMax(g_peakRightAbs, peakR);
        g_blocksTransferred.fetch_add(1u, std::memory_order_relaxed);
    }
}

}  // namespace

bool AudioEngine::begin() {
    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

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
    Serial.printf("[AUDIO] Core 1 passthrough task (BT I2S1 -> Codec I2S0): %s\n",
                  ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

AudioPassthroughStats AudioEngine::readAndResetStats() {
    AudioPassthroughStats stats{};
    stats.blocksTransferred = g_blocksTransferred.load(std::memory_order_relaxed);
    stats.peakLeftAbs       = g_peakLeftAbs.exchange(0u, std::memory_order_relaxed);
    stats.peakRightAbs      = g_peakRightAbs.exchange(0u, std::memory_order_relaxed);
    return stats;
}

uint32_t AudioEngine::blocksTransferred() const {
    return g_blocksTransferred.load(std::memory_order_relaxed);
}
