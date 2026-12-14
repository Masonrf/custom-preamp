#include <Arduino.h>
#include <esp_bt.h>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_heap_caps.h>
#if __has_include("esp32-hal-alloc-bt-classic-mem.h")
// Arduino-ESP32 4.x releases Classic BT controller memory during initArduino()
// unless a Classic BT library opts in via this header before app_main().
#include "esp32-hal-alloc-bt-classic-mem.h"
#endif
#include <atomic>
#include <cstring>

// Disable ResampleStream's internal out_buffer so AdaptiveResamplingStream's
// internal ResampleStream never calls p_out->flush() on TransformationReader's
// QueueStream (in audio-tools v1.3.0, QueueStream::flush() calls clear() and
// wipes buffered audio on every 1024-byte flush). FormatConverterStream::begin()
// still explicitly enables buffering on its own sampleRateConverter -> I2SStream.
#define USE_RESAMPLE_BUFFER false

#include "AudioTools.h"
#include "AudioTools/Communication/A2DPStream.h"
#include "AudioTools/Communication/AdaptiveResamplingStream.h"
#include "AudioTools/Concurrency/RTOS/MutexRTOS.h"
#include "AudioTools/Concurrency/SynchronizedBuffer.h"

#include "config.h"
#include "pins_bt.h"

namespace {

constexpr size_t   kA2dpBufferBytes    = 8192;   // ~46 ms at 44.1 kHz / 16-bit stereo
constexpr size_t   kAsrcRingBytes      = 24576;  // ~139 ms at 44.1 kHz / 16-bit stereo (50% target = ~70 ms)
constexpr size_t   kFeedChunkBytes     = 512;    // 128 stereo 16-bit frames
constexpr size_t   kAudioReadBytes     = 512;    // 128 stereo 16-bit frames (~2.9 ms input -> ~2.9 ms output)
constexpr size_t   kSilenceFrames      = 256;    // 256 stereo 32-bit frames (~2.67 ms at 96 kHz)
constexpr uint32_t kDefaultBtRateHz    = 44100;

using namespace audio_tools;

A2DPStream                  g_a2dp;
RingBuffer<uint8_t>         g_asrcRing{kAsrcRingBytes};
MutexRecursiveRTOS          g_asrcMutex;
SynchronizedBuffer<uint8_t> g_asrcSyncBuf{g_asrcRing, g_asrcMutex, true};
AdaptiveResamplingStream    g_adaptive{g_asrcSyncBuf, 0.5f};
I2SStream                   g_i2sOut;
FormatConverterStream       g_converter{g_i2sOut};

// Cross-core coordination (Core 0 A2DP/feed <-> Core 1 ASRC/I2S)
std::atomic<uint32_t> g_pendingSampleRate{kDefaultBtRateHz};
std::atomic<bool>     g_reconfigRequested{false};
std::atomic<bool>     g_resetRequested{false};
std::atomic<bool>     g_feedPaused{false};
std::atomic<bool>     g_audioPlaying{false};
std::atomic<uint32_t> g_i2sBlocksSent{0};
std::atomic<uint32_t> g_asrcBytesOut{0};

class BtRateObserver : public AudioInfoSupport {
public:
    void setAudioInfo(AudioInfo info) override {
        if (info.sample_rate > 0) {
            g_pendingSampleRate.store(static_cast<uint32_t>(info.sample_rate), std::memory_order_release);
            g_reconfigRequested.store(true, std::memory_order_release);
        }
    }
    AudioInfo audioInfo() override {
        return AudioInfo(g_pendingSampleRate.load(std::memory_order_acquire), 2, 16);
    }
};

BtRateObserver g_rateObserver;

void onA2dpAudioStateChanged(esp_a2d_audio_state_t state, void* /*ctx*/) {
    Serial.printf("[BT] Audio state: %s\n", g_a2dp.sink().to_str(state));
    if (state == ESP_A2D_AUDIO_STATE_STARTED) {
        g_audioPlaying.store(true, std::memory_order_release);
    } else {
        g_audioPlaying.store(false, std::memory_order_release);
        g_resetRequested.store(true, std::memory_order_release);
    }
}

// Core 0: Double-pulse heartbeat LED (~1 s cycle)
void btHeartbeatTask(void* /*param*/) {
    for (;;) {
        digitalWrite(PIN_BT_LED, HIGH);
        vTaskDelay(pdMS_TO_TICKS(BT_HEARTBEAT_ON_MS));
        digitalWrite(PIN_BT_LED, LOW);
        vTaskDelay(pdMS_TO_TICKS(BT_HEARTBEAT_GAP_MS));
        digitalWrite(PIN_BT_LED, HIGH);
        vTaskDelay(pdMS_TO_TICKS(BT_HEARTBEAT_ON_MS));
        digitalWrite(PIN_BT_LED, LOW);
        vTaskDelay(pdMS_TO_TICKS(BT_HEARTBEAT_REST_MS));
    }
}

// Core 0: Drains A2DPStream (16-bit stereo) into AdaptiveResamplingStream
void btFeedTask(void* /*param*/) {
    static uint8_t feedBuf[kFeedChunkBytes];
    bool wasConnected = false;

    for (;;) {
        const bool connected = g_a2dp.isConnected();
        if (connected != wasConnected) {
            wasConnected = connected;
            Serial.printf("[BT] Connection state: %s\n", connected ? "CONNECTED" : "DISCONNECTED");
            if (!connected) {
                g_audioPlaying.store(false, std::memory_order_release);
                g_resetRequested.store(true, std::memory_order_release);
            }
        }

        // Quiesce writer while Core 1 resets/reconfigures the ASRC pipeline
        if (g_reconfigRequested.load(std::memory_order_acquire) ||
            g_resetRequested.load(std::memory_order_acquire)) {
            g_feedPaused.store(true, std::memory_order_release);
            // Drain any stale bytes sitting in A2DPStream's internal buffer on reset
            if (!g_audioPlaying.load(std::memory_order_acquire) && g_a2dp.available() > 0) {
                size_t toDrop = static_cast<size_t>(g_a2dp.available());
                if (toDrop > sizeof(feedBuf)) toDrop = sizeof(feedBuf);
                g_a2dp.readBytes(feedBuf, toDrop);
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        g_feedPaused.store(false, std::memory_order_release);

        int avail = g_a2dp.available();
        if (avail <= 0) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        size_t toRead = static_cast<size_t>(avail);
        if (toRead > sizeof(feedBuf)) toRead = sizeof(feedBuf);
        toRead &= ~static_cast<size_t>(3);  // Keep 4-byte stereo int16 frame alignment
        if (toRead == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        size_t got = g_a2dp.readBytes(feedBuf, toRead);
        if (got > 0) {
            // Non-blocking write into ASRC backing buffer; drop excess if Host I2S is paused
            g_adaptive.write(feedBuf, got);
        }
    }
}

// Core 1: Real-time ASRC read -> 96 kHz / 32-bit conversion -> I2S follower TX
void btAudioTask(void* /*param*/) {
    static uint8_t readBuf[kAudioReadBytes];
    static int32_t silenceBuf[kSilenceFrames * AUDIO_CHANNELS];
    std::memset(silenceBuf, 0, sizeof(silenceBuf));

    AudioInfo inInfo(kDefaultBtRateHz, 2, 16);
    const AudioInfo outInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);

    for (;;) {
        // Handle sample rate changes or playback stop resets once Core 0 writer is quiescent
        if ((g_reconfigRequested.load(std::memory_order_acquire) ||
             g_resetRequested.load(std::memory_order_acquire)) &&
            g_feedPaused.load(std::memory_order_acquire)) {
            const bool isReconfig = g_reconfigRequested.exchange(false, std::memory_order_acq_rel);
            g_resetRequested.store(false, std::memory_order_release);

            const uint32_t newRate = g_pendingSampleRate.load(std::memory_order_acquire);
            g_adaptive.end();
            if (isReconfig && newRate != static_cast<uint32_t>(inInfo.sample_rate)) {
                inInfo.sample_rate = newRate;
                g_converter.end();
                g_converter.begin(inInfo, outInfo);
                Serial.printf("[BT] Pipeline reconfigured: %lu Hz/16-bit -> %lu Hz/%u-bit\n",
                              static_cast<unsigned long>(inInfo.sample_rate),
                              static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                              AUDIO_BITS_PER_SAMPLE);
            }
            g_asrcSyncBuf.reset();
            g_adaptive.begin(inInfo);
        }

        size_t readLen = 0;
        if (g_adaptive.isPrimed()) {
            readLen = g_adaptive.readBytes(readBuf, sizeof(readBuf));
            readLen &= ~static_cast<size_t>(3);  // Whole 16-bit stereo frames
        }

        if (readLen > 0) {
            g_converter.write(readBuf, readLen);
            g_asrcBytesOut.fetch_add(static_cast<uint32_t>(readLen), std::memory_order_relaxed);
            g_i2sBlocksSent.fetch_add(1u, std::memory_order_relaxed);
        } else {
            // Keep follower I2S DMA fed with silence (paced by Host BCLK/WCLK; 50 ms timeout)
            size_t written = g_i2sOut.write(reinterpret_cast<const uint8_t*>(silenceBuf), sizeof(silenceBuf));
            if (written > 0) {
                g_i2sBlocksSent.fetch_add(1u, std::memory_order_relaxed);
            } else {
                vTaskDelay(pdMS_TO_TICKS(5));
            }
        }
    }
}

}  // namespace

void setup() {
    pinMode(PIN_BT_LED, OUTPUT);
    digitalWrite(PIN_BT_LED, LOW);

    // Host GPIO 8 is unused and driven LOW; keep internal pull-down on DIN
    pinMode(PIN_BT_I2S_DIN, INPUT_PULLDOWN);

    Serial.begin(115200);
    delay(100);

    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

    Serial.printf("[BOOT] %s ESP32-BT (%s, %lu MHz)\n",
                  DEFAULT_DEVICE_NAME,
                  ESP.getChipModel(),
                  static_cast<unsigned long>(ESP.getCpuFreqMHz()));
    Serial.printf("[BOOT] Flash: %lu bytes, Internal SRAM: %zu bytes free\n",
                  static_cast<unsigned long>(ESP.getFlashChipSize()),
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // Start Core 0 heartbeat LED immediately
    xTaskCreatePinnedToCore(btHeartbeatTask, "bt_hb", 2048, nullptr, 1, nullptr, 0);

    // 1. Initialize I2S follower TX to ESP32-Host (96 kHz / 32-bit stereo)
    auto i2sCfg = g_i2sOut.defaultConfig(TX_MODE);
    i2sCfg.port_no         = 0;
    i2sCfg.is_master       = false;
    i2sCfg.i2s_format      = I2S_STD_FORMAT;
    i2sCfg.sample_rate     = AUDIO_SAMPLE_RATE;
    i2sCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    i2sCfg.channels        = AUDIO_CHANNELS;
    i2sCfg.pin_bck         = PIN_BT_I2S_BCLK;
    i2sCfg.pin_ws          = PIN_BT_I2S_WCLK;
    i2sCfg.pin_data        = PIN_BT_I2S_DOUT;
    i2sCfg.pin_mck         = -1;
    i2sCfg.buffer_count    = 6;
    i2sCfg.buffer_size     = 256;
    i2sCfg.auto_clear      = true;
    i2sCfg.use_apll        = false;

    const bool i2sOk = g_i2sOut.begin(i2sCfg);
    static_cast<I2SDriverESP32V1*>(g_i2sOut.driver())->setWaitTimeWriteMs(50);
    Serial.printf("[BT] I2S follower TX init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DOUT=%d)\n",
                  i2sOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_BT_I2S_BCLK,
                  PIN_BT_I2S_WCLK,
                  PIN_BT_I2S_DOUT);

    // 2. Initialize ASRC jitter buffer and 16-bit -> 96 kHz / 32-bit format converter
    const AudioInfo inInfo(kDefaultBtRateHz, 2, 16);
    const AudioInfo outInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);

    // Critically-damped PID & ±0.5% range prevent bang-bang limit cycling (default p=0.005
    // slams step_size rail-to-rail on small fill errors) and keep TransformationReader
    // inside its 1% byte_factor_changed deadband (no dynamic read-buffer resizes).
    g_adaptive.setStepRangePercent(0.5f);
    g_adaptive.setStartFillPercent(50.0f);
    g_adaptive.setPIDParameters(0.00015f, 0.00001f, 0.00005f);
    g_adaptive.setMinRecalculateInterval(20);
    g_adaptive.setMaxStepChangeRate(0.01f);
    const bool asrcOk = g_adaptive.begin(inInfo);

    const bool convOk = g_converter.begin(inInfo, outInfo);
    Serial.printf("[BT] ASRC + FormatConverter init: ASRC=%s Conv=%s (ring=%zu B)\n",
                  asrcOk ? "OK" : "FAILED",
                  convOk ? "OK" : "FAILED",
                  kAsrcRingBytes);

    // 3. Initialize Bluetooth Classic A2DP sink ("mason-preamp") on Core 0
    g_a2dp.addNotifyAudioChange(g_rateObserver);
    g_a2dp.setVolume(1.0f);
    g_a2dp.sink().set_task_core(0);
    g_a2dp.sink().set_on_audio_state_changed(onA2dpAudioStateChanged, nullptr);

    auto a2dpCfg = g_a2dp.defaultConfig(RX_MODE);
    a2dpCfg.name                = DEFAULT_DEVICE_NAME;
    a2dpCfg.auto_reconnect      = false;
    a2dpCfg.wait_for_connection = false;
    a2dpCfg.buffer_size         = static_cast<int>(kA2dpBufferBytes);

    const bool a2dpBeginOk = g_a2dp.begin(a2dpCfg);
    const esp_bt_controller_status_t ctrlStatus = esp_bt_controller_get_status();
    const esp_bluedroid_status_t bdStatus       = esp_bluedroid_get_status();
    const bool a2dpOk = a2dpBeginOk &&
                        (ctrlStatus == ESP_BT_CONTROLLER_STATUS_ENABLED) &&
                        (bdStatus == ESP_BLUEDROID_STATUS_ENABLED);

    const uint8_t* bda = esp_bt_dev_get_address();
    char bdaStr[18] = "00:00:00:00:00:00";
    if (bda != nullptr) {
        snprintf(bdaStr, sizeof(bdaStr), "%02X:%02X:%02X:%02X:%02X:%02X",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    }
    Serial.printf("[BT] A2DP sink '%s' init: %s (ctrl=%d, bluedroid=%d, addr=%s, Free SRAM: %zu bytes)\n",
                  DEFAULT_DEVICE_NAME,
                  a2dpOk ? "OK" : "FAILED",
                  static_cast<int>(ctrlStatus),
                  static_cast<int>(bdStatus),
                  bdaStr,
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // 4. Launch Core 0 A2DP feed task and Core 1 real-time ASRC/I2S TX task
    xTaskCreatePinnedToCore(btFeedTask,  "bt_feed",  4096, nullptr, 4, nullptr, 0);
    xTaskCreatePinnedToCore(btAudioTask, "bt_audio", 6144, nullptr, 5, nullptr, 1);

    Serial.println("[BT] Tasks started (Core 0: A2DP+feed+heartbeat, Core 1: ASRC+conv+I2S TX)");
}

void loop() {
    static bool reportedClockLock = false;
    vTaskDelay(pdMS_TO_TICKS(2000));

    if (!reportedClockLock && g_i2sBlocksSent.load(std::memory_order_relaxed) > 20) {
        reportedClockLock = true;
        Serial.printf("[BT] Host I2S follower clock locked (%lu TX blocks sent, Free SRAM: %zu bytes)\n",
                      static_cast<unsigned long>(g_i2sBlocksSent.load(std::memory_order_relaxed)),
                      heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
}
