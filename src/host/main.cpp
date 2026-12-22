#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>

#include "audio/audio_debug.h"
#include "audio/audio_engine.h"
#include "bt_ota_protocol.h"
#include "config.h"
#include "hw/board_hw.h"
#include "hw/ota_manager.h"
#include "hw/settings_store.h"
#include "pins_host.h"
#include "telemetry.h"
#include "ui/ui_manager.h"
#include "web/web_manager.h"

namespace {

// Retain exact hardware-variant target tag and version marker in .rodata so OTA verifies target & version.
__attribute__((used)) const char kEmbeddedHostFwTag[] =
#if defined(PREAMP_HOST_N8R2)
    "PREAMP_FW_TAG:HOST_N8R2";
#else
    "PREAMP_FW_TAG:HOST_N16R8";
#endif
__attribute__((used)) const char kEmbeddedHostFwVer[] = "PREAMP_FW_VER:" PREAMP_FW_VERSION_STR;

SettingsStore g_settings;
BoardHw       g_hw;
AudioEngine   g_audio;
OtaManager    g_ota;
AudioDebug    g_debug;
UiManager     g_ui;
WebManager    g_web;

}  // namespace

void setup() {
    g_hw.initSafeBootGpios();

    Serial.begin(115200);
    delay(100);

    Serial.printf("[BOOT] %s ESP32-Host (%s, %lu MHz, %s, tag=%s, marker=%s)\n",
                  DEFAULT_DEVICE_NAME,
                  ESP.getChipModel(),
                  static_cast<unsigned long>(ESP.getCpuFreqMHz()),
                  bt_ota::kFwVersionStr,
                  kEmbeddedHostFwTag,
                  kEmbeddedHostFwVer);
    Serial.printf("[BOOT] Flash: %lu bytes, PSRAM: %lu/%lu bytes free, Internal SRAM: %zu bytes free\n",
                  static_cast<unsigned long>(ESP.getFlashChipSize()),
                  static_cast<unsigned long>(ESP.getFreePsram()),
                  static_cast<unsigned long>(ESP.getPsramSize()),
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // 1. Load persisted user settings (backlight, amp on/off delays, master & input mix, EQ, Wi-Fi) on Core 0
    g_settings.begin();
    const UserSettings cfg = g_settings.get();
    g_hw.setAmpOnDelayMs(cfg.ampOnDelayMs);
    g_hw.setAmpOffDelaySec(cfg.ampOffDelaySec);
    g_audio.setMasterVolume(cfg.masterVolDb, cfg.masterPan, cfg.masterMuted);
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_audio.setInputMix(i, cfg.inputVolDb[i], cfg.inputPan[i], cfg.inputMuted[i]);
    }
    g_audio.setEqConfig(cfg.eq);
    g_audio.setFftSource(cfg.fftSource);

    // 2. Initialize UART debug generators & QualityAnalysisStream before starting Core 1 audio task
    g_debug.begin();
    g_audio.setDebug(&g_debug);

    // 3. Initialize all 4 audio inputs + full-duplex USB audio (Codec I2S0, BT I2S1, USB UAC2 RXTX, S/PDIF RMT)
    if (g_audio.begin(cfg.deviceName)) {
        // 4. Start Core 1 real-time audio mixer, 10-band EQ & per-source detection task
        g_audio.startTask();

        // 5. Amplifier startup sequence: settle codec/rails, then hold AMP OFF (standby)
        //    until audio is detected (or release ON immediately if ampOffDelaySec == 0).
        g_hw.completeStartupSequence();
    } else {
        Serial.println("[AUDIO] Init failed; keeping amplifier in reset!");
    }

    // 6. Initialize dual-chip OTA manager (Host self-OTA + BT UART OTA / name sync)
    g_ota.begin(g_hw, g_audio);

    // 7. Initialize Core 0 user inputs (rotary encoder + switch), LCD/Touch UI, Wi-Fi/HTTP/WS, and UART debug CLI
    g_hw.beginEncoder();
    g_ui.setWebManager(&g_web);
    if (g_ui.begin(g_hw, g_audio, g_settings)) {
        g_ui.startTask();
    }
    if (g_web.begin(g_hw, g_audio, g_settings, g_ui, g_ota)) {
        g_web.startTask();
    }
    g_debug.startTasks(g_audio, g_hw, g_settings, g_ui, g_web);

    esp_ota_mark_app_valid_cancel_rollback();
}

void loop() {
    static bool reportedStreaming = false;
    vTaskDelay(pdMS_TO_TICKS(3000));

    if (!reportedStreaming) {
        const uint32_t blocks = g_audio.blocksTransferred();
        if (blocks > 50) {
            reportedStreaming = true;
            const BoardStatus st = g_hw.status();
            const UsbDiagStats ud = g_audio.usbDiagStats();
            char netStr[32]{};
            g_web.copyStatusLine(netStr, sizeof(netStr));
            Serial.printf("[AUDIO] Pipeline active (%lu blocks, cpu0=%u%% cpu1=%u%%, amp=%s, srcMask=0x%02X, eqPre=-%.1fdB, usb=%s/%luHz rxFill=%.1f%% uflow=%lu tx=%s, spdif=%s/%luHz, fft=%lu frm/%lu us, %s, Free SRAM=%zu B, Free PSRAM=%lu B)\n",
                          static_cast<unsigned long>(blocks),
                          static_cast<unsigned>(g_ui.cpu0Percent()),
                          static_cast<unsigned>(g_ui.cpu1Percent()),
                          st.ampFault ? "FAULT" : (st.ampInReset ? "OFF" : "ON"),
                          static_cast<unsigned>(st.audioSourceMask),
                          g_audio.eqPeakBoostDb(),
                          g_audio.isUsbStreaming() ? "STREAM" : (g_audio.isUsbMounted() ? "MOUNT" : "IDLE"),
                          static_cast<unsigned long>(g_audio.usbSampleRateHz()),
                          ud.asrcLevelPct,
                          static_cast<unsigned long>(ud.asrcUnderflows),
                          g_audio.isUsbTxStreaming() ? "STREAM" : "IDLE",
                          g_audio.isSpdifLocked() ? "LOCK" : "UNLOCK",
                          static_cast<unsigned long>(g_audio.spdifSampleRateHz()),
                          static_cast<unsigned long>(g_audio.fftFrameCount()),
                          static_cast<unsigned long>(g_audio.fftLastComputeUs()),
                          netStr,
                          heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                          static_cast<unsigned long>(ESP.getFreePsram()));
        }
    }
}
