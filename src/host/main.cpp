#include <Arduino.h>
#include <esp_heap_caps.h>

#include "audio/audio_engine.h"
#include "config.h"
#include "hw/board_hw.h"
#include "pins_host.h"
#include "telemetry.h"
#include "ui/ui_manager.h"

namespace {

BoardHw     g_hw;
AudioEngine g_audio;
UiManager   g_ui;

}  // namespace

void setup() {
    g_hw.initSafeBootGpios();

    Serial.begin(115200);
    delay(100);

    Serial.printf("[BOOT] %s ESP32-Host (%s, %lu MHz)\n",
                  DEFAULT_DEVICE_NAME,
                  ESP.getChipModel(),
                  static_cast<unsigned long>(ESP.getCpuFreqMHz()));
    Serial.printf("[BOOT] Flash: %lu bytes, PSRAM: %lu/%lu bytes free, Internal SRAM: %zu bytes free\n",
                  static_cast<unsigned long>(ESP.getFlashChipSize()),
                  static_cast<unsigned long>(ESP.getFreePsram()),
                  static_cast<unsigned long>(ESP.getPsramSize()),
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // 1. Initialize Codec (I2S_NUM_0) and Bluetooth (I2S_NUM_1) leaders and prime DAC silence
    if (g_audio.begin()) {
        // 2. Start Core 1 real-time BT -> Codec passthrough before releasing amp
        g_audio.startTask();

        // 3. Amplifier power-up sequence: wait for codec/rail settling, then release RESETn
        g_hw.releaseAmplifierAfterStartup();
    } else {
        Serial.println("[AUDIO] Init failed; keeping amplifier in reset!");
    }

    // 4. Initialize Core 0 user inputs (rotary encoder + switch) and LCD/Touch UI
    g_hw.beginEncoder();
    if (g_ui.begin(g_hw, g_audio)) {
        g_ui.startTask();
    }
}

void loop() {
    static bool reportedStreaming = false;
    vTaskDelay(pdMS_TO_TICKS(2000));

    if (!reportedStreaming) {
        const uint32_t blocks = g_audio.blocksTransferred();
        if (blocks > 50) {
            reportedStreaming = true;
            Serial.printf("[AUDIO] Passthrough active (%lu blocks, Free SRAM=%zu B, Free PSRAM=%lu B)\n",
                          static_cast<unsigned long>(blocks),
                          heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                          static_cast<unsigned long>(ESP.getFreePsram()));
        }
    }
}
