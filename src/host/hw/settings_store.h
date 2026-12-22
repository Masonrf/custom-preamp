#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "../audio/eq_types.h"
#include "config.h"
#include "telemetry.h"

struct UserSettings {
    static constexpr size_t kDeviceNameMaxLen = 32;
    static constexpr size_t kWifiSsidMaxLen   = 32;
    static constexpr size_t kWifiPassMaxLen   = 64;

    char      deviceName[kDeviceNameMaxLen + 1] = "mason-preamp";
    char      wifiSsid[kWifiSsidMaxLen + 1]     = "";
    char      wifiPass[kWifiPassMaxLen + 1]     = "";
    uint8_t   backlightPct                      = LCD_BL_DEFAULT_PCT;
    uint16_t  ampOnDelayMs                      = AMP_ON_DELAY_DEFAULT_MS;
    uint16_t  ampOffDelaySec                    = AMP_OFF_DELAY_DEFAULT_SEC;
    float     masterVolDb                       = -20.0f;
    int8_t    masterPan                         = 0;
    bool      masterMuted                       = false;
    float     inputVolDb[AUDIO_INPUT_COUNT]     = {0.0f, 0.0f, 0.0f, 0.0f};
    int8_t    inputPan[AUDIO_INPUT_COUNT]       = {0, 0, 0, 0};
    bool      inputMuted[AUDIO_INPUT_COUNT]     = {false, false, false, false};
    EqConfig  eq                                = EqConfig::defaultFlat();
    FftSource fftSource                         = FftSource::Output;
    bool      eqFftOverlay                      = true;
};

// Thread-safe Core 0 NVS settings store (Preferences) with write debouncing to limit flash wear
// and a monotonic stateRev() counter for LCD <-> WebSocket bidirectional state synchronization.
class SettingsStore {
public:
    SettingsStore();

    bool begin();

    // Returns a thread-safe value copy of current settings.
    UserSettings get() const;

    // Monotonic revision incremented on every setting change (used in TelemetryPacket::state_rev).
    uint16_t stateRev() const { return stateRev_.load(std::memory_order_acquire); }

    // Clamps and stages updated settings; commits to NVS after NVS_SAVE_DEBOUNCE_MS.
    void setBacklightPct(uint8_t pct);
    void setAmpOnDelayMs(uint16_t ms);
    void setAmpOffDelaySec(uint16_t sec);
    void setMasterVolume(float db, bool muted);
    void setMasterVolume(float db, int8_t panPct, bool muted);
    void setMasterPan(int8_t panPct);
    void setInputMix(uint8_t inputIdx, float db, int8_t panPct, bool muted);
    void setEqConfig(const EqConfig& eq);
    void setEqBypassed(bool bypassed);
    void setEqBand(uint8_t bandIdx, const EqBandConfig& band);
    void setFftSource(FftSource src);
    void setEqFftOverlay(bool enabled);

    // Saves Wi-Fi credentials (and optional device name) immediately to NVS (no debounce).
    bool setWifiCredentials(const char* ssid, const char* password, const char* deviceName = nullptr);

    // Sanitizes and saves device/amplifier name immediately to NVS (no debounce).
    bool setDeviceName(const char* deviceName);

    // Resets all user audio/EQ/display/standby settings to factory defaults (preserving Wi-Fi & device name)
    // and commits immediately to NVS.
    void resetUserSettingsToDefaults();

    // Call regularly from Core 0 to flush debounced writes to NVS.
    void update(uint32_t nowMs);

    static uint8_t   clampBacklightPct(uint8_t pct);
    static uint16_t  clampAmpOnDelayMs(uint16_t ms);
    static uint16_t  clampAmpOffDelaySec(uint16_t sec);
    static float     clampVolumeDb(float db);
    static int8_t    clampPanPct(int8_t panPct);
    static FftSource clampFftSource(uint8_t raw);
    static void      sanitizeDeviceName(const char* raw, char* out, size_t outSize);

private:
    void lock() const;
    void unlock() const;
    void markDirtyLocked();

    mutable StaticSemaphore_t mutexBuf_{};
    mutable SemaphoreHandle_t mutex_        = nullptr;
    UserSettings              current_{};
    UserSettings              saved_{};
    std::atomic<uint16_t>     stateRev_{1};
    bool                      ready_        = false;
    bool                      dirty_        = false;
    uint32_t                  lastChangeMs_ = 0;
};
