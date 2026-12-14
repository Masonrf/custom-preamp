#pragma once

#include <stdint.h>

#include "config.h"
#include "telemetry.h"

struct UserSettings {
    uint8_t   backlightPct                  = LCD_BL_DEFAULT_PCT;
    uint16_t  ampOnDelayMs                  = AMP_ON_DELAY_DEFAULT_MS;
    uint16_t  ampOffDelaySec                = AMP_OFF_DELAY_DEFAULT_SEC;
    float     masterVolDb                   = -20.0f;
    bool      masterMuted                   = false;
    float     inputVolDb[AUDIO_INPUT_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
    int8_t    inputPan[AUDIO_INPUT_COUNT]   = {0, 0, 0, 0};
    bool      inputMuted[AUDIO_INPUT_COUNT] = {false, false, false, false};
    FftSource fftSource                     = FftSource::Output;
    bool      eqFftOverlay                  = true;
};

// Core 0 NVS settings store (Preferences) with write debouncing to limit flash wear.
class SettingsStore {
public:
    bool begin();

    const UserSettings& get() const { return current_; }

    // Clamps and stages updated settings; commits to NVS after NVS_SAVE_DEBOUNCE_MS.
    void setBacklightPct(uint8_t pct);
    void setAmpOnDelayMs(uint16_t ms);
    void setAmpOffDelaySec(uint16_t sec);
    void setMasterVolume(float db, bool muted);
    void setInputMix(uint8_t inputIdx, float db, int8_t panPct, bool muted);
    void setFftSource(FftSource src);
    void setEqFftOverlay(bool enabled);

    // Call regularly from Core 0 to flush debounced writes to NVS.
    void update(uint32_t nowMs);

    static uint8_t  clampBacklightPct(uint8_t pct);
    static uint16_t clampAmpOnDelayMs(uint16_t ms);
    static uint16_t clampAmpOffDelaySec(uint16_t sec);
    static float     clampVolumeDb(float db);
    static int8_t    clampPanPct(int8_t panPct);
    static FftSource clampFftSource(uint8_t raw);

private:
    void markDirty();

    UserSettings current_{};
    UserSettings saved_{};
    bool         ready_         = false;
    bool         dirty_         = false;
    uint32_t     lastChangeMs_  = 0;
};
