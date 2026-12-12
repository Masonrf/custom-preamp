#include "settings_store.h"

#include <Arduino.h>
#include <Preferences.h>

namespace {

Preferences g_prefs;

constexpr const char* kKeyBacklight = "bl_pct";
constexpr const char* kKeyAmpOnMs   = "amp_on_ms";
constexpr const char* kKeyAmpOffSec = "amp_off_s";
constexpr const char* kKeyMasterVol = "mst_vol";
constexpr const char* kKeyMasterMut = "mst_mut";

}  // namespace

uint8_t SettingsStore::clampBacklightPct(uint8_t pct) {
    if (pct < 5u) return 5u;
    if (pct > 100u) return 100u;
    return pct;
}

uint16_t SettingsStore::clampAmpOnDelayMs(uint16_t ms) {
    if (ms < AMP_ON_DELAY_MIN_MS) return AMP_ON_DELAY_MIN_MS;
    if (ms > AMP_ON_DELAY_MAX_MS) return AMP_ON_DELAY_MAX_MS;
    return ms;
}

uint16_t SettingsStore::clampAmpOffDelaySec(uint16_t sec) {
    if (sec == 0u) return 0u;  // 0 = Never (always on)
    if (sec < AMP_OFF_DELAY_MIN_SEC) return AMP_OFF_DELAY_MIN_SEC;
    if (sec > AMP_OFF_DELAY_MAX_SEC) return AMP_OFF_DELAY_MAX_SEC;
    return sec;
}

float SettingsStore::clampVolumeDb(float db) {
    if (db < VOLUME_MIN_DB) return VOLUME_MIN_DB;
    if (db > VOLUME_MAX_DB) return VOLUME_MAX_DB;
    return db;
}

bool SettingsStore::begin() {
    ready_ = g_prefs.begin(NVS_NAMESPACE, false);
    if (!ready_) {
        Serial.printf("[NVS] Failed to open namespace '%s'; using defaults\n", NVS_NAMESPACE);
        return false;
    }

    current_.backlightPct = clampBacklightPct(
        g_prefs.getUChar(kKeyBacklight, LCD_BL_DEFAULT_PCT));
    current_.ampOnDelayMs = clampAmpOnDelayMs(
        g_prefs.getUShort(kKeyAmpOnMs, AMP_ON_DELAY_DEFAULT_MS));
    current_.ampOffDelaySec = clampAmpOffDelaySec(
        g_prefs.getUShort(kKeyAmpOffSec, AMP_OFF_DELAY_DEFAULT_SEC));
    current_.masterVolDb = clampVolumeDb(
        g_prefs.getFloat(kKeyMasterVol, -20.0f));
    current_.masterMuted = g_prefs.getBool(kKeyMasterMut, false);

    saved_ = current_;
    dirty_ = false;

    Serial.printf("[NVS] Loaded settings: BL=%u%%, ampOn=%u ms, ampOff=%u s%s, master=%.1f dB%s\n",
                  static_cast<unsigned>(current_.backlightPct),
                  static_cast<unsigned>(current_.ampOnDelayMs),
                  static_cast<unsigned>(current_.ampOffDelaySec),
                  current_.ampOffDelaySec == 0u ? " (Never)" : "",
                  current_.masterVolDb,
                  current_.masterMuted ? " (MUTED)" : "");
    return true;
}

void SettingsStore::markDirty() {
    dirty_        = true;
    lastChangeMs_ = millis();
}

void SettingsStore::setBacklightPct(uint8_t pct) {
    const uint8_t clamped = clampBacklightPct(pct);
    if (clamped == current_.backlightPct) return;
    current_.backlightPct = clamped;
    markDirty();
}

void SettingsStore::setAmpOnDelayMs(uint16_t ms) {
    const uint16_t clamped = clampAmpOnDelayMs(ms);
    if (clamped == current_.ampOnDelayMs) return;
    current_.ampOnDelayMs = clamped;
    markDirty();
}

void SettingsStore::setAmpOffDelaySec(uint16_t sec) {
    const uint16_t clamped = clampAmpOffDelaySec(sec);
    if (clamped == current_.ampOffDelaySec) return;
    current_.ampOffDelaySec = clamped;
    markDirty();
}

void SettingsStore::setMasterVolume(float db, bool muted) {
    const float clamped = clampVolumeDb(db);
    if (clamped == current_.masterVolDb && muted == current_.masterMuted) return;
    current_.masterVolDb = clamped;
    current_.masterMuted = muted;
    markDirty();
}

void SettingsStore::update(uint32_t nowMs) {
    if (!ready_ || !dirty_) return;
    if (static_cast<uint32_t>(nowMs - lastChangeMs_) < NVS_SAVE_DEBOUNCE_MS) return;

    if (current_.backlightPct != saved_.backlightPct) {
        g_prefs.putUChar(kKeyBacklight, current_.backlightPct);
    }
    if (current_.ampOnDelayMs != saved_.ampOnDelayMs) {
        g_prefs.putUShort(kKeyAmpOnMs, current_.ampOnDelayMs);
    }
    if (current_.ampOffDelaySec != saved_.ampOffDelaySec) {
        g_prefs.putUShort(kKeyAmpOffSec, current_.ampOffDelaySec);
    }
    if (current_.masterVolDb != saved_.masterVolDb) {
        g_prefs.putFloat(kKeyMasterVol, current_.masterVolDb);
    }
    if (current_.masterMuted != saved_.masterMuted) {
        g_prefs.putBool(kKeyMasterMut, current_.masterMuted);
    }

    saved_ = current_;
    dirty_ = false;
    Serial.printf("[NVS] Saved settings: BL=%u%%, ampOn=%u ms, ampOff=%u s%s, master=%.1f dB%s\n",
                  static_cast<unsigned>(saved_.backlightPct),
                  static_cast<unsigned>(saved_.ampOnDelayMs),
                  static_cast<unsigned>(saved_.ampOffDelaySec),
                  saved_.ampOffDelaySec == 0u ? " (Never)" : "",
                  saved_.masterVolDb,
                  saved_.masterMuted ? " (MUTED)" : "");
}
