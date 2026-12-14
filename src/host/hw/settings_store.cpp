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
constexpr const char* kKeyFftSrc    = "fft_src";
constexpr const char* kKeyEqFftOvl  = "eq_fft";

constexpr const char* kKeyInVol[AUDIO_INPUT_COUNT] = {"in0_vol", "in1_vol", "in2_vol", "in3_vol"};
constexpr const char* kKeyInPan[AUDIO_INPUT_COUNT] = {"in0_pan", "in1_pan", "in2_pan", "in3_pan"};
constexpr const char* kKeyInMut[AUDIO_INPUT_COUNT] = {"in0_mut", "in1_mut", "in2_mut", "in3_mut"};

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

int8_t SettingsStore::clampPanPct(int8_t panPct) {
    if (panPct < -100) return -100;
    if (panPct > 100)  return 100;
    return panPct;
}

FftSource SettingsStore::clampFftSource(uint8_t raw) {
    if (raw > static_cast<uint8_t>(FftSource::Output)) {
        return FftSource::Output;
    }
    return static_cast<FftSource>(raw);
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

    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        current_.inputVolDb[i] = clampVolumeDb(g_prefs.getFloat(kKeyInVol[i], 0.0f));
        current_.inputPan[i]   = clampPanPct(g_prefs.getChar(kKeyInPan[i], 0));
        current_.inputMuted[i] = g_prefs.getBool(kKeyInMut[i], false);
    }
    current_.fftSource = clampFftSource(
        g_prefs.getUChar(kKeyFftSrc, static_cast<uint8_t>(FftSource::Output)));
    current_.eqFftOverlay = g_prefs.getBool(kKeyEqFftOvl, true);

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

void SettingsStore::setInputMix(uint8_t inputIdx, float db, int8_t panPct, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    const float clampedDb   = clampVolumeDb(db);
    const int8_t clampedPan = clampPanPct(panPct);
    if (clampedDb == current_.inputVolDb[inputIdx] &&
        clampedPan == current_.inputPan[inputIdx] &&
        muted == current_.inputMuted[inputIdx]) {
        return;
    }
    current_.inputVolDb[inputIdx] = clampedDb;
    current_.inputPan[inputIdx]   = clampedPan;
    current_.inputMuted[inputIdx] = muted;
    markDirty();
}

void SettingsStore::setFftSource(FftSource src) {
    const FftSource clamped = clampFftSource(static_cast<uint8_t>(src));
    if (clamped == current_.fftSource) return;
    current_.fftSource = clamped;
    markDirty();
}

void SettingsStore::setEqFftOverlay(bool enabled) {
    if (enabled == current_.eqFftOverlay) return;
    current_.eqFftOverlay = enabled;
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
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        if (current_.inputVolDb[i] != saved_.inputVolDb[i]) {
            g_prefs.putFloat(kKeyInVol[i], current_.inputVolDb[i]);
        }
        if (current_.inputPan[i] != saved_.inputPan[i]) {
            g_prefs.putChar(kKeyInPan[i], current_.inputPan[i]);
        }
        if (current_.inputMuted[i] != saved_.inputMuted[i]) {
            g_prefs.putBool(kKeyInMut[i], current_.inputMuted[i]);
        }
    }
    if (current_.fftSource != saved_.fftSource) {
        g_prefs.putUChar(kKeyFftSrc, static_cast<uint8_t>(current_.fftSource));
    }
    if (current_.eqFftOverlay != saved_.eqFftOverlay) {
        g_prefs.putBool(kKeyEqFftOvl, current_.eqFftOverlay);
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
