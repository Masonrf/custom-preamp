#include "settings_store.h"

#include <Arduino.h>
#include <Preferences.h>
#include <cmath>
#include <cstring>

namespace {

Preferences g_prefs;

constexpr const char* kKeyDevName   = "dev_name";
constexpr const char* kKeyWifiSsid  = "wifi_ssid";
constexpr const char* kKeyWifiPass  = "wifi_pass";
constexpr const char* kKeyBacklight = "bl_pct";
constexpr const char* kKeyAmpOnMs   = "amp_on_ms";
constexpr const char* kKeyAmpOffSec = "amp_off_s";
constexpr const char* kKeyMasterVol = "mst_vol";
constexpr const char* kKeyMasterPan = "mst_pan";
constexpr const char* kKeyMasterMut = "mst_mut";
constexpr const char* kKeyEqBlob    = "eq_cfg";
constexpr const char* kKeyFftSrc    = "fft_src";
constexpr const char* kKeyEqFftOvl  = "eq_fft";

constexpr const char* kKeyInVol[AUDIO_INPUT_COUNT] = {"in0_vol", "in1_vol", "in2_vol", "in3_vol"};
constexpr const char* kKeyInPan[AUDIO_INPUT_COUNT] = {"in0_pan", "in1_pan", "in2_pan", "in3_pan"};
constexpr const char* kKeyInMut[AUDIO_INPUT_COUNT] = {"in0_mut", "in1_mut", "in2_mut", "in3_mut"};

constexpr uint8_t kEqBlobMagic   = 0xE1u;
constexpr uint8_t kEqBlobVersion = 1u;

struct __attribute__((packed)) NvsEqBlobV1 {
    uint8_t magic;
    uint8_t version;
    uint8_t bypassed;
    uint8_t reserved;
    struct __attribute__((packed)) Band {
        uint8_t enabled;
        uint8_t type;
        uint8_t pad[2];
        float   freqHz;
        float   gainDb;
        float   q;
    } bands[EQ_BAND_COUNT];
};

bool eqBandEqual(const EqBandConfig& a, const EqBandConfig& b) {
    return a.enabled == b.enabled &&
           a.type    == b.type &&
           fabsf(a.freqHz - b.freqHz) < 0.01f &&
           fabsf(a.gainDb - b.gainDb) < 0.005f &&
           fabsf(a.q - b.q) < 0.001f;
}

bool eqConfigEqual(const EqConfig& a, const EqConfig& b) {
    if (a.bypassed != b.bypassed) return false;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        if (!eqBandEqual(a.bands[i], b.bands[i])) return false;
    }
    return true;
}

void packEqBlob(const EqConfig& cfg, NvsEqBlobV1& blob) {
    std::memset(&blob, 0, sizeof(blob));
    blob.magic    = kEqBlobMagic;
    blob.version  = kEqBlobVersion;
    blob.bypassed = cfg.bypassed ? 1u : 0u;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        blob.bands[i].enabled = cfg.bands[i].enabled ? 1u : 0u;
        blob.bands[i].type    = static_cast<uint8_t>(cfg.bands[i].type);
        blob.bands[i].freqHz  = cfg.bands[i].freqHz;
        blob.bands[i].gainDb  = cfg.bands[i].gainDb;
        blob.bands[i].q       = cfg.bands[i].q;
    }
}

bool unpackEqBlob(const NvsEqBlobV1& blob, EqConfig& out) {
    if (blob.magic != kEqBlobMagic || blob.version != kEqBlobVersion) {
        return false;
    }
    EqConfig parsed{};
    parsed.bypassed = (blob.bypassed != 0u);
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        parsed.bands[i].enabled = (blob.bands[i].enabled != 0u);
        parsed.bands[i].type    = eq_math::clampFilterType(blob.bands[i].type);
        parsed.bands[i].freqHz  = eq_math::clampFreqHz(blob.bands[i].freqHz);
        parsed.bands[i].gainDb  = eq_math::clampGainDb(blob.bands[i].gainDb);
        parsed.bands[i].q       = eq_math::clampQ(blob.bands[i].q);
    }
    out = parsed;
    return true;
}

void copyTruncated(const char* src, char* dst, size_t dstSize) {
    if (dstSize == 0u) return;
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, dstSize - 1u);
    dst[dstSize - 1u] = '\0';
}

}  // namespace

SettingsStore::SettingsStore() {
    mutex_ = xSemaphoreCreateMutexStatic(&mutexBuf_);
}

void SettingsStore::lock() const {
    if (mutex_ != nullptr) {
        xSemaphoreTake(mutex_, portMAX_DELAY);
    }
}

void SettingsStore::unlock() const {
    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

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
    if (!std::isfinite(db)) return VOLUME_MIN_DB;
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

void SettingsStore::sanitizeDeviceName(const char* raw, char* out, size_t outSize) {
    if (outSize == 0u) return;
    size_t w = 0u;
    if (raw != nullptr) {
        for (size_t i = 0u; raw[i] != '\0' && w + 1u < outSize; ++i) {
            const char c = raw[i];
            const bool isAlnum = (c >= 'a' && c <= 'z') ||
                                 (c >= 'A' && c <= 'Z') ||
                                 (c >= '0' && c <= '9');
            if (isAlnum || c == '-' || c == '_') {
                out[w++] = (c == '_') ? '-' : c;
            }
        }
    }
    // Trim leading/trailing hyphens for clean mDNS hostnames
    while (w > 0u && out[w - 1u] == '-') --w;
    size_t start = 0u;
    while (start < w && out[start] == '-') ++start;
    if (start > 0u && start < w) {
        std::memmove(out, out + start, w - start);
        w -= start;
    } else if (start >= w) {
        w = 0u;
    }
    out[w] = '\0';
    if (w == 0u) {
        copyTruncated(DEFAULT_DEVICE_NAME, out, outSize);
    }
}

bool SettingsStore::begin() {
    lock();
    ready_ = g_prefs.begin(NVS_NAMESPACE, false);
    if (!ready_) {
        unlock();
        Serial.printf("[NVS] Failed to open namespace '%s'; using defaults\n", NVS_NAMESPACE);
        return false;
    }

    char rawName[UserSettings::kDeviceNameMaxLen + 1]{};
    g_prefs.getString(kKeyDevName, rawName, sizeof(rawName));
    sanitizeDeviceName(rawName, current_.deviceName, sizeof(current_.deviceName));

    g_prefs.getString(kKeyWifiSsid, current_.wifiSsid, sizeof(current_.wifiSsid));
    g_prefs.getString(kKeyWifiPass, current_.wifiPass, sizeof(current_.wifiPass));

    current_.backlightPct = clampBacklightPct(
        g_prefs.getUChar(kKeyBacklight, LCD_BL_DEFAULT_PCT));
    current_.ampOnDelayMs = clampAmpOnDelayMs(
        g_prefs.getUShort(kKeyAmpOnMs, AMP_ON_DELAY_DEFAULT_MS));
    current_.ampOffDelaySec = clampAmpOffDelaySec(
        g_prefs.getUShort(kKeyAmpOffSec, AMP_OFF_DELAY_DEFAULT_SEC));
    current_.masterVolDb = clampVolumeDb(
        g_prefs.getFloat(kKeyMasterVol, -20.0f));
    current_.masterPan = clampPanPct(
        g_prefs.getChar(kKeyMasterPan, 0));
    current_.masterMuted = g_prefs.getBool(kKeyMasterMut, false);

    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        current_.inputVolDb[i] = clampVolumeDb(g_prefs.getFloat(kKeyInVol[i], 0.0f));
        current_.inputPan[i]   = clampPanPct(g_prefs.getChar(kKeyInPan[i], 0));
        current_.inputMuted[i] = g_prefs.getBool(kKeyInMut[i], false);
    }

    current_.eq = EqConfig::defaultFlat();
    NvsEqBlobV1 eqBlob{};
    if (g_prefs.getBytesLength(kKeyEqBlob) == sizeof(NvsEqBlobV1)) {
        if (g_prefs.getBytes(kKeyEqBlob, &eqBlob, sizeof(eqBlob)) == sizeof(NvsEqBlobV1)) {
            unpackEqBlob(eqBlob, current_.eq);
        }
    }

    current_.fftSource = clampFftSource(
        g_prefs.getUChar(kKeyFftSrc, static_cast<uint8_t>(FftSource::Output)));
    current_.eqFftOverlay = g_prefs.getBool(kKeyEqFftOvl, true);

    saved_ = current_;
    dirty_ = false;
    stateRev_.store(1u, std::memory_order_release);

    const UserSettings snap = current_;
    unlock();

    Serial.printf("[NVS] Loaded settings: name='%s', wifi='%s', BL=%u%%, ampOn=%u ms, ampOff=%u s%s, master=%.1f dB pan=%d%s, eq=%s\n",
                  snap.deviceName,
                  snap.wifiSsid[0] != '\0' ? snap.wifiSsid : "(none)",
                  static_cast<unsigned>(snap.backlightPct),
                  static_cast<unsigned>(snap.ampOnDelayMs),
                  static_cast<unsigned>(snap.ampOffDelaySec),
                  snap.ampOffDelaySec == 0u ? " (Never)" : "",
                  snap.masterVolDb,
                  static_cast<int>(snap.masterPan),
                  snap.masterMuted ? " (MUTED)" : "",
                  snap.eq.bypassed ? "BYPASS" : "ON");
    return true;
}

UserSettings SettingsStore::get() const {
    lock();
    const UserSettings copy = current_;
    unlock();
    return copy;
}

void SettingsStore::markDirtyLocked() {
    dirty_        = true;
    lastChangeMs_ = millis();
    uint16_t next = static_cast<uint16_t>(stateRev_.load(std::memory_order_relaxed) + 1u);
    if (next == 0u) next = 1u;
    stateRev_.store(next, std::memory_order_release);
}

void SettingsStore::setBacklightPct(uint8_t pct) {
    const uint8_t clamped = clampBacklightPct(pct);
    lock();
    if (clamped != current_.backlightPct) {
        current_.backlightPct = clamped;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setAmpOnDelayMs(uint16_t ms) {
    const uint16_t clamped = clampAmpOnDelayMs(ms);
    lock();
    if (clamped != current_.ampOnDelayMs) {
        current_.ampOnDelayMs = clamped;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setAmpOffDelaySec(uint16_t sec) {
    const uint16_t clamped = clampAmpOffDelaySec(sec);
    lock();
    if (clamped != current_.ampOffDelaySec) {
        current_.ampOffDelaySec = clamped;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setMasterVolume(float db, bool muted) {
    const float clamped = clampVolumeDb(db);
    lock();
    if (clamped != current_.masterVolDb || muted != current_.masterMuted) {
        current_.masterVolDb = clamped;
        current_.masterMuted = muted;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setMasterVolume(float db, int8_t panPct, bool muted) {
    const float  clampedDb  = clampVolumeDb(db);
    const int8_t clampedPan = clampPanPct(panPct);
    lock();
    if (clampedDb != current_.masterVolDb ||
        clampedPan != current_.masterPan ||
        muted != current_.masterMuted) {
        current_.masterVolDb = clampedDb;
        current_.masterPan   = clampedPan;
        current_.masterMuted = muted;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setMasterPan(int8_t panPct) {
    const int8_t clamped = clampPanPct(panPct);
    lock();
    if (clamped != current_.masterPan) {
        current_.masterPan = clamped;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setInputMix(uint8_t inputIdx, float db, int8_t panPct, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    const float  clampedDb  = clampVolumeDb(db);
    const int8_t clampedPan = clampPanPct(panPct);
    lock();
    if (clampedDb != current_.inputVolDb[inputIdx] ||
        clampedPan != current_.inputPan[inputIdx] ||
        muted != current_.inputMuted[inputIdx]) {
        current_.inputVolDb[inputIdx] = clampedDb;
        current_.inputPan[inputIdx]   = clampedPan;
        current_.inputMuted[inputIdx] = muted;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setEqConfig(const EqConfig& eq) {
    const EqConfig clean = eq_math::sanitizeConfig(eq);
    lock();
    if (!eqConfigEqual(clean, current_.eq)) {
        current_.eq = clean;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setEqBypassed(bool bypassed) {
    lock();
    if (bypassed != current_.eq.bypassed) {
        current_.eq.bypassed = bypassed;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setEqBand(uint8_t bandIdx, const EqBandConfig& band) {
    if (bandIdx >= EQ_BAND_COUNT) return;
    const EqBandConfig clean = eq_math::sanitizeBand(band);
    lock();
    if (!eqBandEqual(clean, current_.eq.bands[bandIdx])) {
        current_.eq.bands[bandIdx] = clean;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setFftSource(FftSource src) {
    const FftSource clamped = clampFftSource(static_cast<uint8_t>(src));
    lock();
    if (clamped != current_.fftSource) {
        current_.fftSource = clamped;
        markDirtyLocked();
    }
    unlock();
}

void SettingsStore::setEqFftOverlay(bool enabled) {
    lock();
    if (enabled != current_.eqFftOverlay) {
        current_.eqFftOverlay = enabled;
        markDirtyLocked();
    }
    unlock();
}

bool SettingsStore::setWifiCredentials(const char* ssid, const char* password, const char* deviceName) {
    lock();
    copyTruncated(ssid, current_.wifiSsid, sizeof(current_.wifiSsid));
    copyTruncated(password, current_.wifiPass, sizeof(current_.wifiPass));
    if (deviceName != nullptr && deviceName[0] != '\0') {
        sanitizeDeviceName(deviceName, current_.deviceName, sizeof(current_.deviceName));
    }

    bool ok = true;
    if (ready_) {
        g_prefs.putString(kKeyWifiSsid, current_.wifiSsid);
        g_prefs.putString(kKeyWifiPass, current_.wifiPass);
        g_prefs.putString(kKeyDevName,  current_.deviceName);
        copyTruncated(current_.wifiSsid,   saved_.wifiSsid,   sizeof(saved_.wifiSsid));
        copyTruncated(current_.wifiPass,   saved_.wifiPass,   sizeof(saved_.wifiPass));
        copyTruncated(current_.deviceName, saved_.deviceName, sizeof(saved_.deviceName));
    } else {
        ok = false;
    }

    uint16_t next = static_cast<uint16_t>(stateRev_.load(std::memory_order_relaxed) + 1u);
    if (next == 0u) next = 1u;
    stateRev_.store(next, std::memory_order_release);

    const UserSettings snap = current_;
    unlock();

    Serial.printf("[NVS] Saved Wi-Fi credentials: ssid='%s', name='%s'\n",
                  snap.wifiSsid[0] != '\0' ? snap.wifiSsid : "(cleared)",
                  snap.deviceName);
    return ok;
}

bool SettingsStore::setDeviceName(const char* deviceName) {
    lock();
    char sanitized[UserSettings::kDeviceNameMaxLen + 1]{};
    sanitizeDeviceName(deviceName, sanitized, sizeof(sanitized));
    copyTruncated(sanitized, current_.deviceName, sizeof(current_.deviceName));

    bool ok = true;
    if (ready_) {
        g_prefs.putString(kKeyDevName, current_.deviceName);
        copyTruncated(current_.deviceName, saved_.deviceName, sizeof(saved_.deviceName));
    } else {
        ok = false;
    }

    uint16_t next = static_cast<uint16_t>(stateRev_.load(std::memory_order_relaxed) + 1u);
    if (next == 0u) next = 1u;
    stateRev_.store(next, std::memory_order_release);

    const UserSettings snap = current_;
    unlock();

    Serial.printf("[NVS] Saved amplifier name: '%s'\n", snap.deviceName);
    return ok;
}

void SettingsStore::resetUserSettingsToDefaults() {
    lock();
    UserSettings def{};
    copyTruncated(current_.deviceName, def.deviceName, sizeof(def.deviceName));
    copyTruncated(current_.wifiSsid,   def.wifiSsid,   sizeof(def.wifiSsid));
    copyTruncated(current_.wifiPass,   def.wifiPass,   sizeof(def.wifiPass));
    current_ = def;

    if (ready_) {
        g_prefs.putUChar(kKeyBacklight, current_.backlightPct);
        g_prefs.putUShort(kKeyAmpOnMs,  current_.ampOnDelayMs);
        g_prefs.putUShort(kKeyAmpOffSec, current_.ampOffDelaySec);
        g_prefs.putFloat(kKeyMasterVol, current_.masterVolDb);
        g_prefs.putChar(kKeyMasterPan,  current_.masterPan);
        g_prefs.putBool(kKeyMasterMut,  current_.masterMuted);
        for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
            g_prefs.putFloat(kKeyInVol[i], current_.inputVolDb[i]);
            g_prefs.putChar(kKeyInPan[i],  current_.inputPan[i]);
            g_prefs.putBool(kKeyInMut[i],  current_.inputMuted[i]);
        }
        NvsEqBlobV1 blob{};
        packEqBlob(current_.eq, blob);
        g_prefs.putBytes(kKeyEqBlob, &blob, sizeof(blob));
        g_prefs.putUChar(kKeyFftSrc,   static_cast<uint8_t>(current_.fftSource));
        g_prefs.putBool(kKeyEqFftOvl,  current_.eqFftOverlay);
        saved_ = current_;
        dirty_ = false;
    } else {
        dirty_ = true;
        lastChangeMs_ = millis();
    }

    uint16_t next = static_cast<uint16_t>(stateRev_.load(std::memory_order_relaxed) + 1u);
    if (next == 0u) next = 1u;
    stateRev_.store(next, std::memory_order_release);
    unlock();

    Serial.println("[NVS] Reset all user settings to factory defaults (Wi-Fi preserved)");
}

void SettingsStore::update(uint32_t nowMs) {
    lock();
    if (!ready_ || !dirty_) {
        unlock();
        return;
    }
    if (static_cast<uint32_t>(nowMs - lastChangeMs_) < NVS_SAVE_DEBOUNCE_MS) {
        unlock();
        return;
    }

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
    if (current_.masterPan != saved_.masterPan) {
        g_prefs.putChar(kKeyMasterPan, current_.masterPan);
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
    if (!eqConfigEqual(current_.eq, saved_.eq)) {
        NvsEqBlobV1 blob{};
        packEqBlob(current_.eq, blob);
        g_prefs.putBytes(kKeyEqBlob, &blob, sizeof(blob));
    }
    if (current_.fftSource != saved_.fftSource) {
        g_prefs.putUChar(kKeyFftSrc, static_cast<uint8_t>(current_.fftSource));
    }
    if (current_.eqFftOverlay != saved_.eqFftOverlay) {
        g_prefs.putBool(kKeyEqFftOvl, current_.eqFftOverlay);
    }

    saved_ = current_;
    dirty_ = false;
    const UserSettings snap = saved_;
    unlock();

    Serial.printf("[NVS] Saved settings: BL=%u%%, ampOn=%u ms, ampOff=%u s%s, master=%.1f dB pan=%d%s, eq=%s\n",
                  static_cast<unsigned>(snap.backlightPct),
                  static_cast<unsigned>(snap.ampOnDelayMs),
                  static_cast<unsigned>(snap.ampOffDelaySec),
                  snap.ampOffDelaySec == 0u ? " (Never)" : "",
                  snap.masterVolDb,
                  static_cast<int>(snap.masterPan),
                  snap.masterMuted ? " (MUTED)" : "",
                  snap.eq.bypassed ? "BYPASS" : "ON");
}
