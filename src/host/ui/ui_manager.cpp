#include "ui_manager.h"

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <bb_captouch.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <cmath>
#include <cstring>
#include <stdio.h>

#include "../audio/audio_engine.h"
#include "../hw/board_hw.h"
#include "../hw/settings_store.h"
#include "../web/web_manager.h"
#include "config.h"
#include "pins_host.h"
#include "telemetry.h"

namespace {

constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(
        ((static_cast<uint16_t>(r) & 0xF8u) << 8) |
        ((static_cast<uint16_t>(g) & 0xFCu) << 3) |
        (static_cast<uint16_t>(b) >> 3));
}

// Emerald / Cyan Pro-Audio Dark Theme (RGB565)
constexpr uint16_t COL_BG          = rgb565(8, 11, 15);     // #080B0F matte obsidian
constexpr uint16_t COL_HEADER      = rgb565(15, 21, 29);    // #0F151D header & sidebar
constexpr uint16_t COL_CARD        = rgb565(19, 27, 37);    // #131B25 surface card
constexpr uint16_t COL_CARD_HI     = rgb565(18, 52, 46);    // #12342E subtle active emerald tint
constexpr uint16_t COL_BORDER      = rgb565(36, 52, 70);    // #243446 crisp 1px border
constexpr uint16_t COL_TRACK       = rgb565(26, 37, 50);    // #1A2532 meter/slider track
constexpr uint16_t COL_EMERALD     = rgb565(16, 185, 129);  // #10B981 solid focus & primary accent
constexpr uint16_t COL_EMERALD_DIM = rgb565(14, 62, 52);    // #0E3E34 graph area fill
constexpr uint16_t COL_GREEN_FLASH = rgb565(34, 197, 94);   // #22C55E bright confirmation flash
constexpr uint16_t COL_CYAN        = rgb565(6, 182, 212);   // #06B6D4 secondary accent / C0 / FFT
constexpr uint16_t COL_CYAN_BAR    = rgb565(10, 114, 136);  // #0A7288 blended 58% cyan FFT bar fill
constexpr uint16_t COL_BLUE        = rgb565(56, 165, 255);  // #38A5FF FFT ON indicator
constexpr uint16_t COL_ORANGE      = rgb565(251, 146, 60);  // #FB923C EQ ON indicator
constexpr uint16_t COL_CYAN_DIM    = rgb565(12, 58, 72);    // #0C3A48 subtle FFT baseline
constexpr uint16_t COL_AMBER       = rgb565(245, 158, 11);  // #F59E0B warn / VU mid / edit / SRAM
constexpr uint16_t COL_AMBER_DIM   = rgb565(64, 45, 14);    // #402D0E SRAM area fill
constexpr uint16_t COL_RED         = rgb565(244, 63, 94);   // #F43F5E fault / clip / mute
constexpr uint16_t COL_TEXT        = rgb565(232, 245, 242); // #E8F5F2 primary text
constexpr uint16_t COL_MUTED       = rgb565(122, 150, 168); // #7A96A8 secondary text
constexpr uint16_t COL_DARK_TEXT   = rgb565(4, 24, 18);     // #041812 dark text on emerald/amber

constexpr float    kMeterFloorDb          = -80.0f;
constexpr float    kMeterFallDbPerSec     = 180.0f; // Real-time bargraph decay rate (dB/s)
constexpr float    kPeakReleaseDbPerSec   = 18.0f;  // Smooth peak-hold release after 1 s hold (dB/s)
constexpr float    kMeterRedrawEpsDb      = 1.0f;   // Minimum dB change to push a partial meter region (~1 px)
constexpr uint32_t kLiveRefreshIntervalMs = 66u;    // ~15 Hz partial-region meter refresh (saves Core 0 SPI time)
constexpr uint32_t kFftPushIntervalMs     = 66u;    // ~15 Hz FFT SPI push (matches 15 Hz 50%-overlap FFT & WS telemetry)
constexpr uint32_t kAmpResetFlashMs       = 900u;

constexpr const char* kSidebarLabels[5]   = {"MIX", "EQ", "FFT", "MTR", "SYS"};
constexpr const char* kInputShortNames[4] = {"BT", "ANA", "USB", "SPD"};

constexpr const char* kEqFilterTypeNames[7] = {
    "Peak", "Low Shelf", "High Shelf", "Low Pass", "High Pass", "Notch", "All Pass"
};

constexpr const char* kFftSourceLabels[5] = {"BT", "ANA", "USB", "SPD", "OUT"};

struct Rect {
    int16_t x;
    int16_t y;
    int16_t w;
    int16_t h;

    bool contains(int16_t px, int16_t py) const {
        return px >= x && px < (x + w) && py >= y && py < (y + h);
    }
};

// Shared subpage Back button: visual pill is {4, 20, 48, 17}; touch target extends to
// the top-left bezel ({0, 0, 68, 41}) so fingertip taps register reliably without overlapping
// any subpage controls (which begin at y >= 42).
constexpr Rect kBackBtnRect          = {4,   20,  48,  17};
constexpr Rect kBackBtnHitRect       = {0,   0,   68,  41};

// Home screen hit rects (verified against drawHomeScreen coordinates)
constexpr Rect kHomeMiniPlotRect     = {56,  100, 178, 134};
constexpr Rect kHomeFaderTouchRect   = {282, 38,  38,  166};
constexpr Rect kHomeMuteRect         = {240, 206, 76,  32};
constexpr int16_t kHomeFaderY        = 46;
constexpr int16_t kHomeFaderH        = 146;

// Equalizer hit rects (verified against drawEqualizerScreen coordinates with generous finger margins)
constexpr Rect kEqFftOverlayRect     = {196, 40,  58,  28};
constexpr Rect kEqBypassRect         = {254, 40,  60,  28};
constexpr Rect kEqBandDoneRect       = {8,   176, 55,  24};
constexpr Rect kEqTypeBtnRect        = {64,  179, 118, 19};
constexpr Rect kEqTypeBtnHitRect     = {63,  176, 124, 24};
constexpr Rect kEqParamMinusRect     = {246, 176, 34,  24};
constexpr Rect kEqParamPlusRect      = {280, 176, 34,  24};
constexpr Rect kEqParamTileRects[3] = {
    {14,  201, 93, 27},  // 0: FREQ (visual)
    {113, 201, 93, 27},  // 1: GAIN (visual)
    {212, 201, 93, 27},  // 2: Q    (visual)
};
constexpr Rect kEqParamTileHitRects[3] = {
    {12,  201, 97, 35},  // 0: FREQ (touch)
    {111, 201, 97, 35},  // 1: GAIN (touch)
    {210, 201, 97, 35},  // 2: Q    (touch)
};

// System hit rects (verified against drawSystemScreen coordinates)
constexpr Rect kSysBlSliderRect      = {8,   118, 304, 36};
constexpr Rect kSysAmpOnCardRect     = {8,   156, 149, 36};
constexpr Rect kSysAmpOnMinusRect    = {8,   164, 42,  28};
constexpr Rect kSysAmpOnPlusRect     = {115, 164, 42,  28};
constexpr Rect kSysAmpOffCardRect    = {163, 156, 149, 36};
constexpr Rect kSysAmpOffMinusRect   = {163, 164, 42,  28};
constexpr Rect kSysAmpOffPlusRect    = {270, 164, 42,  28};
constexpr Rect kSysAmpResetRect      = {8,   196, 149, 38};
constexpr Rect kSysAmpResetHitRect   = {8,   196, 149, 42};

inline uint32_t elapsedSince(uint32_t nowMs, uint32_t sinceMs) {
    const int32_t diff = static_cast<int32_t>(nowMs - sinceMs);
    return (diff > 0) ? static_cast<uint32_t>(diff) : 0u;
}

// Discrete encoder / touch step presets for AMP ON (0.0..10.0 s) and AMP OFF (10 s..60 min, Never)
constexpr uint16_t kAmpOnStepsMs[] = {
    0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000,
    1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000,
    6000, 7000, 8000, 9000, 10000
};
constexpr size_t kAmpOnStepCount = sizeof(kAmpOnStepsMs) / sizeof(kAmpOnStepsMs[0]);

constexpr uint16_t kAmpOffStepsSec[] = {
    10, 15, 20, 30, 45, 60, 120, 180, 300, 600, 900, 1200, 1800, 2700, 3600, 0
};
constexpr size_t kAmpOffStepCount = sizeof(kAmpOffStepsSec) / sizeof(kAmpOffStepsSec[0]);

void formatAmpOnDelay(uint16_t ms, char* buf, size_t len) {
    snprintf(buf, len, "%.1f s", static_cast<float>(ms) / 1000.0f);
}

void formatAmpOffDelay(uint16_t sec, char* buf, size_t len) {
    if (sec == 0u) {
        snprintf(buf, len, "Never");
    } else if (sec < 60u) {
        snprintf(buf, len, "%u s", static_cast<unsigned>(sec));
    } else if ((sec % 60u) == 0u) {
        snprintf(buf, len, "%u min", static_cast<unsigned>(sec / 60u));
    } else {
        snprintf(buf, len, "%um%02us", static_cast<unsigned>(sec / 60u), static_cast<unsigned>(sec % 60u));
    }
}

bool statusChanged(const BoardStatus& a, const BoardStatus& b) {
    return a.ampFault         != b.ampFault ||
           a.ampClipOtw       != b.ampClipOtw ||
           a.codecError       != b.codecError ||
           a.analogJack       != b.analogJack ||
           a.ampInReset       != b.ampInReset ||
           a.ampStandby       != b.ampStandby ||
           a.ampResetActive   != b.ampResetActive ||
           a.ampResetCooldown != b.ampResetCooldown ||
           a.audioDetected    != b.audioDetected ||
           a.audioSourceMask  != b.audioSourceMask;
}

TFT_eSPI    g_tft;
TFT_eSprite g_sprite{&g_tft};
BBCapTouch  g_touch;

// Internal-SRAM staging buffer for contiguous 64-byte SPI FIFO bursts during partial-region blits
constexpr size_t kBlitBufPixels = 2048;
uint16_t         g_blitBuf[kBlitBufPixels];

// Pushes a rectangular sub-region of g_sprite to g_tft using a single setAddrWindow() call
// and contiguous pushPixels() bursts (eliminates per-row command/CS overhead of cropped pushSprite).
void pushSpriteRegion(int16_t x, int16_t y, int16_t w, int16_t h) {
    if (w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x >= static_cast<int16_t>(LCD_WIDTH) || y >= static_cast<int16_t>(LCD_HEIGHT)) return;
    if (x + w > static_cast<int16_t>(LCD_WIDTH))  w = static_cast<int16_t>(LCD_WIDTH)  - x;
    if (y + h > static_cast<int16_t>(LCD_HEIGHT)) h = static_cast<int16_t>(LCD_HEIGHT) - y;
    if (w <= 0 || h <= 0) return;

    const uint16_t* base = static_cast<const uint16_t*>(g_sprite.getPointer());
    if (base == nullptr) return;

    g_tft.startWrite();
    g_tft.setAddrWindow(x, y, w, h);
    const bool oldSwap = g_tft.getSwapBytes();
    g_tft.setSwapBytes(false);

    size_t buffered = 0;
    for (int16_t row = 0; row < h; ++row) {
        if (buffered + static_cast<size_t>(w) > kBlitBufPixels) {
            g_tft.pushPixels(g_blitBuf, static_cast<uint32_t>(buffered));
            buffered = 0;
        }
        const uint16_t* srcRow = base + static_cast<size_t>(y + row) * LCD_WIDTH + x;
        memcpy(g_blitBuf + buffered, srcRow, static_cast<size_t>(w) * sizeof(uint16_t));
        buffered += static_cast<size_t>(w);
    }
    if (buffered > 0) {
        g_tft.pushPixels(g_blitBuf, static_cast<uint32_t>(buffered));
    }

    g_tft.setSwapBytes(oldSwap);
    g_tft.endWrite();
}

inline bool meterPairChanged(float l, float r, float pkL, float pkR,
                             float prevL, float prevR, float prevPkL, float prevPkR) {
    return fabsf(l - prevL) >= kMeterRedrawEpsDb ||
           fabsf(r - prevR) >= kMeterRedrawEpsDb ||
           fabsf(pkL - prevPkL) >= kMeterRedrawEpsDb ||
           fabsf(pkR - prevPkR) >= kMeterRedrawEpsDb;
}

float abs32ToDb(uint32_t peakAbs, float offsetDb = 0.0f) {
    if (peakAbs == 0u) return kMeterFloorDb;
    const float norm = static_cast<float>(peakAbs) / 2147483648.0f;
    const float db = 20.0f * log10f(norm) + offsetDb;
    return (db < kMeterFloorDb) ? kMeterFloorDb : (db > 0.0f ? 0.0f : db);
}

float dbToNorm01(float db) {
    float n = (db - kMeterFloorDb) / (0.0f - kMeterFloorDb);
    if (n < 0.0f) n = 0.0f;
    if (n > 1.0f) n = 1.0f;
    return n;
}

float fftDbToNorm01(float db) {
    float n = (db - FFT_FLOOR_DB) / (0.0f - FFT_FLOOR_DB);
    if (n < 0.0f) n = 0.0f;
    if (n > 1.0f) n = 1.0f;
    return n;
}

void formatShortFreq(float hz, char* buf, size_t len) {
    if (hz >= 10000.0f) {
        snprintf(buf, len, "%.0fk", hz / 1000.0f);
    } else if (hz >= 1000.0f) {
        snprintf(buf, len, "%.1fk", hz / 1000.0f);
    } else {
        snprintf(buf, len, "%.0f", hz);
    }
}

void formatPan(int8_t panPct, char* buf, size_t len) {
    if (panPct == 0) {
        snprintf(buf, len, "C");
    } else if (panPct < 0) {
        snprintf(buf, len, "L%d", -static_cast<int>(panPct));
    } else {
        snprintf(buf, len, "R%d", static_cast<int>(panPct));
    }
}

const char* touchSensorName(int sensorType) {
    switch (sensorType) {
        case CT_TYPE_FT6X36: return "FT6x36";
        case CT_TYPE_GT911:  return "GT911";
        case CT_TYPE_CST820: return "CST820";
        case CT_TYPE_CST226: return "CST226";
        default:             return "UNKNOWN";
    }
}

}  // namespace

UiManager::UiManager() {
    telemMutex_ = xSemaphoreCreateMutexStatic(&telemMutexBuf_);
    for (uint8_t i = 0; i < METER_CHANNEL_COUNT; ++i) {
        liveTelemetry_.meterRms[i]  = static_cast<int8_t>(kMeterFloorDb);
        liveTelemetry_.meterPeak[i] = static_cast<int8_t>(kMeterFloorDb);
    }
}

void UiManager::readLiveTelemetry(UiLiveTelemetry& out) const {
    if (telemMutex_ != nullptr) xSemaphoreTake(telemMutex_, portMAX_DELAY);
    out = liveTelemetry_;
    if (telemMutex_ != nullptr) xSemaphoreGive(telemMutex_);
}

void UiManager::publishLiveTelemetry() {
    if (hw_ == nullptr) return;
    const BoardStatus st = hw_->status();

    auto clampDbI8 = [](float db) -> int8_t {
        if (db < -120.0f) db = -120.0f;
        if (db > 0.0f)    db = 0.0f;
        return static_cast<int8_t>(lroundf(db));
    };

    UiLiveTelemetry next{};
    for (uint8_t i = 0; i < kInputCount; ++i) {
        const bool active = !inputMuted_[i] && isInputSourceLive(i, st);
        next.meterRms[i * 2u]      = clampDbI8(active ? liveInLeftDb_[i]  : kMeterFloorDb);
        next.meterRms[i * 2u + 1u] = clampDbI8(active ? liveInRightDb_[i] : kMeterFloorDb);
        next.meterPeak[i * 2u]     = clampDbI8(active ? peakInLeftDb_[i]  : kMeterFloorDb);
        next.meterPeak[i * 2u + 1u]= clampDbI8(active ? peakInRightDb_[i] : kMeterFloorDb);
    }
    next.meterRms[8]    = clampDbI8(liveLeftDb_);
    next.meterRms[9]    = clampDbI8(liveRightDb_);
    next.meterPeak[8]   = clampDbI8(peakLeftDb_);
    next.meterPeak[9]   = clampDbI8(peakRightDb_);
    next.cpu0Pct        = cpu0Pct_;
    next.cpu1Pct        = cpu1Pct_;
    next.sramUsedPct    = sramUsedPct_;
    next.psramUsedPct   = psramUsedPct_;

    if (telemMutex_ != nullptr) xSemaphoreTake(telemMutex_, portMAX_DELAY);
    liveTelemetry_ = next;
    if (telemMutex_ != nullptr) xSemaphoreGive(telemMutex_);
}

void UiManager::pushEqToAudioAndSettings() {
    EqConfig eq{};
    eq.bypassed = eqBypassed_;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        eq.bands[i].enabled = eqEnabled_[i];
        eq.bands[i].type    = eqType_[i];
        eq.bands[i].freqHz  = eqFreqHz_[i];
        eq.bands[i].gainDb  = eqGainDb_[i];
        eq.bands[i].q       = eqQ_[i];
    }
    if (audio_ != nullptr) {
        audio_->setEqConfig(eq);
    }
    if (settings_ != nullptr) {
        settings_->setEqConfig(eq);
    }
}

void UiManager::syncFromExternalState(uint32_t nowMs) {
    if (settings_ != nullptr) {
        const uint16_t rev = settings_->stateRev();
        if (rev != lastSyncedStateRev_) {
            lastSyncedStateRev_ = rev;
            const UserSettings cfg = settings_->get();

            std::strncpy(deviceName_, cfg.deviceName, sizeof(deviceName_) - 1u);
            deviceName_[sizeof(deviceName_) - 1u] = '\0';

            const uint8_t newBl = SettingsStore::clampBacklightPct(cfg.backlightPct);
            if (newBl != backlightPct_) {
                backlightPct_ = newBl;
                if (displayAwake_) {
                    appliedBacklightPct_ = static_cast<float>(backlightPct_);
                    applyBacklightPwm(appliedBacklightPct_);
                }
            }

            masterVolDb_  = cfg.masterVolDb;
            masterMuted_  = cfg.masterMuted;
            for (uint8_t i = 0; i < kInputCount; ++i) {
                inputVolDb_[i] = cfg.inputVolDb[i];
                inputPan_[i]   = cfg.inputPan[i];
                inputMuted_[i] = cfg.inputMuted[i];
            }

            eqBypassed_ = cfg.eq.bypassed;
            for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
                eqEnabled_[i] = cfg.eq.bands[i].enabled;
                eqType_[i]    = cfg.eq.bands[i].type;
                eqFreqHz_[i]  = cfg.eq.bands[i].freqHz;
                eqGainDb_[i]  = cfg.eq.bands[i].gainDb;
                eqQ_[i]       = cfg.eq.bands[i].q;
            }
            eqFftOverlay_ = cfg.eqFftOverlay;

            const uint8_t newFftSrc = static_cast<uint8_t>(cfg.fftSource);
            if (newFftSrc != fftSourceIdx_ && newFftSrc <= static_cast<uint8_t>(FftSource::Output)) {
                fftSourceIdx_ = newFftSrc;
                for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
                    fftDispDb_[b]   = FFT_FLOOR_DB;
                    fftPeakDb_[b]   = FFT_FLOOR_DB;
                    fftTargetDb_[b] = static_cast<int8_t>(FFT_FLOOR_DB);
                }
            }
            extRedrawPending_ = true;
        }
    }

    // Rate-limit full-screen SPI redraws from rapid external (WebUI) slider drags (~8 Hz max)
    // so dragging sliders over WebSocket never saturates Core 0 SPI bandwidth.
    if (extRedrawPending_ && static_cast<uint32_t>(nowMs - lastExtRedrawMs_) >= 120u) {
        extRedrawPending_ = false;
        lastExtRedrawMs_  = nowMs;
        dirty_            = true;
    }

    if (hw_ != nullptr) {
        const uint32_t rstSeq = hw_->manualResetSeq();
        if (rstSeq != lastSyncedResetSeq_) {
            lastSyncedResetSeq_   = rstSeq;
            ampResetFlashUntilMs_ = nowMs + kAmpResetFlashMs;
            if (screen_ == Screen::System) {
                dirty_ = true;
            }
        }
    }

    if (web_ != nullptr) {
        char nextWifi[sizeof(lastWifiStatusLine_)];
        web_->copyStatusLine(nextWifi, sizeof(nextWifi));
        if (std::strcmp(nextWifi, lastWifiStatusLine_) != 0) {
            std::strncpy(lastWifiStatusLine_, nextWifi, sizeof(lastWifiStatusLine_) - 1u);
            lastWifiStatusLine_[sizeof(lastWifiStatusLine_) - 1u] = '\0';
            if (screen_ == Screen::System) {
                dirty_ = true;
            }
        }
    }
}

bool UiManager::begin(BoardHw& hw, AudioEngine& audio, SettingsStore& settings) {
    hw_       = &hw;
    audio_    = &audio;
    settings_ = &settings;

    const UserSettings cfg = settings_->get();
    std::strncpy(deviceName_, cfg.deviceName, sizeof(deviceName_) - 1u);
    deviceName_[sizeof(deviceName_) - 1u] = '\0';

    backlightPct_        = SettingsStore::clampBacklightPct(cfg.backlightPct);
    appliedBacklightPct_ = static_cast<float>(backlightPct_);
    masterVolDb_         = SettingsStore::clampVolumeDb(cfg.masterVolDb);
    masterMuted_         = cfg.masterMuted;
    fftSourceIdx_        = static_cast<uint8_t>(cfg.fftSource);
    eqFftOverlay_        = cfg.eqFftOverlay;
    eqBypassed_          = cfg.eq.bypassed;
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        eqEnabled_[i] = cfg.eq.bands[i].enabled;
        eqType_[i]    = cfg.eq.bands[i].type;
        eqFreqHz_[i]  = cfg.eq.bands[i].freqHz;
        eqGainDb_[i]  = cfg.eq.bands[i].gainDb;
        eqQ_[i]       = cfg.eq.bands[i].q;
    }
    lastSyncedStateRev_  = settings_->stateRev();
    lastSyncedResetSeq_  = hw_->manualResetSeq();
    displayAwake_        = true;
    const uint32_t nowMs = millis();
    lastDisplayActivityMs_ = nowMs;
    lastBacklightTickMs_   = nowMs;
    lastMeterUpdateMs_     = nowMs;
    lastFftUpdateMs_       = nowMs;
    for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
        fftDispDb_[b]   = FFT_FLOOR_DB;
        fftPeakDb_[b]   = FFT_FLOOR_DB;
        fftTargetDb_[b] = static_cast<int8_t>(FFT_FLOOR_DB);
    }

    // Sync initial master volume/pan, per-input mix states, EQ, FFT tap (loaded from NVS), and jack status to AudioEngine
    audio_->setMasterVolume(masterVolDb_, cfg.masterPan, masterMuted_);
    audio_->setEqConfig(cfg.eq);
    audio_->setFftSource(static_cast<FftSource>(fftSourceIdx_));
    for (uint8_t i = 0; i < kInputCount; ++i) {
        inputVolDb_[i] = SettingsStore::clampVolumeDb(cfg.inputVolDb[i]);
        inputPan_[i]   = SettingsStore::clampPanPct(cfg.inputPan[i]);
        inputMuted_[i] = cfg.inputMuted[i];
        audio_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
    }
    audio_->setAnalogJackConnected(hw_->status().analogJack);

    // 1. Initialize ILI9341V LCD via TFT_eSPI (FSPI / SPI2, 10 MHz)
    //    IPS ILI9341V panel requires inversion ON (TFT_INVON) and BGR color order
    //    (MADCTL bit 3 = 1) so dark obsidian (#080B0F) and emerald (#10B981) render accurately.
    g_tft.init();
    g_tft.setRotation(LCD_ROTATION);
    g_tft.invertDisplay(true);
    g_tft.writecommand(TFT_MADCTL);
    g_tft.writedata(TFT_MAD_MV | TFT_MAD_BGR);
    g_tft.fillScreen(COL_BG);

    // 2. Allocate full-screen 320x240 RGB565 double-buffer sprite in Octal PSRAM (153.6 KB)
    g_sprite.setAttribute(PSRAM_ENABLE, true);
    g_sprite.setColorDepth(16);
    void* buf = g_sprite.createSprite(LCD_WIDTH, LCD_HEIGHT);
    spriteReady_ = (buf != nullptr);
    Serial.printf("[UI] ILI9341V init: OK (%ux%u rot=%u), PSRAM sprite: %s (PSRAM free: %lu B)\n",
                  LCD_WIDTH, LCD_HEIGHT, LCD_ROTATION,
                  spriteReady_ ? "OK" : "FAILED",
                  static_cast<unsigned long>(ESP.getFreePsram()));

    // 3. Initialize capacitive touch (FT6336G on I2C @ 400 kHz)
    const int touchRc = g_touch.init(PIN_CTP_SDA, PIN_CTP_SCL, PIN_CTP_RST, PIN_CTP_INT, CTP_I2C_FREQ_HZ);
    touchReady_ = (touchRc == CT_SUCCESS);
    if (touchReady_) {
        g_touch.setOrientation(CTP_ORIENTATION_DEG, CTP_NATIVE_WIDTH, CTP_NATIVE_HEIGHT);
    }
    Serial.printf("[UI] FT6336G touch init: %s (type=%s, SDA=%d SCL=%d RST=%d INT=%d)\n",
                  touchReady_ ? "OK" : "NOT FOUND",
                  touchReady_ ? touchSensorName(g_touch.sensorType()) : "NONE",
                  PIN_CTP_SDA, PIN_CTP_SCL, PIN_CTP_RST, PIN_CTP_INT);

    // 4. Initialize 32 kHz 10-bit LEDC backlight PWM on GPIO 38 (active HIGH)
    backlightReady_ = ledcAttach(PIN_LCD_BL, LCD_BL_PWM_FREQ_HZ, LCD_BL_PWM_RES_BITS);
    if (backlightReady_) {
        applyBacklightPwm(appliedBacklightPct_);
    }
    Serial.printf("[UI] Backlight PWM (GPIO %d): %s (%lu Hz, %u-bit, %u%%, UI idle dim=%lu s)\n",
                  PIN_LCD_BL,
                  backlightReady_ ? "OK" : "FAILED",
                  static_cast<unsigned long>(LCD_BL_PWM_FREQ_HZ),
                  LCD_BL_PWM_RES_BITS,
                  backlightPct_,
                  static_cast<unsigned long>(LCD_BL_IDLE_TIMEOUT_MS / 1000u));

    // 5. Prime initial CPU & SRAM telemetry baseline
    sampleSystemStats(millis());

    lastRenderedStatus_ = hw_->status();
    dirty_ = true;
    render();
    return spriteReady_;
}

bool UiManager::startTask() {
    BaseType_t ok = xTaskCreatePinnedToCore(
        uiTaskTrampoline,
        "ui_core0",
        3584,
        this,
        2,
        nullptr,
        0);
    Serial.printf("[UI] Core 0 UI task: %s (Emerald hybrid UI + 60s CPU/SRAM graphs)\n",
                  ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

void UiManager::applyBacklightPwm(float percent) {
    if (!backlightReady_) return;
    if (percent < 0.0f)   percent = 0.0f;
    if (percent > 100.0f) percent = 100.0f;

    constexpr uint32_t kMaxDuty = (1u << LCD_BL_PWM_RES_BITS) - 1u;
    uint32_t duty = 0u;
    if (percent > 0.05f) {
        float curved = 0.0f;
        if (percent >= 5.0f) {
            const float norm = percent / 100.0f;
            curved = 0.03f + 0.97f * (norm * norm);
        } else {
            // Smooth linear ramp to 0 between 5% and 0% during standby fade
            constexpr float kAt5Pct = 0.03f + 0.97f * (0.05f * 0.05f);
            curved = (percent / 5.0f) * kAt5Pct;
        }
        duty = static_cast<uint32_t>(curved * static_cast<float>(kMaxDuty) + 0.5f);
        if (duty > kMaxDuty) duty = kMaxDuty;
    }
    ledcWrite(PIN_LCD_BL, duty);
}

void UiManager::setBacklightPercent(uint8_t percent) {
    const uint8_t clamped = SettingsStore::clampBacklightPct(percent);
    backlightPct_ = clamped;
    if (settings_ != nullptr) {
        settings_->setBacklightPct(clamped);
    }
    if (displayAwake_) {
        appliedBacklightPct_ = static_cast<float>(clamped);
        applyBacklightPwm(appliedBacklightPct_);
    }
}

void UiManager::wakeDisplay(uint32_t nowMs, const char* source) {
    lastDisplayActivityMs_ = nowMs;
    if (!displayAwake_) {
        displayAwake_ = true;
        dirty_        = true;
        Serial.printf("[UI] Display woken by %s -> backlight %u%%\n",
                      source, static_cast<unsigned>(backlightPct_));
    }
}

void UiManager::updateBacklightStandby(uint32_t nowMs, bool audioDetected) {
    // Display dimming uses its own 60 s UI-inactivity timer (separate from AMP OFF DELAY),
    // and stays awake / wakes immediately whenever audio is present.
    if (audioDetected) {
        wakeDisplay(nowMs, "audio");
    } else if (displayAwake_ && LCD_BL_IDLE_TIMEOUT_MS > 0u) {
        if (elapsedSince(nowMs, lastDisplayActivityMs_) >= LCD_BL_IDLE_TIMEOUT_MS) {
            displayAwake_ = false;
            Serial.printf("[UI] Display idle standby (no audio/UI input for %lu s) -> backlight 0%%\n",
                          static_cast<unsigned long>(LCD_BL_IDLE_TIMEOUT_MS / 1000u));
        }
    }

    const float targetPct = displayAwake_ ? static_cast<float>(backlightPct_) : 0.0f;
    const uint32_t dtMs   = elapsedSince(nowMs, lastBacklightTickMs_);
    lastBacklightTickMs_  = nowMs;

    if (fabsf(appliedBacklightPct_ - targetPct) > 0.05f) {
        const float maxStep = (static_cast<float>(dtMs) * 100.0f) / static_cast<float>(LCD_BL_FADE_MS);
        if (appliedBacklightPct_ < targetPct) {
            appliedBacklightPct_ = fminf(targetPct, appliedBacklightPct_ + maxStep);
        } else {
            appliedBacklightPct_ = fmaxf(targetPct, appliedBacklightPct_ - maxStep);
        }
        applyBacklightPwm(appliedBacklightPct_);
    }
}

void UiManager::stepAmpOnDelay(int32_t steps) {
    if (steps == 0) return;
    const uint16_t cur = hw_->ampOnDelayMs();
    int32_t bestIdx = 0;
    uint32_t bestDiff = UINT32_MAX;
    for (size_t i = 0; i < kAmpOnStepCount; ++i) {
        const uint32_t d = (kAmpOnStepsMs[i] > cur) ? (kAmpOnStepsMs[i] - cur) : (cur - kAmpOnStepsMs[i]);
        if (d < bestDiff) {
            bestDiff = d;
            bestIdx  = static_cast<int32_t>(i);
        }
    }
    int32_t nextIdx = bestIdx + steps;
    if (nextIdx < 0) nextIdx = 0;
    if (nextIdx >= static_cast<int32_t>(kAmpOnStepCount)) {
        nextIdx = static_cast<int32_t>(kAmpOnStepCount - 1);
    }
    const uint16_t nextMs = kAmpOnStepsMs[nextIdx];
    hw_->setAmpOnDelayMs(nextMs);
    if (settings_ != nullptr) {
        settings_->setAmpOnDelayMs(nextMs);
    }
    dirty_ = true;
}

void UiManager::stepAmpOffDelay(int32_t steps) {
    if (steps == 0) return;
    const uint16_t cur = hw_->ampOffDelaySec();
    int32_t bestIdx = static_cast<int32_t>(kAmpOffStepCount - 1);
    if (cur != 0u) {
        uint32_t bestDiff = UINT32_MAX;
        for (size_t i = 0; i + 1 < kAmpOffStepCount; ++i) {
            const uint32_t d = (kAmpOffStepsSec[i] > cur) ? (kAmpOffStepsSec[i] - cur) : (cur - kAmpOffStepsSec[i]);
            if (d < bestDiff) {
                bestDiff = d;
                bestIdx  = static_cast<int32_t>(i);
            }
        }
    }
    int32_t nextIdx = bestIdx + steps;
    if (nextIdx < 0) nextIdx = 0;
    if (nextIdx >= static_cast<int32_t>(kAmpOffStepCount)) {
        nextIdx = static_cast<int32_t>(kAmpOffStepCount - 1);
    }
    const uint16_t nextSec = kAmpOffStepsSec[nextIdx];
    hw_->setAmpOffDelaySec(nextSec);
    if (settings_ != nullptr) {
        settings_->setAmpOffDelaySec(nextSec);
    }
    dirty_ = true;
}

void UiManager::uiTaskTrampoline(void* arg) {
    static_cast<UiManager*>(arg)->taskLoop();
}

void UiManager::taskLoop() {
    for (;;) {
        const uint32_t nowMs = millis();

        // 1. Update live per-source audio meters, audio detection, and 32-bin FFT display
        updateAudioMeters(nowMs);
        updateFftDisplay(nowMs);
        syncFromExternalState(nowMs);

        // 2. Poll encoder, push switch, hardware status pins, and amp standby/fault FSM on Core 0
        hw_->update();
        const BoardStatus st = hw_->status();
        audio_->setAnalogJackConnected(st.analogJack);
        const bool usbMounted   = audio_->isUsbMounted();
        const bool usbStreaming = audio_->isUsbStreaming();
        const bool spdifLocked  = audio_->isSpdifLocked();
        if (statusChanged(st, lastRenderedStatus_) ||
            usbMounted != lastUsbMounted_ ||
            usbStreaming != lastUsbStreaming_ ||
            spdifLocked != lastSpdifLocked_) {
            lastRenderedStatus_ = st;
            lastUsbMounted_     = usbMounted;
            lastUsbStreaming_   = usbStreaming;
            lastSpdifLocked_    = spdifLocked;
            dirty_ = true;
        }

        const int32_t encDelta = hw_->consumeEncoderDelta();
        const bool btnPressed  = hw_->consumeButtonPressed();
        if (encDelta != 0 || btnPressed) {
            if (!displayAwake_) {
                // First encoder action wakes display without accidentally changing a control
                wakeDisplay(nowMs, "encoder");
            } else {
                lastDisplayActivityMs_ = nowMs;
                handleEncoder(encDelta, btnPressed);
            }
        }

        // 3. Poll FT6336G capacitive touch
        if (touchReady_) {
            handleTouch(nowMs);
        }

        // 4. Update display backlight standby / smooth wake-sleep fade
        updateBacklightStandby(nowMs, st.audioDetected);

        // 5. Flush debounced NVS settings writes on Core 0
        if (settings_ != nullptr) {
            settings_->update(nowMs);
        }

        // 6. Expire temporary AMP RESET green confirmation flash
        if (ampResetFlashUntilMs_ != 0u &&
            static_cast<int32_t>(nowMs - ampResetFlashUntilMs_) >= 0) {
            ampResetFlashUntilMs_ = 0u;
            if (screen_ == Screen::System) {
                dirty_ = true;
            }
        }

        // 7. Sample per-core CPU % & internal SRAM % at 1 Hz for rolling 60 s graphs
        if (elapsedSince(nowMs, lastSysTickMs_) >= 1000u) {
            lastSysTickMs_ = nowMs;
            sampleSystemStats(nowMs);
            if (screen_ == Screen::System) {
                sysLiveDirty_ = true;
            }
        }

        // 8. Full-screen redraw when UI state / navigation / badges changed,
        //    otherwise fast ~30 Hz partial-region updates for live meters, FFT, and 1 Hz System graphs.
        if (dirty_ && elapsedSince(nowMs, lastRenderMs_) >= 33u) {
            render();
            lastRenderMs_   = millis();
            lastSlowTickMs_ = lastRenderMs_;
            dirty_          = false;
            sysLiveDirty_   = false;
            fftDirty_       = false;
        } else if (displayAwake_ && elapsedSince(nowMs, lastSlowTickMs_) >= kLiveRefreshIntervalMs) {
            lastSlowTickMs_ = nowMs;
            renderLiveRegions();
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void UiManager::setFftSourceIdx(uint8_t idx) {
    if (idx > static_cast<uint8_t>(FftSource::Output)) return;
    fftSourceIdx_ = idx;
    const FftSource src = static_cast<FftSource>(idx);
    if (audio_ != nullptr) {
        audio_->setFftSource(src);
    }
    if (settings_ != nullptr) {
        settings_->setFftSource(src);
    }
    for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
        fftDispDb_[b]   = FFT_FLOOR_DB;
        fftPeakDb_[b]   = FFT_FLOOR_DB;
        fftTargetDb_[b] = static_cast<int8_t>(FFT_FLOOR_DB);
    }
    dirty_ = true;
}

void UiManager::toggleEqFftOverlay() {
    eqFftOverlay_ = !eqFftOverlay_;
    if (settings_ != nullptr) {
        settings_->setEqFftOverlay(eqFftOverlay_);
    }
    dirty_ = true;
}

void UiManager::updateFftDisplay(uint32_t nowMs) {
    if (audio_ == nullptr) return;

    const uint32_t dtMs = elapsedSince(nowMs, lastFftUpdateMs_);
    lastFftUpdateMs_    = nowMs;
    const float dtSec   = fminf(0.25f, static_cast<float>(dtMs) / 1000.0f);

    FftSnapshot snap{};
    audio_->readFftSnapshot(snap);
    if (snap.frameSeq != lastFftFrameSeq_) {
        lastFftFrameSeq_ = snap.frameSeq;
        for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
            int8_t v = snap.binsDb[b];
            if (v < static_cast<int8_t>(FFT_FLOOR_DB)) v = static_cast<int8_t>(FFT_FLOOR_DB);
            if (v > 0) v = 0;
            fftTargetDb_[b] = v;
        }
    }

    const float barFall  = 180.0f * dtSec;
    const float peakFall = 18.0f * dtSec;
    bool changed = false;

    for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
        const float prevDisp = fftDispDb_[b];
        const float prevPeak = fftPeakDb_[b];
        const float tgt      = static_cast<float>(fftTargetDb_[b]);

        float nextDisp = prevDisp;
        if (tgt > prevDisp) {
            nextDisp = prevDisp + (tgt - prevDisp) * 0.55f;
            if (tgt - nextDisp < 0.25f) nextDisp = tgt;
        } else if (prevDisp > tgt) {
            nextDisp = fmaxf(tgt, prevDisp - barFall);
        }
        if (nextDisp < FFT_FLOOR_DB) nextDisp = FFT_FLOOR_DB;

        float nextPeak = prevPeak;
        if (nextDisp >= prevPeak) {
            nextPeak = nextDisp;
        } else {
            nextPeak = fmaxf(nextDisp, prevPeak - peakFall);
        }
        if (nextPeak < FFT_FLOOR_DB) nextPeak = FFT_FLOOR_DB;

        fftDispDb_[b] = nextDisp;
        fftPeakDb_[b] = nextPeak;

        if (fabsf(nextDisp - prevDisp) >= 0.35f || fabsf(nextPeak - prevPeak) >= 0.35f) {
            changed = true;
        }
    }

    if (changed) {
        fftDirty_ = true;
    }
}

void UiManager::updateAudioMeters(uint32_t nowMs) {
    const AudioPassthroughStats stats = audio_->readAndResetStats();
    const uint32_t dtMs = elapsedSince(nowMs, lastMeterUpdateMs_);
    lastMeterUpdateMs_  = nowMs;
    const float dtSec   = fminf(0.25f, static_cast<float>(dtMs) / 1000.0f);
    const float decayDb = kMeterFallDbPerSec * dtSec;
    const float pkDrop  = kPeakReleaseDbPerSec * dtSec;

    uint8_t detectedMask = 0u;
    for (uint8_t i = 0; i < kInputCount; ++i) {
        const float rawL = abs32ToDb(stats.inputPeakLeftAbs[i]);
        const float rawR = abs32ToDb(stats.inputPeakRightAbs[i]);

        liveInLeftDb_[i]  = (rawL > liveInLeftDb_[i])  ? rawL : fmaxf(kMeterFloorDb, liveInLeftDb_[i]  - decayDb);
        liveInRightDb_[i] = (rawR > liveInRightDb_[i]) ? rawR : fmaxf(kMeterFloorDb, liveInRightDb_[i] - decayDb);

        if (liveInLeftDb_[i] >= peakInLeftDb_[i]) {
            peakInLeftDb_[i] = liveInLeftDb_[i];
            peakInLeftMs_[i] = nowMs;
        } else if (elapsedSince(nowMs, peakInLeftMs_[i]) >= METER_PEAK_HOLD_MS) {
            peakInLeftDb_[i] = fmaxf(liveInLeftDb_[i], peakInLeftDb_[i] - pkDrop);
        }

        if (liveInRightDb_[i] >= peakInRightDb_[i]) {
            peakInRightDb_[i] = liveInRightDb_[i];
            peakInRightMs_[i] = nowMs;
        } else if (elapsedSince(nowMs, peakInRightMs_[i]) >= METER_PEAK_HOLD_MS) {
            peakInRightDb_[i] = fmaxf(liveInRightDb_[i], peakInRightDb_[i] - pkDrop);
        }

        const uint8_t bit = static_cast<uint8_t>(1u << i);
        if ((stats.sourceSignalMask & bit) != 0u) {
            sourceDetected_[i]  = true;
            lastSourceSigMs_[i] = nowMs;
        } else if (sourceDetected_[i] &&
                   elapsedSince(nowMs, lastSourceSigMs_[i]) >= AUDIO_DETECT_HOLD_MS) {
            sourceDetected_[i] = false;
        }
        if (sourceDetected_[i]) {
            detectedMask |= bit;
        }
    }

    hw_->setAudioDetected(detectedMask != 0u, detectedMask);

    const float rawOutL = abs32ToDb(stats.outPeakLeftAbs, OUTPUT_METER_OFFSET_DB);
    const float rawOutR = abs32ToDb(stats.outPeakRightAbs, OUTPUT_METER_OFFSET_DB);

    liveLeftDb_  = (rawOutL > liveLeftDb_)  ? rawOutL : fmaxf(kMeterFloorDb, liveLeftDb_  - decayDb);
    liveRightDb_ = (rawOutR > liveRightDb_) ? rawOutR : fmaxf(kMeterFloorDb, liveRightDb_ - decayDb);

    if (liveLeftDb_ >= peakLeftDb_) {
        peakLeftDb_     = liveLeftDb_;
        peakLeftTimeMs_ = nowMs;
    } else if (elapsedSince(nowMs, peakLeftTimeMs_) >= METER_PEAK_HOLD_MS) {
        peakLeftDb_ = fmaxf(liveLeftDb_, peakLeftDb_ - pkDrop);
    }

    if (liveRightDb_ >= peakRightDb_) {
        peakRightDb_     = liveRightDb_;
        peakRightTimeMs_ = nowMs;
    } else if (elapsedSince(nowMs, peakRightTimeMs_) >= METER_PEAK_HOLD_MS) {
        peakRightDb_ = fmaxf(liveRightDb_, peakRightDb_ - pkDrop);
    }

    publishLiveTelemetry();
}

void UiManager::sampleSystemStats(uint32_t /*nowMs*/) {
    // 1. Internal SRAM & Octal PSRAM usage %
    const size_t totalSram = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);
    const size_t freeSram  = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (totalSram > 0u && freeSram <= totalSram) {
        const size_t used = totalSram - freeSram;
        const size_t pct  = (used * 100u + totalSram / 2u) / totalSram;
        sramUsedPct_ = static_cast<uint8_t>(pct > 100u ? 100u : pct);
    }

    const size_t totalPsram = ESP.getPsramSize();
    const size_t freePsram  = ESP.getFreePsram();
    if (totalPsram > 0u && freePsram <= totalPsram) {
        const size_t used = totalPsram - freePsram;
        const size_t pct  = (used * 100u + totalPsram / 2u) / totalPsram;
        psramUsedPct_ = static_cast<uint8_t>(pct > 100u ? 100u : pct);
    }

    // 2. Per-core CPU load via FreeRTOS esp_timer runtime stats on IDLE0 & IDLE1
    const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
    TaskStatus_t idle0{};
    TaskStatus_t idle1{};
    TaskHandle_t h0 = xTaskGetIdleTaskHandleForCore(0);
    TaskHandle_t h1 = xTaskGetIdleTaskHandleForCore(1);
    if (h0 != nullptr) vTaskGetInfo(h0, &idle0, pdFALSE, eInvalid);
    if (h1 != nullptr) vTaskGetInfo(h1, &idle1, pdFALSE, eInvalid);

    if (lastSysSampleUs_ != 0u && nowUs > lastSysSampleUs_) {
        const uint64_t dtUs   = nowUs - lastSysSampleUs_;
        const uint32_t dIdle0 = static_cast<uint32_t>(idle0.ulRunTimeCounter - lastIdleRun0_);
        const uint32_t dIdle1 = static_cast<uint32_t>(idle1.ulRunTimeCounter - lastIdleRun1_);

        auto calcBusyPct = [dtUs](uint32_t dIdleUs) -> uint8_t {
            if (static_cast<uint64_t>(dIdleUs) >= dtUs) return 0u;
            const uint64_t busyUs = dtUs - static_cast<uint64_t>(dIdleUs);
            const uint64_t pct = (busyUs * 100u + dtUs / 2u) / dtUs;
            return static_cast<uint8_t>(pct > 100u ? 100u : pct);
        };
        cpu0Pct_ = calcBusyPct(dIdle0);
        cpu1Pct_ = calcBusyPct(dIdle1);
    }

    lastSysSampleUs_ = nowUs;
    lastIdleRun0_    = idle0.ulRunTimeCounter;
    lastIdleRun1_    = idle1.ulRunTimeCounter;

    // 3. Push into 60-sample circular history buffers
    cpu0Hist_[sysHistHead_]  = cpu0Pct_;
    cpu1Hist_[sysHistHead_]  = cpu1Pct_;
    sramHist_[sysHistHead_]  = sramUsedPct_;
    psramHist_[sysHistHead_] = psramUsedPct_;
    sysHistHead_ = static_cast<uint8_t>((sysHistHead_ + 1u) % kSysHistLen);
    if (sysHistCount_ < kSysHistLen) {
        ++sysHistCount_;
    }
    publishLiveTelemetry();
}

void UiManager::triggerAmpResetFeedback(uint32_t nowMs) {
    ampResetFlashUntilMs_ = nowMs + kAmpResetFlashMs;
    hw_->triggerManualAmpReset();
    lastSyncedResetSeq_   = hw_->manualResetSeq();
    dirty_ = true;
}

void UiManager::adjustActiveEqParam(int32_t steps, bool fineStep) {
    if (steps == 0) return;
    const uint8_t b = eqSelectedBand_;

    switch (eqActiveParam_) {
        case EqParam::Freq: {
            const float factor = powf(fineStep ? 1.059463f : 1.122462f, static_cast<float>(steps));
            float nextHz = eqFreqHz_[b] * factor;
            if (nextHz < EQ_FREQ_MIN_HZ) nextHz = EQ_FREQ_MIN_HZ;
            if (nextHz > EQ_FREQ_MAX_HZ) nextHz = EQ_FREQ_MAX_HZ;
            if (nextHz >= 1000.0f)     nextHz = roundf(nextHz / 10.0f) * 10.0f;
            else if (nextHz >= 100.0f) nextHz = roundf(nextHz);
            else                       nextHz = roundf(nextHz * 2.0f) * 0.5f;
            eqFreqHz_[b] = nextHz;
            break;
        }
        case EqParam::Gain: {
            const float stepDb = fineStep ? 0.5f : 1.5f;
            float nextDb = eqGainDb_[b] + static_cast<float>(steps) * stepDb;
            if (nextDb < EQ_GAIN_MIN_DB) nextDb = EQ_GAIN_MIN_DB;
            if (nextDb > EQ_GAIN_MAX_DB) nextDb = EQ_GAIN_MAX_DB;
            eqGainDb_[b]  = roundf(nextDb * 2.0f) * 0.5f;
            eqEnabled_[b] = true;
            break;
        }
        case EqParam::Q: {
            float q = eqQ_[b];
            const int32_t count = (steps > 0) ? steps : -steps;
            const float dir = (steps > 0) ? 1.0f : -1.0f;
            for (int32_t i = 0; i < count; ++i) {
                float dq = fineStep ? 0.10f : 0.20f;
                if (q >= 4.0f || (dir < 0.0f && q > 4.0f))      dq = fineStep ? 0.25f : 0.50f;
                else if (q < 1.0f || (dir < 0.0f && q <= 1.0f)) dq = fineStep ? 0.05f : 0.10f;
                q += dir * dq;
            }
            if (q < EQ_Q_MIN) q = EQ_Q_MIN;
            if (q > EQ_Q_MAX) q = EQ_Q_MAX;
            eqQ_[b] = roundf(q * 20.0f) * 0.05f;
            break;
        }
    }
    pushEqToAudioAndSettings();
}

uint8_t UiManager::focusCountForScreen(Screen s) const {
    switch (s) {
        case Screen::Home:      return 8;   // 0..4 sidebar, 5=FFT+EQ, 6=Mute, 7=VolSlider
        case Screen::Inputs:    return 5;   // Level 1: 0=Back, 1..4 = BT, ANA, USB, SPD boxes
        case Screen::Equalizer: return 13;  // Level 1: 0=Back, 1=FFT+, 2=Bypass, 3..12 = Band 1..10 boxes
        case Screen::Spectrum:  return 6;   // 0=Back, 1..5 = BT, ANA, USB, SPD, OUT
        case Screen::Meters:    return 1;   // 0=Back
        case Screen::System:    return 5;   // 0=Back, 1=Backlight, 2=AmpOnDelay, 3=AmpOffDelay, 4=AmpReset
    }
    return 1;
}

void UiManager::goToScreen(Screen next) {
    screen_           = next;
    focusIdx_         = (next == Screen::Home) ? 7 : 0;  // Home starts with cursor on Volume slider (unselected)
    homeVolSelected_  = false;
    inputBoxActive_   = -1;
    inputSubFocus_    = 0;
    inputEditTarget_  = InputEditTarget::None;
    eqInBandBox_      = false;
    eqSubFocus_       = 0;
    eqEditTarget_     = EqEditTarget::None;
    sysEditTarget_    = SysEditTarget::None;
    dirty_ = true;
}

void UiManager::handleEncoder(int32_t delta, bool pressed) {
    // 1. Active Value Edit Modes (turn modifies value, press exits Edit Mode)
    if (screen_ == Screen::System && sysEditTarget_ != SysEditTarget::None) {
        if (delta != 0) {
            if (sysEditTarget_ == SysEditTarget::Backlight) {
                int32_t nextPct = static_cast<int32_t>(backlightPct_) + delta * 5;
                if (nextPct < 5)   nextPct = 5;
                if (nextPct > 100) nextPct = 100;
                setBacklightPercent(static_cast<uint8_t>(nextPct));
                dirty_ = true;
            } else if (sysEditTarget_ == SysEditTarget::AmpOnDelay) {
                stepAmpOnDelay(delta);
            } else if (sysEditTarget_ == SysEditTarget::AmpOffDelay) {
                stepAmpOffDelay(delta);
            }
        }
        if (pressed) {
            sysEditTarget_ = SysEditTarget::None;
            dirty_ = true;
        }
        return;
    }

    if (screen_ == Screen::Inputs && inputBoxActive_ >= 0 && inputEditTarget_ != InputEditTarget::None) {
        const uint8_t ch = static_cast<uint8_t>(inputBoxActive_);
        if (delta != 0) {
            if (inputEditTarget_ == InputEditTarget::Volume) {
                float v = inputVolDb_[ch] + static_cast<float>(delta);
                if (v < VOLUME_MIN_DB) v = VOLUME_MIN_DB;
                if (v > VOLUME_MAX_DB) v = VOLUME_MAX_DB;
                inputVolDb_[ch] = v;
                inputMuted_[ch] = (v <= VOLUME_MIN_DB);
                audio_->setInputMix(ch, inputVolDb_[ch], inputPan_[ch], inputMuted_[ch]);
                if (settings_ != nullptr) {
                    settings_->setInputMix(ch, inputVolDb_[ch], inputPan_[ch], inputMuted_[ch]);
                }
            } else if (inputEditTarget_ == InputEditTarget::Pan) {
                int32_t p = static_cast<int32_t>(inputPan_[ch]) + delta * 5;
                if (p < -100) p = -100;
                if (p > 100)  p = 100;
                inputPan_[ch] = static_cast<int8_t>(p);
                audio_->setInputMix(ch, inputVolDb_[ch], inputPan_[ch], inputMuted_[ch]);
                if (settings_ != nullptr) {
                    settings_->setInputMix(ch, inputVolDb_[ch], inputPan_[ch], inputMuted_[ch]);
                }
            }
            dirty_ = true;
        }
        if (pressed) {
            inputEditTarget_ = InputEditTarget::None;
            dirty_ = true;
        }
        return;
    }

    if (screen_ == Screen::Equalizer && eqInBandBox_ && eqEditTarget_ != EqEditTarget::None) {
        if (delta != 0) {
            switch (eqEditTarget_) {
                case EqEditTarget::Type: {
                    constexpr int32_t kTypeCount = static_cast<int32_t>(EqFilterType::Count);
                    int32_t next = (static_cast<int32_t>(eqType_[eqSelectedBand_]) + delta) % kTypeCount;
                    if (next < 0) next += kTypeCount;
                    eqType_[eqSelectedBand_]    = static_cast<EqFilterType>(next);
                    eqEnabled_[eqSelectedBand_] = true;
                    pushEqToAudioAndSettings();
                    break;
                }
                case EqEditTarget::Freq:
                    eqActiveParam_ = EqParam::Freq;
                    adjustActiveEqParam(delta, true);
                    break;
                case EqEditTarget::Gain:
                    eqActiveParam_ = EqParam::Gain;
                    adjustActiveEqParam(delta, true);
                    break;
                case EqEditTarget::Q:
                    eqActiveParam_ = EqParam::Q;
                    adjustActiveEqParam(delta, true);
                    break;
                case EqEditTarget::None:
                    break;
            }
            dirty_ = true;
        }
        if (pressed) {
            eqEditTarget_ = EqEditTarget::None;
            dirty_ = true;
        }
        return;
    }

    // 2. Level 2 Sub-Navigation inside a selected Mixer channel box
    if (screen_ == Screen::Inputs && inputBoxActive_ >= 0) {
        if (delta != 0) {
            inputSubFocus_ = static_cast<int8_t>((inputSubFocus_ + delta) % 4);
            if (inputSubFocus_ < 0) inputSubFocus_ += 4;
            dirty_ = true;
        }
        if (pressed) {
            const uint8_t ch = static_cast<uint8_t>(inputBoxActive_);
            switch (inputSubFocus_) {
                case 0: inputEditTarget_ = InputEditTarget::Volume; break;
                case 1: inputEditTarget_ = InputEditTarget::Pan;    break;
                case 2:
                    inputMuted_[ch] = !inputMuted_[ch];
                    audio_->setInputMix(ch, inputVolDb_[ch], inputPan_[ch], inputMuted_[ch]);
                    if (settings_ != nullptr) {
                        settings_->setInputMix(ch, inputVolDb_[ch], inputPan_[ch], inputMuted_[ch]);
                    }
                    break;
                default:
                    inputBoxActive_ = -1;
                    inputSubFocus_  = 0;
                    break;
            }
            dirty_ = true;
        }
        return;
    }

    // 3. Level 2 Sub-Navigation inside the selected EQ band parameter box
    if (screen_ == Screen::Equalizer && eqInBandBox_) {
        if (delta != 0) {
            eqSubFocus_ = static_cast<int8_t>((eqSubFocus_ + delta) % 5);
            if (eqSubFocus_ < 0) eqSubFocus_ += 5;
            if (eqSubFocus_ == 1)      eqActiveParam_ = EqParam::Freq;
            else if (eqSubFocus_ == 2) eqActiveParam_ = EqParam::Gain;
            else if (eqSubFocus_ == 3) eqActiveParam_ = EqParam::Q;
            dirty_ = true;
        }
        if (pressed) {
            switch (eqSubFocus_) {
                case 0: eqEditTarget_ = EqEditTarget::Type; break;
                case 1: eqActiveParam_ = EqParam::Freq; eqEditTarget_ = EqEditTarget::Freq; break;
                case 2: eqActiveParam_ = EqParam::Gain; eqEditTarget_ = EqEditTarget::Gain; break;
                case 3: eqActiveParam_ = EqParam::Q;    eqEditTarget_ = EqEditTarget::Q;    break;
                default:
                    eqInBandBox_ = false;
                    eqSubFocus_  = 0;
                    break;
            }
            dirty_ = true;
        }
        return;
    }

    // 4. Home screen: when Master Volume is actively selected (solid emerald), turn adjusts Master Volume
    if (screen_ == Screen::Home && homeVolSelected_) {
        if (delta != 0) {
            masterVolDb_ += static_cast<float>(delta);
            if (masterVolDb_ < VOLUME_MIN_DB) masterVolDb_ = VOLUME_MIN_DB;
            if (masterVolDb_ > VOLUME_MAX_DB) masterVolDb_ = VOLUME_MAX_DB;
            masterMuted_ = (masterVolDb_ <= VOLUME_MIN_DB);
            audio_->setMasterVolume(masterVolDb_, masterMuted_);
            if (settings_ != nullptr) settings_->setMasterVolume(masterVolDb_, masterMuted_);
            dirty_ = true;
        }
        if (pressed) {
            homeVolSelected_ = false;
            focusIdx_        = 7;  // Leave cursor on Volume slider (unselected)
            dirty_           = true;
        }
        return;
    }

    // 5. Level 1 Focus Navigation
    if (delta != 0) {
        const int8_t count = static_cast<int8_t>(focusCountForScreen(screen_));
        focusIdx_ = static_cast<int8_t>((focusIdx_ + delta) % count);
        if (focusIdx_ < 0) focusIdx_ += count;

        // Preview band params while scrolling across Band 1..10 at Level 1
        if (screen_ == Screen::Equalizer && focusIdx_ >= 3) {
            eqSelectedBand_ = static_cast<uint8_t>(focusIdx_ - 3);
        }
        dirty_ = true;
    }

    if (!pressed) return;

    // 6. Activate Level 1 Focused Item on Press
    switch (screen_) {
        case Screen::Home:
            switch (focusIdx_) {
                case 0: goToScreen(Screen::Inputs);    break;
                case 1: goToScreen(Screen::Equalizer); break;
                case 2: goToScreen(Screen::Spectrum);  break;
                case 3: goToScreen(Screen::Meters);    break;
                case 4: goToScreen(Screen::System);    break;
                case 5:
                    homeEqOverlay_ = !homeEqOverlay_;
                    dirty_ = true;
                    break;
                case 6:
                    masterMuted_ = !masterMuted_;
                    audio_->setMasterVolume(masterVolDb_, masterMuted_);
                    if (settings_ != nullptr) settings_->setMasterVolume(masterVolDb_, masterMuted_);
                    dirty_ = true;
                    break;
                default:
                    homeVolSelected_ = true;  // Press on Volume slider selects it
                    dirty_ = true;
                    break;
            }
            break;

        case Screen::Inputs:
            if (focusIdx_ == 0) {
                goToScreen(Screen::Home);
            } else {
                inputBoxActive_  = static_cast<int8_t>(focusIdx_ - 1);
                inputSubFocus_   = 0;  // Start on Volume inside box
                inputEditTarget_ = InputEditTarget::None;
                dirty_ = true;
            }
            break;

        case Screen::Equalizer:
            if (focusIdx_ == 0) {
                goToScreen(Screen::Home);
            } else if (focusIdx_ == 1) {
                toggleEqFftOverlay();
            } else if (focusIdx_ == 2) {
                eqBypassed_ = !eqBypassed_;
                pushEqToAudioAndSettings();
                dirty_ = true;
            } else {
                eqSelectedBand_ = static_cast<uint8_t>(focusIdx_ - 3);
                eqInBandBox_    = true;
                eqSubFocus_     = 0;  // Start on Filter Type inside band box
                eqEditTarget_   = EqEditTarget::None;
                dirty_ = true;
            }
            break;

        case Screen::Spectrum:
            if (focusIdx_ == 0) {
                goToScreen(Screen::Home);
            } else {
                setFftSourceIdx(static_cast<uint8_t>(focusIdx_ - 1));
            }
            break;

        case Screen::Meters:
            goToScreen(Screen::Home);
            break;

        case Screen::System:
            if (focusIdx_ == 0) {
                goToScreen(Screen::Home);
            } else if (focusIdx_ == 1) {
                sysEditTarget_ = SysEditTarget::Backlight;
                dirty_ = true;
            } else if (focusIdx_ == 2) {
                sysEditTarget_ = SysEditTarget::AmpOnDelay;
                dirty_ = true;
            } else if (focusIdx_ == 3) {
                sysEditTarget_ = SysEditTarget::AmpOffDelay;
                dirty_ = true;
            } else if (focusIdx_ == 4) {
                triggerAmpResetFeedback(millis());
            }
            break;
    }
}

void UiManager::handleTouch(uint32_t nowMs) {
    TOUCHINFO ti{};
    if (g_touch.getSamples(&ti) && ti.count > 0) {
        const int16_t tx = static_cast<int16_t>(ti.x[0]);
        const int16_t ty = static_cast<int16_t>(ti.y[0]);

        if (!touchWasDown_) {
            touchWasDown_ = true;
            if (!displayAwake_) {
                // First touch wakes display without accidentally activating a hidden control
                wakeDisplay(nowMs, "touch");
                touchWakeSwallow_ = true;
                return;
            }
            lastDisplayActivityMs_ = nowMs;
            touchWakeSwallow_      = false;
            if (static_cast<uint32_t>(nowMs - lastTouchUpMs_) >= 50u) {
                handleTap(tx, ty, false);
            }
        } else {
            lastDisplayActivityMs_ = nowMs;
            if (!touchWakeSwallow_) {
                handleTap(tx, ty, true);
            }
        }
    } else if (touchWasDown_) {
        touchWasDown_     = false;
        touchWakeSwallow_ = false;
        lastTouchUpMs_    = nowMs;
    }
}

void UiManager::handleTap(int16_t x, int16_t y, bool isDrag) {
    if (!isDrag && screen_ != Screen::Home && kBackBtnHitRect.contains(x, y)) {
        goToScreen(Screen::Home);
        return;
    }

    switch (screen_) {
        case Screen::Home: {
            // Right-edge vertical Master Volume fader (tap or drag)
            if (kHomeFaderTouchRect.contains(x, y)) {
                float norm = 1.0f - static_cast<float>(y - kHomeFaderY) / static_cast<float>(kHomeFaderH);
                if (norm < 0.0f) norm = 0.0f;
                if (norm > 1.0f) norm = 1.0f;
                masterVolDb_ = roundf((VOLUME_MIN_DB + norm * (VOLUME_MAX_DB - VOLUME_MIN_DB)) * 2.0f) * 0.5f;
                masterMuted_ = (masterVolDb_ <= VOLUME_MIN_DB);
                audio_->setMasterVolume(masterVolDb_, masterMuted_);
                if (settings_ != nullptr) settings_->setMasterVolume(masterVolDb_, masterMuted_);
                focusIdx_        = 7;
                homeVolSelected_ = false;
                dirty_ = true;
                return;
            }
            if (isDrag) return;

            if (x < 52 && y >= 19) {
                int16_t idx = (y - 19) / 44;
                if (idx > 4) idx = 4;
                if (idx == 0) goToScreen(Screen::Inputs);
                else if (idx == 1) goToScreen(Screen::Equalizer);
                else if (idx == 2) goToScreen(Screen::Spectrum);
                else if (idx == 3) goToScreen(Screen::Meters);
                else if (idx == 4) goToScreen(Screen::System);
                return;
            }

            if (kHomeMuteRect.contains(x, y)) {
                masterMuted_ = !masterMuted_;
                audio_->setMasterVolume(masterVolDb_, masterMuted_);
                if (settings_ != nullptr) settings_->setMasterVolume(masterVolDb_, masterMuted_);
                dirty_ = true;
                return;
            }
            if (kHomeMiniPlotRect.contains(x, y)) {
                homeEqOverlay_ = !homeEqOverlay_;
                dirty_ = true;
                return;
            }
            break;
        }

        case Screen::Inputs: {
            for (uint8_t i = 0; i < kInputCount; ++i) {
                const int16_t sx = static_cast<int16_t>(8 + i * 77);
                const Rect faderHit{static_cast<int16_t>(sx + 2), 71, 34, 87};
                if (faderHit.contains(x, y)) {
                    float norm = 1.0f - static_cast<float>(y - 75) / 79.0f;
                    if (norm < 0.0f) norm = 0.0f;
                    if (norm > 1.0f) norm = 1.0f;
                    inputVolDb_[i] = roundf((VOLUME_MIN_DB + norm * (VOLUME_MAX_DB - VOLUME_MIN_DB)) * 2.0f) * 0.5f;
                    inputMuted_[i] = (inputVolDb_[i] <= VOLUME_MIN_DB);
                    audio_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
                    if (settings_ != nullptr) {
                        settings_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
                    }
                    focusIdx_        = static_cast<int8_t>(i + 1);
                    inputBoxActive_  = static_cast<int8_t>(i);
                    inputSubFocus_   = 0;
                    inputEditTarget_ = InputEditTarget::None;
                    dirty_ = true;
                    return;
                }
                // Visual pan bar in drawPanControl(sx + 6, 172, 60, 24) has bx = sx + 11, bw = 50
                const Rect panHit{static_cast<int16_t>(sx + 2), 168, 68, 30};
                if (panHit.contains(x, y)) {
                    float norm = static_cast<float>(x - (sx + 11)) / 50.0f;
                    if (norm < 0.0f) norm = 0.0f;
                    if (norm > 1.0f) norm = 1.0f;
                    int32_t pan = static_cast<int32_t>(roundf((norm * 2.0f - 1.0f) * 100.0f));
                    if (pan > -8 && pan < 8) pan = 0;  // Soft center detent
                    inputPan_[i]     = static_cast<int8_t>(pan);
                    audio_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
                    if (settings_ != nullptr) {
                        settings_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
                    }
                    focusIdx_        = static_cast<int8_t>(i + 1);
                    inputBoxActive_  = static_cast<int8_t>(i);
                    inputSubFocus_   = 1;
                    inputEditTarget_ = InputEditTarget::None;
                    dirty_ = true;
                    return;
                }
                if (!isDrag) {
                    const Rect headerHit{sx, 42, 72, 29};
                    if (headerHit.contains(x, y)) {
                        focusIdx_ = static_cast<int8_t>(i + 1);
                        if (inputBoxActive_ == static_cast<int8_t>(i)) {
                            inputBoxActive_ = -1;
                        } else {
                            inputBoxActive_ = static_cast<int8_t>(i);
                            inputSubFocus_  = 0;
                        }
                        inputEditTarget_ = InputEditTarget::None;
                        dirty_ = true;
                        return;
                    }
                    const Rect muteHit{static_cast<int16_t>(sx + 2), 200, 68, 32};
                    if (muteHit.contains(x, y)) {
                        inputMuted_[i]   = !inputMuted_[i];
                        audio_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
                        if (settings_ != nullptr) {
                            settings_->setInputMix(i, inputVolDb_[i], inputPan_[i], inputMuted_[i]);
                        }
                        focusIdx_        = static_cast<int8_t>(i + 1);
                        inputBoxActive_  = static_cast<int8_t>(i);
                        inputSubFocus_   = 2;
                        inputEditTarget_ = InputEditTarget::None;
                        dirty_ = true;
                        return;
                    }
                }
            }
            break;
        }

        case Screen::Equalizer: {
            if (isDrag) return;
            eqEditTarget_ = EqEditTarget::None;

            if (kEqFftOverlayRect.contains(x, y)) {
                eqInBandBox_  = false;
                focusIdx_     = 1;
                toggleEqFftOverlay();
                return;
            }
            if (kEqBypassRect.contains(x, y)) {
                eqBypassed_  = !eqBypassed_;
                eqInBandBox_ = false;
                focusIdx_    = 2;
                pushEqToAudioAndSettings();
                dirty_ = true;
                return;
            }
            if (kEqBandDoneRect.contains(x, y) && eqInBandBox_) {
                eqInBandBox_ = false;
                focusIdx_    = static_cast<int8_t>(3 + eqSelectedBand_);
                dirty_ = true;
                return;
            }
            if (kEqTypeBtnHitRect.contains(x, y)) {
                const uint8_t next = static_cast<uint8_t>(
                    (static_cast<uint8_t>(eqType_[eqSelectedBand_]) + 1u) %
                    static_cast<uint8_t>(EqFilterType::Count));
                eqType_[eqSelectedBand_]    = static_cast<EqFilterType>(next);
                eqEnabled_[eqSelectedBand_] = true;
                pushEqToAudioAndSettings();
                eqInBandBox_ = true;
                eqSubFocus_  = 0;
                dirty_ = true;
                return;
            }
            if (kEqParamMinusRect.contains(x, y)) {
                adjustActiveEqParam(-1, false);
                dirty_ = true;
                return;
            }
            if (kEqParamPlusRect.contains(x, y)) {
                adjustActiveEqParam(1, false);
                dirty_ = true;
                return;
            }
            for (uint8_t p = 0; p < 3; ++p) {
                if (kEqParamTileHitRects[p].contains(x, y)) {
                    const EqEditTarget targets[3] = {
                        EqEditTarget::Freq, EqEditTarget::Gain, EqEditTarget::Q
                    };
                    eqActiveParam_ = static_cast<EqParam>(p);
                    eqInBandBox_   = true;
                    eqSubFocus_    = static_cast<int8_t>(1 + p);
                    eqEditTarget_  = targets[p];
                    dirty_         = true;
                    return;
                }
            }
            for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
                const Rect pill{static_cast<int16_t>(10 + i * 30), 140, 30, 35};
                if (pill.contains(x, y)) {
                    eqSelectedBand_ = i;
                    eqInBandBox_    = false;
                    focusIdx_       = static_cast<int8_t>(3 + i);
                    dirty_          = true;
                    return;
                }
            }
            break;
        }

        case Screen::Spectrum: {
            if (isDrag) return;
            for (uint8_t i = 0; i < 5; ++i) {
                const Rect pill{static_cast<int16_t>(6 + i * 61), 41, 61, 28};
                if (pill.contains(x, y)) {
                    focusIdx_ = static_cast<int8_t>(1 + i);
                    setFftSourceIdx(i);
                    return;
                }
            }
            break;
        }

        case Screen::System: {
            if (kSysBlSliderRect.contains(x, y)) {
                float norm = static_cast<float>(x - 16) / 288.0f;
                if (norm < 0.0f) norm = 0.0f;
                if (norm > 1.0f) norm = 1.0f;
                uint8_t pct = static_cast<uint8_t>(norm * 100.0f + 0.5f);
                if (pct < 5u) pct = 5u;
                setBacklightPercent(pct);
                focusIdx_      = 1;
                sysEditTarget_ = SysEditTarget::None;
                dirty_         = true;
                return;
            }
            if (isDrag) return;

            if (kSysAmpOnMinusRect.contains(x, y)) {
                focusIdx_      = 2;
                sysEditTarget_ = SysEditTarget::None;
                stepAmpOnDelay(-1);
                return;
            }
            if (kSysAmpOnPlusRect.contains(x, y)) {
                focusIdx_      = 2;
                sysEditTarget_ = SysEditTarget::None;
                stepAmpOnDelay(1);
                return;
            }
            if (kSysAmpOnCardRect.contains(x, y)) {
                focusIdx_      = 2;
                sysEditTarget_ = (sysEditTarget_ == SysEditTarget::AmpOnDelay)
                                     ? SysEditTarget::None
                                     : SysEditTarget::AmpOnDelay;
                dirty_         = true;
                return;
            }

            if (kSysAmpOffMinusRect.contains(x, y)) {
                focusIdx_      = 3;
                sysEditTarget_ = SysEditTarget::None;
                stepAmpOffDelay(-1);
                return;
            }
            if (kSysAmpOffPlusRect.contains(x, y)) {
                focusIdx_      = 3;
                sysEditTarget_ = SysEditTarget::None;
                stepAmpOffDelay(1);
                return;
            }
            if (kSysAmpOffCardRect.contains(x, y)) {
                focusIdx_      = 3;
                sysEditTarget_ = (sysEditTarget_ == SysEditTarget::AmpOffDelay)
                                     ? SysEditTarget::None
                                     : SysEditTarget::AmpOffDelay;
                dirty_         = true;
                return;
            }

            if (kSysAmpResetHitRect.contains(x, y)) {
                focusIdx_      = 4;
                sysEditTarget_ = SysEditTarget::None;
                triggerAmpResetFeedback(millis());
                return;
            }
            break;
        }

        case Screen::Meters:
            break;
    }
}

void UiManager::drawStatusPill(int16_t x, int16_t y, int16_t w, int16_t h,
                               const char* text, uint16_t bg, uint16_t fg, uint16_t border) {
    g_sprite.fillRoundRect(x, y, w, h, 3, bg);
    if (border != bg) {
        g_sprite.drawRoundRect(x, y, w, h, 3, border);
    }
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(fg, bg);
    g_sprite.drawString(text, x + w / 2, y + h / 2, 1);
}

void UiManager::drawHwStatusBadges(int16_t rightX, int16_t y) {
    const BoardStatus st = hw_->status();

    // 1. CODEC OKAY / CODEC ERR! (rightmost, w=67)
    const int16_t dacX = static_cast<int16_t>(rightX - 67);
    drawStatusPill(dacX, y, 67, 14,
                   st.codecError ? "CODEC ERR!" : "CODEC OKAY",
                   st.codecError ? COL_RED : COL_CARD,
                   st.codecError ? COL_TEXT : COL_EMERALD,
                   st.codecError ? COL_RED : COL_BORDER);

    // 2. AMP OKAY / AMP CLIP/OTW! (w=85)
    const int16_t clipX = static_cast<int16_t>(dacX - 88);
    drawStatusPill(clipX, y, 85, 14,
                   st.ampClipOtw ? "AMP CLIP/OTW!" : "AMP OKAY",
                   st.ampClipOtw ? COL_AMBER : COL_CARD,
                   st.ampClipOtw ? COL_DARK_TEXT : COL_EMERALD,
                   st.ampClipOtw ? COL_AMBER : COL_BORDER);

    // 3. AMP ON / AMP OFF / AMP FAULT! (w=68)
    //    - Faulted:       "AMP FAULT!" solid red fill, light text
    //    - In reset:      "AMP OFF"    dark card bg, emerald text, border
    //    - Not in reset:  "AMP ON"     solid emerald fill, dark text
    const int16_t ampX = static_cast<int16_t>(clipX - 71);
    if (st.ampFault) {
        drawStatusPill(ampX, y, 68, 14, "AMP FAULT!", COL_RED, COL_TEXT, COL_RED);
    } else if (st.ampInReset) {
        drawStatusPill(ampX, y, 68, 14, "AMP OFF", COL_CARD, COL_EMERALD, COL_BORDER);
    } else {
        drawStatusPill(ampX, y, 68, 14, "AMP ON", COL_EMERALD, COL_DARK_TEXT, COL_EMERALD);
    }
}

void UiManager::drawSubHeader(const char* title, bool backFocused, bool showDefaultBadges) {
    // Row 1 (y=0..18): Consistent top hardware status strip across every page
    g_sprite.fillRect(0, 0, LCD_WIDTH, 38, COL_HEADER);
    // Keep header label within the 82 px left zone (x=6..88, before AMP ON badge at x=91)
    char hdrName[14];
    std::strncpy(hdrName, deviceName_, 13u);
    hdrName[13] = '\0';
    g_sprite.setTextDatum(ML_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_HEADER);
    g_sprite.drawString(hdrName, 6, 9, 1);
    if (showDefaultBadges) {
        drawHwStatusBadges(317, 2);
    }
    g_sprite.drawFastHLine(0, 18, LCD_WIDTH, COL_TRACK);

    // Row 2 (y=19..38): < Back button + Full Page Title
    g_sprite.fillRoundRect(kBackBtnRect.x, kBackBtnRect.y, kBackBtnRect.w, kBackBtnRect.h, 4, COL_CARD);
    g_sprite.drawRoundRect(kBackBtnRect.x, kBackBtnRect.y, kBackBtnRect.w, kBackBtnRect.h, 4,
                           backFocused ? COL_EMERALD : COL_BORDER);
    if (backFocused) {
        g_sprite.drawRoundRect(kBackBtnRect.x + 1, kBackBtnRect.y + 1,
                               kBackBtnRect.w - 2, kBackBtnRect.h - 2, 3, COL_EMERALD);
    }
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(backFocused ? COL_EMERALD : COL_TEXT, COL_CARD);
    g_sprite.drawString("< Back", kBackBtnRect.x + kBackBtnRect.w / 2,
                        kBackBtnRect.y + kBackBtnRect.h / 2, 1);

    g_sprite.setTextDatum(ML_DATUM);
    g_sprite.setTextColor(COL_TEXT, COL_HEADER);
    g_sprite.drawString(title, 58, 28, 2);
    g_sprite.drawFastHLine(0, 38, LCD_WIDTH, COL_BORDER);
}

void UiManager::drawSidebarIcon(uint8_t idx, int16_t cx, int16_t cy, uint16_t col, uint16_t accentBg) {
    switch (idx) {
        case 0:  // MIX: 3 bold vertical faders
            g_sprite.fillRect(cx - 10, cy - 8, 2, 16, col);
            g_sprite.fillRect(cx - 12, cy - 4, 6, 4, col);
            g_sprite.fillRect(cx - 1,  cy - 8, 2, 16, col);
            g_sprite.fillRect(cx - 3,  cy + 1, 6, 4, col);
            g_sprite.fillRect(cx + 8,  cy - 8, 2, 16, col);
            g_sprite.fillRect(cx + 6,  cy - 6, 6, 4, col);
            break;
        case 1:  // EQ: bold bell curve
            g_sprite.drawFastHLine(cx - 12, cy + 4, 25, accentBg);
            g_sprite.drawLine(cx - 12, cy + 4, cx - 4, cy - 6, col);
            g_sprite.drawLine(cx - 12, cy + 5, cx - 4, cy - 5, col);
            g_sprite.drawLine(cx - 4,  cy - 6, cx + 4, cy + 6, col);
            g_sprite.drawLine(cx - 4,  cy - 5, cx + 4, cy + 7, col);
            g_sprite.drawLine(cx + 4,  cy + 6, cx + 12, cy - 3, col);
            g_sprite.drawLine(cx + 4,  cy + 7, cx + 12, cy - 2, col);
            g_sprite.fillCircle(cx - 4, cy - 5, 3, col);
            break;
        case 2:  // FFT: 4 bold spectrum bars
            g_sprite.fillRect(cx - 11, cy - 1, 4, 9,  col);
            g_sprite.fillRect(cx - 5,  cy - 8, 4, 16, col);
            g_sprite.fillRect(cx + 1,  cy - 4, 4, 12, col);
            g_sprite.fillRect(cx + 7,  cy + 1, 4, 7,  col);
            break;
        case 3:  // MTR: dual larger vertical VU bars
            g_sprite.drawRect(cx - 9, cy - 8, 7, 16, accentBg);
            g_sprite.fillRect(cx - 7, cy - 3, 3, 10, col);
            g_sprite.drawRect(cx + 2, cy - 8, 7, 16, accentBg);
            g_sprite.fillRect(cx + 4, cy - 6, 3, 13, col);
            break;
        case 4:  // SYS: bold gear icon
            g_sprite.drawCircle(cx, cy, 5, col);
            g_sprite.drawCircle(cx, cy, 6, col);
            g_sprite.fillCircle(cx, cy, 2, col);
            g_sprite.fillRect(cx - 1, cy - 9, 3, 4, col);
            g_sprite.fillRect(cx - 1, cy + 6, 3, 4, col);
            g_sprite.fillRect(cx - 9, cy - 1, 4, 3, col);
            g_sprite.fillRect(cx + 6, cy - 1, 4, 3, col);
            break;
    }
}

void UiManager::drawVerticalMeter(int16_t x, int16_t y, int16_t w, int16_t h,
                                  float levelDb, float peakDb, uint16_t trackCol) {
    g_sprite.fillRoundRect(x, y, w, h, 2, trackCol);

    const float norm = dbToNorm01(levelDb);
    const int16_t segPitch  = (h < 50) ? 3 : 4;
    const int16_t segH      = (h < 50) ? 2 : 3;
    const int16_t totalSegs = (h - 2) / segPitch;
    if (totalSegs <= 0) return;

    const int16_t litSegs = static_cast<int16_t>(norm * static_cast<float>(totalSegs) + 0.5f);
    for (int16_t i = 0; i < litSegs; ++i) {
        const float frac = static_cast<float>(i) / static_cast<float>(totalSegs);
        uint16_t col = COL_EMERALD;
        if (frac >= 0.92f)      col = COL_RED;
        else if (frac >= 0.78f) col = COL_AMBER;

        const int16_t sy = static_cast<int16_t>(y + h - 1 - (i + 1) * segPitch);
        if (sy >= y + 1) {
            g_sprite.fillRect(x + 1, sy, w - 2, segH, col);
        }
    }

    const float peakNorm = dbToNorm01(peakDb);
    if (peakNorm > 0.02f) {
        int16_t py = static_cast<int16_t>(y + h - peakNorm * static_cast<float>(h));
        if (py < y) py = y;
        if (py > y + h - 2) py = y + h - 2;
        g_sprite.fillRect(x, py, w, 2, COL_TEXT);
    }
}

void UiManager::drawVerticalFader(int16_t x, int16_t y, int16_t trackW, int16_t h,
                                  float norm01, uint16_t fillCol, bool focused, bool editing) {
    if (norm01 < 0.0f) norm01 = 0.0f;
    if (norm01 > 1.0f) norm01 = 1.0f;

    // Unselected focus -> emerald outline box; selected/editing -> solid emerald fill
    if (editing) {
        g_sprite.fillRoundRect(x - 7, y - 3, trackW + 14, h + 6, 4, COL_EMERALD);
    } else if (focused) {
        g_sprite.drawRoundRect(x - 7, y - 3, trackW + 14, h + 6, 4, COL_EMERALD);
    }

    for (int i = 0; i <= 8; ++i) {
        const int16_t ty = static_cast<int16_t>(y + (h * i) / 8);
        const bool major = (i % 2 == 0);
        const uint16_t tickCol = editing ? COL_DARK_TEXT : (major ? COL_BORDER : COL_TRACK);
        g_sprite.drawFastHLine(x - 5, ty, major ? 4 : 2, tickCol);
    }

    const uint16_t trackBg = editing ? COL_BG : COL_TRACK;
    g_sprite.fillRoundRect(x, y, trackW, h, 3, trackBg);
    const int16_t fillH = static_cast<int16_t>(norm01 * static_cast<float>(h));
    if (fillH > 3) {
        g_sprite.fillRoundRect(x + 1, y + h - fillH, trackW - 2, fillH, 2,
                               editing ? COL_TEXT : fillCol);
    }

    int16_t ky = static_cast<int16_t>(y + h - fillH);
    if (ky < y + 5) ky = y + 5;
    if (ky > y + h - 5) ky = y + h - 5;
    g_sprite.fillRoundRect(x - 5, ky - 5, trackW + 10, 10, 3, COL_TEXT);
    g_sprite.drawRoundRect(x - 5, ky - 5, trackW + 10, 10, 3, COL_BG);
    g_sprite.drawFastHLine(x - 2, ky, trackW + 4, COL_BG);
}

void UiManager::drawPanControl(int16_t x, int16_t y, int16_t w, int16_t h,
                               int8_t panPct, bool focused, bool editing) {
    // Unselected focus -> emerald outline; selected/editing -> solid emerald fill
    const uint16_t bg  = editing ? COL_EMERALD : COL_TRACK;
    const uint16_t fg  = editing ? COL_DARK_TEXT : COL_TEXT;
    const uint16_t sub = editing ? COL_DARK_TEXT : (focused ? COL_EMERALD : COL_MUTED);
    g_sprite.fillRoundRect(x, y, w, h, 4, bg);
    if (!editing) {
        g_sprite.drawRoundRect(x, y, w, h, 4, focused ? COL_EMERALD : COL_BORDER);
    }

    char panStr[8];
    formatPan(panPct, panStr, sizeof(panStr));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(sub, bg);
    g_sprite.drawString("PAN", x + 4, y + 3, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(fg, bg);
    g_sprite.drawString(panStr, x + w - 4, y + 3, 1);

    const int16_t bx = static_cast<int16_t>(x + 5);
    const int16_t bw = static_cast<int16_t>(w - 10);
    const int16_t by = static_cast<int16_t>(y + 15);
    const int16_t midX = static_cast<int16_t>(bx + bw / 2);

    g_sprite.fillRoundRect(bx, by, bw, 5, 2, COL_BG);
    g_sprite.drawFastVLine(midX, by - 1, 7, sub);

    const float norm = (static_cast<float>(panPct) + 100.0f) / 200.0f;
    const int16_t kx = static_cast<int16_t>(bx + norm * static_cast<float>(bw));
    if (kx != midX) {
        const int16_t fx = (kx < midX) ? kx : midX;
        const int16_t fw = abs(kx - midX);
        g_sprite.fillRect(fx, by + 1, fw, 3, editing ? COL_TEXT : COL_CYAN);
    }
    g_sprite.fillRect(kx - 1, by - 1, 3, 7, COL_TEXT);
}

void UiManager::drawHorizontalSlider(int16_t x, int16_t y, int16_t w, int16_t h,
                                     float norm01, uint16_t fillCol, bool /*focused*/, bool editing) {
    if (norm01 < 0.0f) norm01 = 0.0f;
    if (norm01 > 1.0f) norm01 = 1.0f;

    const uint16_t trackBg = editing ? COL_BG : COL_TRACK;
    g_sprite.fillRoundRect(x, y, w, h, 4, trackBg);
    const int16_t fillW = static_cast<int16_t>(norm01 * static_cast<float>(w));
    if (fillW > 4) {
        g_sprite.fillRoundRect(x, y, fillW, h, 4, fillCol);
    }
    if (!editing) {
        g_sprite.drawRoundRect(x, y, w, h, 4, COL_BORDER);
    }

    int16_t knobX = static_cast<int16_t>(x + fillW);
    if (knobX < x + 5) knobX = x + 5;
    if (knobX > x + w - 5) knobX = x + w - 5;
    g_sprite.fillRoundRect(knobX - 4, y - 2, 8, h + 4, 3, COL_TEXT);
}

float UiManager::evalEqPreviewDb(float xNorm01) const {
    if (eqBypassed_ || audio_ == nullptr) return 0.0f;
    constexpr float kLogRange = 3.0f;  // log10(20000 / 20)
    const float f = 20.0f * powf(10.0f, xNorm01 * kLogRange);
    float db = audio_->evalEqResponseDb(f);
    if (db < EQ_GAIN_MIN_DB) db = EQ_GAIN_MIN_DB;
    if (db > EQ_GAIN_MAX_DB) db = EQ_GAIN_MAX_DB;
    return db;
}

float UiManager::maxEqPreviewBoostDb() const {
    if (eqBypassed_ || audio_ == nullptr) return 0.0f;
    return audio_->eqPeakBoostDb();
}

void UiManager::drawEqCurvePlot(int16_t gx, int16_t gy, int16_t gw, int16_t gh,
                                bool showDots, bool overlayOnly) {
    const int16_t zeroY = static_cast<int16_t>(gy + gh / 2);

    if (!overlayOnly) {
        for (int r = 1; r <= 3; ++r) {
            g_sprite.drawFastHLine(gx, static_cast<int16_t>(gy + (gh * r) / 4), gw, COL_TRACK);
        }
        for (int c = 1; c <= 4; ++c) {
            g_sprite.drawFastVLine(static_cast<int16_t>(gx + (gw * c) / 5), gy, gh, COL_TRACK);
        }
    }
    g_sprite.drawFastHLine(gx, zeroY, gw, COL_BORDER);

    // Snapshot published Cytomic TPT SVF stage coefficients once per plot redraw (tear-free & fast)
    EqStageCoeffs stages[EQ_BAND_COUNT]{};
    bool  snapBypassed = eqBypassed_;
    float snapBoostDb  = 0.0f;
    if (audio_ != nullptr) {
        audio_->copyEqStages(stages, snapBypassed, snapBoostDb);
    }

    auto evalSnapDb = [&](float xNorm01) -> float {
        if (eqBypassed_ || snapBypassed || audio_ == nullptr) return 0.0f;
        constexpr float kLogRange = 3.0f;
        const float f = 20.0f * powf(10.0f, xNorm01 * kLogRange);
        float db = eq_math::evaluateCombinedResponseDb(stages, static_cast<double>(AUDIO_SAMPLE_RATE), f);
        if (db < EQ_GAIN_MIN_DB) db = EQ_GAIN_MIN_DB;
        if (db > EQ_GAIN_MAX_DB) db = EQ_GAIN_MAX_DB;
        return db;
    };

    const uint16_t curveCol = eqBypassed_ ? COL_MUTED : COL_EMERALD;
    int16_t prevX = gx;
    int16_t prevY = zeroY;

    for (int16_t dx = 0; dx <= gw; dx += 2) {
        const float xNorm = static_cast<float>(dx) / static_cast<float>(gw);
        const float db = evalSnapDb(xNorm);
        const int16_t cy = static_cast<int16_t>(zeroY - (db / EQ_GAIN_MAX_DB) * (static_cast<float>(gh) * 0.44f));
        const int16_t cx = static_cast<int16_t>(gx + dx);

        if (!overlayOnly && !eqBypassed_ && abs(cy - zeroY) > 1) {
            const int16_t topY = (cy < zeroY) ? cy : zeroY;
            const int16_t span = abs(cy - zeroY);
            g_sprite.drawFastVLine(cx, topY, span, COL_EMERALD_DIM);
        }
        if (dx > 0) {
            g_sprite.drawLine(prevX, prevY, cx, cy, curveCol);
            g_sprite.drawLine(prevX, prevY + 1, cx, cy + 1, curveCol);
        }
        prevX = cx;
        prevY = cy;
    }

    if (showDots) {
        constexpr float kLogRange = 3.0f;
        const bool bandActive = eqInBandBox_ || (focusIdx_ >= 3);
        for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
            const float xNorm = log10f(eqFreqHz_[i] / 20.0f) / kLogRange;
            const int16_t bx = static_cast<int16_t>(gx + xNorm * static_cast<float>(gw));
            const float db = evalSnapDb(xNorm);
            const int16_t by = static_cast<int16_t>(zeroY - (db / EQ_GAIN_MAX_DB) * (static_cast<float>(gh) * 0.44f));
            const bool sel = bandActive && (i == eqSelectedBand_);
            const bool active = !eqBypassed_ && eqEnabled_[i] &&
                (fabsf(eqGainDb_[i]) > 0.05f ||
                 eqType_[i] == EqFilterType::LowPass ||
                 eqType_[i] == EqFilterType::HighPass ||
                 eqType_[i] == EqFilterType::Notch ||
                 eqType_[i] == EqFilterType::AllPass);
            if (sel) {
                g_sprite.fillCircle(bx, by, 4, COL_TEXT);
                g_sprite.drawCircle(bx, by, 4, COL_EMERALD);
            } else {
                g_sprite.fillCircle(bx, by, 2, active ? COL_EMERALD : COL_MUTED);
            }
        }
    }
}

void UiManager::drawSparklineGraph(int16_t x, int16_t y, int16_t w, int16_t h,
                                   const uint8_t* primary, uint16_t priCol, uint16_t priFill,
                                   const uint8_t* secondary, uint16_t secCol) {
    g_sprite.fillRoundRect(x, y, w, h, 3, COL_BG);
    g_sprite.drawRoundRect(x, y, w, h, 3, COL_BORDER);

    for (int r = 1; r <= 3; ++r) {
        g_sprite.drawFastHLine(x + 1, static_cast<int16_t>(y + (h * r) / 4), w - 2, COL_TRACK);
    }

    if (sysHistCount_ < 2) return;

    const int16_t innerW = static_cast<int16_t>(w - 4);
    const int16_t innerH = static_cast<int16_t>(h - 4);
    const int16_t baseY  = static_cast<int16_t>(y + h - 2);

    auto sampleAt = [&](const uint8_t* ring, uint8_t ageIdx) -> uint8_t {
        const uint8_t start = static_cast<uint8_t>((sysHistHead_ + kSysHistLen - sysHistCount_) % kSysHistLen);
        return ring[(start + ageIdx) % kSysHistLen];
    };

    auto plotSeries = [&](const uint8_t* ring, uint16_t lineCol, uint16_t fillCol) {
        int16_t prevX = 0;
        int16_t prevY = baseY;
        for (uint8_t i = 0; i < sysHistCount_; ++i) {
            const uint8_t slot = static_cast<uint8_t>((kSysHistLen - sysHistCount_) + i);
            const int16_t px = static_cast<int16_t>(x + 2 + (static_cast<int32_t>(slot) * innerW) / (kSysHistLen - 1));
            uint8_t val = sampleAt(ring, i);
            if (val > 100u) val = 100u;
            const int16_t py = static_cast<int16_t>(baseY - (static_cast<int32_t>(val) * innerH) / 100);

            if (fillCol != 0u && py < baseY) {
                g_sprite.drawFastVLine(px, py + 1, baseY - py, fillCol);
            }
            if (i > 0) {
                g_sprite.drawLine(prevX, prevY, px, py, lineCol);
            } else {
                g_sprite.drawPixel(px, py, lineCol);
            }
            prevX = px;
            prevY = py;
        }
    };

    plotSeries(primary, priCol, priFill);
    if (secondary != nullptr) {
        plotSeries(secondary, secCol, 0u);
    }
}

void UiManager::drawFftBars(int16_t gx, int16_t gy, int16_t gw, int16_t gh,
                            uint16_t barCol, uint16_t peakCol, bool drawPeak, float heightScale) {
    const float bw = static_cast<float>(gw) / static_cast<float>(FFT_LOG_BINS);
    const int16_t barW = static_cast<int16_t>(fmaxf(2.0f, bw - 1.0f));

    for (uint8_t b = 0; b < FFT_LOG_BINS; ++b) {
        const int16_t bx = static_cast<int16_t>(gx + static_cast<int16_t>(b * bw));
        const int16_t bh = static_cast<int16_t>(lroundf(fftDbToNorm01(fftDispDb_[b]) * static_cast<float>(gh) * heightScale));
        if (bh > 0) {
            const int16_t by = static_cast<int16_t>(gy + gh - bh);
            g_sprite.fillRect(bx, by, barW, bh, barCol);
        }
        if (drawPeak) {
            const int16_t ph = static_cast<int16_t>(lroundf(fftDbToNorm01(fftPeakDb_[b]) * static_cast<float>(gh) * heightScale));
            if (ph > 0) {
                int16_t py = static_cast<int16_t>(gy + gh - ph - 1);
                if (py < gy) py = gy;
                g_sprite.fillRect(bx, py, barW, 2, peakCol);
            }
        }
    }
}

void UiManager::drawHomeFftPlot() {
    constexpr int16_t kGx = 62;
    constexpr int16_t kGy = 119;
    constexpr int16_t kGw = 166;
    constexpr int16_t kGh = 97;
    constexpr float kHomeGridHz[5] = {100.0f, 300.0f, 1000.0f, 3000.0f, 10000.0f};

    g_sprite.fillRect(kGx, kGy, kGw, kGh, COL_CARD);

    for (int r = 1; r <= 3; ++r) {
        g_sprite.drawFastHLine(kGx, static_cast<int16_t>(kGy + (kGh * r) / 4), kGw, COL_TRACK);
    }
    for (int c = 0; c < 5; ++c) {
        const float norm = log10f(kHomeGridHz[c] / 20.0f) / 3.0f;
        const int16_t gxLine = static_cast<int16_t>(kGx + lroundf(norm * static_cast<float>(kGw)));
        g_sprite.drawFastVLine(gxLine, kGy, kGh, COL_TRACK);
    }
    g_sprite.drawFastHLine(kGx, kGy + kGh - 1, kGw, COL_CYAN_DIM);

    drawFftBars(kGx, kGy, kGw, kGh, COL_CYAN_BAR, COL_EMERALD, true, 1.0f);

    if (homeEqOverlay_) {
        drawEqCurvePlot(kGx, kGy, kGw, kGh, false, true);
    }
}

void UiManager::drawSpectrumFftPlot() {
    constexpr int16_t kGx = 14;
    constexpr int16_t kGy = 76;
    constexpr int16_t kGw = 292;
    constexpr int16_t kGh = 140;
    constexpr float kTickHz[10] = {
        20.0f, 50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f, 20000.0f
    };

    g_sprite.fillRect(kGx, kGy, kGw, kGh, COL_CARD);

    for (int row = 1; row <= 4; ++row) {
        g_sprite.drawFastHLine(kGx, static_cast<int16_t>(kGy + (kGh * row) / 5), kGw, COL_TRACK);
    }
    for (int i = 1; i <= 8; ++i) {
        const float norm = log10f(kTickHz[i] / 20.0f) / 3.0f;
        const int16_t gxLine = static_cast<int16_t>(kGx + lroundf(norm * static_cast<float>(kGw)));
        g_sprite.drawFastVLine(gxLine, kGy, kGh, COL_TRACK);
    }
    g_sprite.drawFastHLine(kGx, kGy + kGh - 1, kGw, COL_CYAN_DIM);

    drawFftBars(kGx, kGy, kGw, kGh, COL_CYAN_BAR, COL_TEXT, true, 1.0f);
}

void UiManager::drawEqualizerPlotBox() {
    constexpr int16_t kGx = 14;
    constexpr int16_t kGy = 48;
    constexpr int16_t kGw = 292;
    constexpr int16_t kGh = 82;

    const bool fftFocused    = !eqInBandBox_ && (focusIdx_ == 1);
    const bool bypassFocused = !eqInBandBox_ && (focusIdx_ == 2);

    g_sprite.fillRect(10, 44, 300, 92, COL_CARD);

    for (int r = 1; r <= 3; ++r) {
        g_sprite.drawFastHLine(kGx, static_cast<int16_t>(kGy + (kGh * r) / 4), kGw, COL_TRACK);
    }
    for (int c = 1; c <= 4; ++c) {
        g_sprite.drawFastVLine(static_cast<int16_t>(kGx + (kGw * c) / 5), kGy, kGh, COL_TRACK);
    }

    if (eqFftOverlay_) {
        drawFftBars(kGx, kGy, kGw, kGh, COL_CYAN_DIM, COL_CYAN_DIM, false, 0.88f);
    }

    drawEqCurvePlot(kGx, kGy, kGw, kGh, true, true);

    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.drawString("+18 dB", 16, 49, 1);
    g_sprite.drawString("-18 dB", 16, 126, 1);

    // FFT ON/OFF & EQ ON/OFF buttons inside top-right of EQ preview box
    drawStatusPill(200, 45, 52, 15,
                   eqFftOverlay_ ? "FFT ON" : "FFT OFF",
                   COL_BG,
                   eqFftOverlay_ ? COL_BLUE : COL_TEXT,
                   fftFocused ? COL_EMERALD : COL_BORDER);
    if (fftFocused) {
        g_sprite.drawRoundRect(201, 46, 50, 13, 2, COL_EMERALD);
    }

    drawStatusPill(256, 45, 52, 15,
                   eqBypassed_ ? "EQ OFF" : "EQ ON",
                   COL_BG,
                   eqBypassed_ ? COL_TEXT : COL_ORANGE,
                   bypassFocused ? COL_EMERALD : COL_BORDER);
    if (bypassFocused) {
        g_sprite.drawRoundRect(257, 46, 50, 13, 2, COL_EMERALD);
    }

    const float preGainDb = maxEqPreviewBoostDb();
    char preBuf[28];
    snprintf(preBuf, sizeof(preBuf), "PRE-GAIN: -%.1f dB", preGainDb);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(preGainDb > 0.1f ? COL_AMBER : COL_MUTED, COL_CARD);
    g_sprite.drawString(preBuf, 306, 126, 1);
}

void UiManager::drawHomeScreen() {
    // 1. Full-width Top Header Strip (y=0..18 — identical to subpage Row 1)
    g_sprite.fillRect(0, 0, LCD_WIDTH, 19, COL_HEADER);
    // Keep header label within the 82 px left zone (x=6..88, before AMP ON badge at x=91)
    char hdrName[14];
    std::strncpy(hdrName, deviceName_, 13u);
    hdrName[13] = '\0';
    g_sprite.setTextDatum(ML_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_HEADER);
    g_sprite.drawString(hdrName, 6, 9, 1);
    drawHwStatusBadges(317, 2);
    g_sprite.drawFastHLine(0, 18, LCD_WIDTH, COL_BORDER);

    // 2. Left 50 px Menu Sidebar (HOME ONLY, below top strip — emerald border around unselected focused item)
    g_sprite.fillRect(0, 19, 50, LCD_HEIGHT - 19, COL_HEADER);
    g_sprite.drawFastVLine(50, 19, LCD_HEIGHT - 19, COL_BORDER);

    for (uint8_t i = 0; i < 5; ++i) {
        const int16_t y = static_cast<int16_t>(21 + i * 44);
        const bool focused = !homeVolSelected_ && (focusIdx_ == static_cast<int8_t>(i));
        if (focused) {
            g_sprite.fillRoundRect(3, y, 44, 41, 5, COL_CARD);
            g_sprite.drawRoundRect(3, y, 44, 41, 5, COL_EMERALD);
            g_sprite.drawRoundRect(4, y + 1, 42, 39, 4, COL_EMERALD);
        }
        drawSidebarIcon(i, 25, static_cast<int16_t>(y + 13),
                        focused ? COL_EMERALD : COL_TEXT,
                        COL_BORDER);
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(focused ? COL_EMERALD : COL_MUTED, focused ? COL_CARD : COL_HEADER);
        g_sprite.drawString(kSidebarLabels[i], 25, static_cast<int16_t>(y + 32), 2);
    }

    const bool volSelected    = homeVolSelected_;
    const bool plotFocused    = !homeVolSelected_ && (focusIdx_ == 5);
    const bool muteFocused    = !homeVolSelected_ && (focusIdx_ == 6);
    const bool volFocused     = !homeVolSelected_ && (focusIdx_ == 7);

    // 3. Center-Top Card: Compact 4-Input Vertical Meters Box (passive live monitor)
    g_sprite.fillRoundRect(56, 24, 178, 70, 6, COL_CARD);
    g_sprite.drawRoundRect(56, 24, 178, 70, 6, COL_BORDER);

    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.drawString("INPUT METERS", 63, 29, 1);

    const BoardStatus st = hw_->status();
    for (uint8_t i = 0; i < kInputCount; ++i) {
        const int16_t gx = static_cast<int16_t>(65 + i * 42);
        const bool active = !inputMuted_[i] && isInputSourceLive(i, st);
        const float lvlL  = active ? liveInLeftDb_[i]  : kMeterFloorDb;
        const float lvlR  = active ? liveInRightDb_[i] : kMeterFloorDb;
        const float pkL   = active ? peakInLeftDb_[i]  : kMeterFloorDb;
        const float pkR   = active ? peakInRightDb_[i] : kMeterFloorDb;

        drawVerticalMeter(gx,      41, 10, 38, lvlL, pkL, COL_TRACK);
        drawVerticalMeter(gx + 12, 41, 10, 38, lvlR, pkR, COL_TRACK);

        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(active ? COL_TEXT : COL_MUTED, COL_CARD);
        g_sprite.drawString(kInputShortNames[i], gx + 11, 86, 1);
    }

    // 4. Center-Bottom Card: Live Mini FFT with tap-to-toggle EQ Curve Overlay
    g_sprite.fillRoundRect(56, 100, 178, 134, 6, COL_CARD);
    g_sprite.drawRoundRect(56, 100, 178, 134, 6, plotFocused ? COL_EMERALD : COL_BORDER);
    if (plotFocused) {
        g_sprite.drawRoundRect(57, 101, 176, 132, 5, COL_EMERALD);
    }

    char specTitle[20];
    snprintf(specTitle, sizeof(specTitle), "SPECTRUM %s", kFftSourceLabels[fftSourceIdx_]);
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(plotFocused ? COL_EMERALD : COL_MUTED, COL_CARD);
    g_sprite.drawString(specTitle, 63, 106, 1);

    drawHomeFftPlot();

    // Log-spaced frequency axis: 20, 100, 300, 1k, 3k, 10k, 20k (nudged slightly near 10k/20k for clean spacing)
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.drawString("20", 60, 222, 1);
    g_sprite.setTextDatum(TC_DATUM);
    g_sprite.drawString("100", 101, 222, 1);
    g_sprite.drawString("300", 127, 222, 1);
    g_sprite.drawString("1k",  156, 222, 1);
    g_sprite.drawString("3k",  179, 222, 1);
    g_sprite.drawString("10k", 202, 222, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.drawString("20k", 231, 222, 1);

    // 5. Right Column: Output L/R Vertical VU Meters (left) + Vertical Master Fader (right) + MUTE
    g_sprite.fillRoundRect(240, 24, 74, 210, 6, COL_CARD);
    g_sprite.drawRoundRect(240, 24, 74, 210, 6, COL_BORDER);

    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.drawString("OUT VU", 262, 34, 1);
    if (volSelected) {
        drawStatusPill(282, 28, 29, 12, "VOL", COL_EMERALD, COL_DARK_TEXT, COL_EMERALD);
    } else {
        g_sprite.setTextColor(volFocused ? COL_EMERALD : COL_MUTED, COL_CARD);
        g_sprite.drawString("VOL", 297, 34, 1);
    }

    drawVerticalMeter(248, kHomeFaderY, 13, kHomeFaderH, liveLeftDb_, peakLeftDb_, COL_TRACK);
    drawVerticalMeter(264, kHomeFaderY, 13, kHomeFaderH, liveRightDb_, peakRightDb_, COL_TRACK);

    const float volNorm = masterMuted_ ? 0.0f : dbToNorm01(masterVolDb_);
    // Default unselected cursor -> emerald outline; selected on press -> solid emerald
    drawVerticalFader(293, kHomeFaderY, 8, kHomeFaderH, volNorm,
                      masterMuted_ ? COL_RED : COL_EMERALD,
                      volFocused, volSelected);

    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.drawString("L", 254, 200, 1);
    g_sprite.drawString("R", 270, 200, 1);

    char shortVol[8];
    if (masterMuted_) snprintf(shortVol, sizeof(shortVol), "OFF");
    else              snprintf(shortVol, sizeof(shortVol), "%.0f", masterVolDb_);
    g_sprite.setTextColor(masterMuted_ ? COL_RED : COL_EMERALD, COL_CARD);
    g_sprite.drawString(shortVol, 297, 200, 1);

    // Master MUTE button (emerald outline when focused, solid red when muted)
    const uint16_t muteBg  = masterMuted_ ? COL_RED : COL_TRACK;
    const uint16_t muteFg  = masterMuted_ ? COL_TEXT : (muteFocused ? COL_EMERALD : COL_MUTED);
    const uint16_t muteBrd = muteFocused ? COL_EMERALD : (masterMuted_ ? COL_RED : COL_BORDER);
    drawStatusPill(245, 211, 64, 18,
                   masterMuted_ ? "MUTED" : "MUTE",
                   muteBg, muteFg, muteBrd);
    if (muteFocused) {
        g_sprite.drawRoundRect(246, 212, 62, 16, 2, COL_EMERALD);
    }
}

void UiManager::drawInputsScreen() {
    drawSubHeader("Inputs / Mixer", inputBoxActive_ < 0 && focusIdx_ == 0, true);

    const BoardStatus st = hw_->status();

    for (uint8_t i = 0; i < kInputCount; ++i) {
        const int16_t x = static_cast<int16_t>(8 + i * 77);
        const bool boxFocused = (inputBoxActive_ < 0) && (focusIdx_ == static_cast<int8_t>(i + 1));
        const bool inThisBox  = (inputBoxActive_ == static_cast<int8_t>(i));
        const bool volFocus   = inThisBox && (inputSubFocus_ == 0);
        const bool panFocus   = inThisBox && (inputSubFocus_ == 1);
        const bool muteFocus  = inThisBox && (inputSubFocus_ == 2);
        const bool doneFocus  = inThisBox && (inputSubFocus_ == 3);
        const bool volEdit    = inThisBox && (inputEditTarget_ == InputEditTarget::Volume);
        const bool panEdit    = inThisBox && (inputEditTarget_ == InputEditTarget::Pan);
        const bool muted      = inputMuted_[i];

        // Keep emerald outline around the box both when focused (Level 1) and while selected (Level 2);
        // thicken outline on Level 1 focus or Level 2 exit stop, and keep name pill solid emerald until deselected.
        const bool thickOutline = boxFocused || doneFocus;
        g_sprite.fillRoundRect(x, 42, 72, 192, 6, COL_CARD);
        g_sprite.drawRoundRect(x, 42, 72, 192, 6, (thickOutline || inThisBox) ? COL_EMERALD : COL_BORDER);
        if (thickOutline) {
            g_sprite.drawRoundRect(x + 1, 43, 70, 190, 5, COL_EMERALD);
        }

        if (inThisBox) {
            g_sprite.fillRoundRect(x + 6, 44, 60, 16, 3, COL_EMERALD);
        }
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(inThisBox ? COL_DARK_TEXT : (boxFocused ? COL_EMERALD : (muted ? COL_MUTED : COL_TEXT)),
                              inThisBox ? COL_EMERALD : COL_CARD);
        g_sprite.drawString(kInputShortNames[i], x + 36, 52, 2);

        // Status badge
        if (i == 0) {
            drawStatusPill(x + 10, 61, 52, 11, "LIVE", COL_CARD_HI, COL_EMERALD, COL_BORDER);
        } else if (i == 1) {
            drawStatusPill(x + 10, 61, 52, 11,
                           st.analogJack ? "JACK IN" : "OPEN",
                           st.analogJack ? COL_CARD_HI : COL_TRACK,
                           st.analogJack ? COL_EMERALD : COL_MUTED,
                           COL_BORDER);
        } else if (i == 2) {
            const bool usbStream = audio_->isUsbStreaming();
            const bool usbMnt    = audio_->isUsbMounted();
            const char* usbLbl   = usbStream ? "STREAM" : (usbMnt ? "READY" : "NO USB");
            const bool  usbUp    = usbStream || usbMnt;
            drawStatusPill(x + 10, 61, 52, 11,
                           usbLbl,
                           usbUp ? COL_CARD_HI : COL_TRACK,
                           usbUp ? COL_EMERALD : COL_MUTED,
                           COL_BORDER);
        } else {
            const bool spdLock = audio_->isSpdifLocked();
            drawStatusPill(x + 10, 61, 52, 11,
                           spdLock ? "LOCKED" : "UNLOCK",
                           spdLock ? COL_CARD_HI : COL_TRACK,
                           spdLock ? COL_EMERALD : COL_MUTED,
                           COL_BORDER);
        }

        // Vertical Volume Fader + Vertical L/R VU Meters
        const float fNorm = muted ? 0.0f : dbToNorm01(inputVolDb_[i]);
        drawVerticalFader(static_cast<int16_t>(x + 15), 75, 8, 79, fNorm,
                          muted ? COL_RED : COL_EMERALD,
                          volFocus, volEdit);

        const bool liveCh = !muted && isInputSourceLive(i, st);
        const float lvlL  = liveCh ? liveInLeftDb_[i]  : kMeterFloorDb;
        const float lvlR  = liveCh ? liveInRightDb_[i] : kMeterFloorDb;
        const float pkL   = liveCh ? peakInLeftDb_[i]  : kMeterFloorDb;
        const float pkR   = liveCh ? peakInRightDb_[i] : kMeterFloorDb;
        drawVerticalMeter(static_cast<int16_t>(x + 39), 75, 11, 79, lvlL, pkL, COL_TRACK);
        drawVerticalMeter(static_cast<int16_t>(x + 53), 75, 11, 79, lvlR, pkR, COL_TRACK);

        char dbBuf[12];
        if (muted) snprintf(dbBuf, sizeof(dbBuf), "MUTED");
        else       snprintf(dbBuf, sizeof(dbBuf), "%.1f dB", inputVolDb_[i]);
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(volEdit ? COL_EMERALD : (muted ? COL_RED : COL_TEXT), COL_CARD);
        g_sprite.drawString(dbBuf, x + 36, 163, 1);

        // Pan Control (emerald border when focused, solid emerald when selected/editing)
        drawPanControl(static_cast<int16_t>(x + 6), 172, 60, 24,
                       inputPan_[i], panFocus, panEdit);

        // Mute button (emerald border when focused, solid red when muted)
        const uint16_t mBg  = muted ? COL_RED : COL_TRACK;
        const uint16_t mFg  = muted ? COL_TEXT : (muteFocus ? COL_EMERALD : COL_MUTED);
        const uint16_t mBrd = muteFocus ? COL_EMERALD : (muted ? COL_RED : COL_BORDER);
        drawStatusPill(x + 7, 203, 58, 22,
                       muted ? "MUTED" : "MUTE",
                       mBg, mFg, mBrd);
        if (muteFocus) {
            g_sprite.drawRoundRect(x + 8, 204, 56, 20, 2, COL_EMERALD);
        }
    }
}

void UiManager::drawEqualizerScreen() {
    drawSubHeader("Parametric EQ", !eqInBandBox_ && focusIdx_ == 0, true);

    // Frequency response plot area (with live FFT overlay when enabled)
    g_sprite.fillRoundRect(8, 42, 304, 96, 6, COL_CARD);
    g_sprite.drawRoundRect(8, 42, 304, 96, 6, COL_BORDER);
    drawEqualizerPlotBox();

    // 10-band strip: selected band stays solid emerald; no lingering outline when cursor is elsewhere
    const bool bandExitOutline = eqInBandBox_ && (eqSubFocus_ == 4);
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        const int16_t bx = static_cast<int16_t>(11 + i * 30);
        const bool isEntered  = eqInBandBox_ && (i == eqSelectedBand_);
        const bool isOutline  = !eqInBandBox_ && (focusIdx_ == static_cast<int8_t>(3 + i));
        const uint16_t bg     = isEntered ? COL_EMERALD : COL_CARD;
        const uint16_t brd    = (isEntered || isOutline) ? COL_EMERALD : COL_BORDER;
        const uint16_t fgTop  = isEntered ? COL_DARK_TEXT : (isOutline ? COL_EMERALD : COL_TEXT);
        const uint16_t fgBot  = isEntered ? COL_DARK_TEXT : (isOutline ? COL_TEXT : COL_MUTED);

        g_sprite.fillRoundRect(bx, 144, 28, 27, 4, bg);
        g_sprite.drawRoundRect(bx, 144, 28, 27, 4, brd);
        if (isOutline) {
            g_sprite.drawRoundRect(bx + 1, 145, 26, 25, 3, COL_EMERALD);
        }

        char num[4], fShort[8];
        snprintf(num, sizeof(num), "%u", static_cast<unsigned>(i + 1));
        formatShortFreq(eqFreqHz_[i], fShort, sizeof(fShort));
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(fgTop, bg);
        g_sprite.drawString(num, bx + 14, 152, 1);
        g_sprite.setTextColor(fgBot, bg);
        g_sprite.drawString(fShort, bx + 14, 163, 1);
    }

    // Selected band parameter box: keep emerald outline & solid BAND badge while selected
    g_sprite.fillRoundRect(8, 177, 304, 57, 6, COL_CARD);
    g_sprite.drawRoundRect(8, 177, 304, 57, 6, eqInBandBox_ ? COL_EMERALD : COL_BORDER);
    if (bandExitOutline) {
        g_sprite.drawRoundRect(9, 178, 302, 55, 5, COL_EMERALD);
    }

    char hdr[12];
    snprintf(hdr, sizeof(hdr), "BAND %u", static_cast<unsigned>(eqSelectedBand_ + 1));
    if (eqInBandBox_) {
        g_sprite.fillRoundRect(13, 180, 48, 17, 3, COL_EMERALD);
    }
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(eqInBandBox_ ? COL_DARK_TEXT : COL_TEXT,
                          eqInBandBox_ ? COL_EMERALD : COL_CARD);
    g_sprite.drawString(hdr, 37, 188, 1);

    // Filter Type button: emerald outline when focused, solid emerald when selected/editing
    const bool typeFocused = eqInBandBox_ && (eqSubFocus_ == 0);
    const bool typeEditing = eqInBandBox_ && (eqEditTarget_ == EqEditTarget::Type);
    const uint8_t typeIdx  = static_cast<uint8_t>(eqType_[eqSelectedBand_]);
    char typeBtnText[24];
    snprintf(typeBtnText, sizeof(typeBtnText), "TYPE: %s", kEqFilterTypeNames[typeIdx]);
    drawStatusPill(kEqTypeBtnRect.x, kEqTypeBtnRect.y + 1, kEqTypeBtnRect.w, kEqTypeBtnRect.h - 2,
                   typeBtnText,
                   typeEditing ? COL_EMERALD : COL_TRACK,
                   typeEditing ? COL_DARK_TEXT : (typeFocused ? COL_EMERALD : COL_TEXT),
                   (typeEditing || typeFocused) ? COL_EMERALD : COL_BORDER);

    drawStatusPill(254, 181, 24, 16, "-", COL_TRACK, COL_TEXT, COL_BORDER);
    drawStatusPill(282, 181, 24, 16, "+", COL_TRACK, COL_TEXT, COL_BORDER);

    // 3 Selectable & Editable Parameter tiles: NEVER solid emerald when band is unselected
    char freqStr[16], gainStr[16], qStr[12];
    const float hz = eqFreqHz_[eqSelectedBand_];
    if (hz >= 1000.0f) snprintf(freqStr, sizeof(freqStr), "%.2f kHz", hz / 1000.0f);
    else               snprintf(freqStr, sizeof(freqStr), "%.0f Hz", hz);

    const EqFilterType curType = eqType_[eqSelectedBand_];
    const bool gainUsed = (curType == EqFilterType::Peak ||
                           curType == EqFilterType::LowShelf ||
                           curType == EqFilterType::HighShelf);
    if (gainUsed) snprintf(gainStr, sizeof(gainStr), "%+.1f dB", eqGainDb_[eqSelectedBand_]);
    else          snprintf(gainStr, sizeof(gainStr), "N/A");
    snprintf(qStr, sizeof(qStr), "%.2f", eqQ_[eqSelectedBand_]);

    const char* pLabels[3] = {"FREQ", "GAIN", "Q"};
    const char* pVals[3]   = {freqStr, gainStr, qStr};
    const EqEditTarget pTargets[3] = {EqEditTarget::Freq, EqEditTarget::Gain, EqEditTarget::Q};

    for (uint8_t p = 0; p < 3; ++p) {
        const Rect& r = kEqParamTileRects[p];
        const bool isFocused  = eqInBandBox_ && (eqSubFocus_ == static_cast<int8_t>(1 + p));
        const bool isSelected = eqInBandBox_ && (eqEditTarget_ == pTargets[p]);

        const uint16_t bg     = isSelected ? COL_EMERALD : COL_TRACK;
        const uint16_t brd    = (isSelected || isFocused) ? COL_EMERALD : COL_BORDER;
        const uint16_t lblCol = isSelected ? COL_DARK_TEXT : (isFocused ? COL_EMERALD : COL_MUTED);
        const uint16_t valCol = isSelected
            ? COL_DARK_TEXT
            : ((p == 1 && !gainUsed) ? COL_MUTED : COL_TEXT);

        g_sprite.fillRoundRect(r.x, r.y, r.w, r.h, 4, bg);
        g_sprite.drawRoundRect(r.x, r.y, r.w, r.h, 4, brd);
        if (isFocused && !isSelected) {
            g_sprite.drawRoundRect(r.x + 1, r.y + 1, r.w - 2, r.h - 2, 3, COL_EMERALD);
        }
        g_sprite.setTextDatum(TL_DATUM);
        g_sprite.setTextColor(lblCol, bg);
        g_sprite.drawString(pLabels[p], r.x + 6, r.y + 3, 1);
        g_sprite.setTextDatum(BR_DATUM);
        g_sprite.setTextColor(valCol, bg);
        g_sprite.drawString(pVals[p], r.x + r.w - 6, r.y + r.h - 3, 1);
    }
}

void UiManager::drawSpectrumScreen() {
    drawSubHeader("Spectrum (FFT)", focusIdx_ == 0, true);

    // Selected FFT tap -> solid emerald; focused (unselected) tap -> emerald border around dark pill
    for (uint8_t i = 0; i < 5; ++i) {
        const int16_t sx = static_cast<int16_t>(8 + i * 61);
        const bool selected = (i == fftSourceIdx_);
        const bool focused  = (focusIdx_ == static_cast<int8_t>(1 + i));
        const uint16_t bg   = selected ? COL_EMERALD : COL_CARD;
        const uint16_t fg   = selected ? COL_DARK_TEXT : (focused ? COL_EMERALD : COL_TEXT);
        const uint16_t brd  = (selected || focused) ? COL_EMERALD : COL_BORDER;

        g_sprite.fillRoundRect(sx, 42, 57, 22, 4, bg);
        g_sprite.drawRoundRect(sx, 42, 57, 22, 4, focused && selected ? COL_TEXT : brd);
        if (focused && !selected) {
            g_sprite.drawRoundRect(sx + 1, 43, 55, 20, 3, COL_EMERALD);
        }
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(fg, bg);
        g_sprite.drawString(kFftSourceLabels[i], sx + 28, 53, 2);
    }

    g_sprite.fillRoundRect(8, 70, 304, 164, 6, COL_CARD);
    g_sprite.drawRoundRect(8, 70, 304, 164, 6, COL_BORDER);

    constexpr int16_t kGx = 14;
    constexpr int16_t kGw = 292;
    constexpr float kTickHz[10] = {
        20.0f, 50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f, 20000.0f
    };
    const char* fTicks[10] = {
        "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k"
    };

    drawSpectrumFftPlot();

    for (int i = 0; i < 10; ++i) {
        const float norm = log10f(kTickHz[i] / 20.0f) / 3.0f;
        int16_t tx = static_cast<int16_t>(kGx + lroundf(norm * static_cast<float>(kGw)));
        if (i == 8) tx -= 1;  // Keep clean gap between 10k and 20k
        if (i == 9) tx = 308;
        g_sprite.setTextDatum(i == 0 ? TL_DATUM : (i == 9 ? TR_DATUM : TC_DATUM));
        g_sprite.setTextColor(COL_MUTED, COL_CARD);
        g_sprite.drawString(fTicks[i], tx, 221, 1);
    }
}

void UiManager::drawMetersScreen() {
    drawSubHeader("Level Meters", focusIdx_ == 0, true);

    constexpr int16_t kMeterY = 58;
    constexpr int16_t kMeterH = 136;

    const float tickDb[7]  = {0.0f, -6.0f, -12.0f, -24.0f, -40.0f, -60.0f, -80.0f};
    const char* tickLbl[7] = {"0", "-6", "-12", "-24", "-40", "-60", "-80"};
    g_sprite.setTextDatum(MR_DATUM);
    for (int t = 0; t < 7; ++t) {
        const int16_t ty = static_cast<int16_t>(kMeterY + (1.0f - dbToNorm01(tickDb[t])) * static_cast<float>(kMeterH));
        g_sprite.setTextColor(t == 0 ? COL_RED : COL_MUTED, COL_BG);
        g_sprite.drawString(tickLbl[t], 25, ty, 1);
    }

    // 4 Input pairs (x = 29..246) + clear 14 px separation & divider + OUT pair (x = 260..314)
    const BoardStatus st = hw_->status();
    const char* labels[5] = {"BT", "ANA", "USB", "SPD", "OUT"};
    const bool  live[5]   = {
        isInputSourceLive(0, st),
        isInputSourceLive(1, st),
        isInputSourceLive(2, st),
        isInputSourceLive(3, st),
        true
    };

    g_sprite.drawFastVLine(253, 46, 184, COL_BORDER);

    for (uint8_t i = 0; i < 5; ++i) {
        const bool isOut = (i == 4);
        const int16_t x = isOut ? 260 : static_cast<int16_t>(29 + i * 55);
        const int16_t w = isOut ? 54  : 52;
        const int16_t mOffL = isOut ? 9  : 8;
        const int16_t mOffR = isOut ? 29 : 28;

        g_sprite.fillRoundRect(x, 42, w, 192, 6, COL_CARD);
        g_sprite.drawRoundRect(x, 42, w, 192, 6, COL_BORDER);

        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor((live[i] || isOut) ? COL_TEXT : COL_MUTED, COL_CARD);
        g_sprite.drawString(labels[i], x + w / 2, 50, 1);

        const float lvlL = isOut ? liveLeftDb_
                                 : (live[i] && !inputMuted_[i] ? liveInLeftDb_[i] : kMeterFloorDb);
        const float lvlR = isOut ? liveRightDb_
                                 : (live[i] && !inputMuted_[i] ? liveInRightDb_[i] : kMeterFloorDb);
        const float pkL  = isOut ? peakLeftDb_
                                 : (live[i] && !inputMuted_[i] ? peakInLeftDb_[i] : kMeterFloorDb);
        const float pkR  = isOut ? peakRightDb_
                                 : (live[i] && !inputMuted_[i] ? peakInRightDb_[i] : kMeterFloorDb);

        drawVerticalMeter(static_cast<int16_t>(x + mOffL), kMeterY, 16, kMeterH, lvlL, pkL, COL_TRACK);
        drawVerticalMeter(static_cast<int16_t>(x + mOffR), kMeterY, 16, kMeterH, lvlR, pkR, COL_TRACK);

        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(COL_MUTED, COL_CARD);
        g_sprite.drawString("L", x + mOffL + 8, 203, 1);
        g_sprite.drawString("R", x + mOffR + 8, 203, 1);

        if (live[i]) {
            const float pk = fmaxf(pkL, pkR);
            char pkBuf[10];
            if (pk <= kMeterFloorDb + 0.5f) snprintf(pkBuf, sizeof(pkBuf), "-inf");
            else                            snprintf(pkBuf, sizeof(pkBuf), "%.0fdB", pk);
            g_sprite.setTextColor(pk > -6.0f ? COL_RED : COL_TEXT, COL_CARD);
            g_sprite.drawString(pkBuf, x + w / 2, 221, 1);
        } else {
            const char* offLbl = (i == 1) ? "OPEN" : ((i == 2) ? "NO USB" : "UNLOCK");
            g_sprite.setTextColor(COL_MUTED, COL_CARD);
            g_sprite.drawString(offLbl, x + w / 2, 221, 1);
        }
    }
}

void UiManager::drawSystemScreen() {
    drawSubHeader("System / Status", focusIdx_ == 0, true);

    const BoardStatus st = hw_->status();
    const uint32_t nowMs = millis();

    // 1. Side-by-Side 60 s Rolling CPU (CPU0 / CPU1) & RAM (SRAM / PSRAM) Graphs (y=42..114)
    g_sprite.fillRoundRect(8, 42, 149, 72, 6, COL_CARD);
    g_sprite.drawRoundRect(8, 42, 149, 72, 6, COL_BORDER);

    char c0Buf[14], c1Buf[14];
    snprintf(c0Buf, sizeof(c0Buf), "CPU0:%u%%", static_cast<unsigned>(cpu0Pct_));
    snprintf(c1Buf, sizeof(c1Buf), "CPU1:%u%%", static_cast<unsigned>(cpu1Pct_));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(c0Buf, 14, 46, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(COL_EMERALD, COL_CARD);
    g_sprite.drawString(c1Buf, 151, 46, 1);

    drawSparklineGraph(14, 57, 137, 52,
                       cpu1Hist_, COL_EMERALD, COL_EMERALD_DIM,
                       cpu0Hist_, COL_CYAN);

    g_sprite.fillRoundRect(163, 42, 149, 72, 6, COL_CARD);
    g_sprite.drawRoundRect(163, 42, 149, 72, 6, COL_BORDER);

    char srBuf[16], psBuf[16];
    snprintf(srBuf, sizeof(srBuf), "SRAM:%u%%", static_cast<unsigned>(sramUsedPct_));
    snprintf(psBuf, sizeof(psBuf), "PSRAM:%u%%", static_cast<unsigned>(psramUsedPct_));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_AMBER, COL_CARD);
    g_sprite.drawString(srBuf, 169, 46, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(psBuf, 306, 46, 1);

    drawSparklineGraph(169, 57, 137, 52,
                       sramHist_, COL_AMBER, COL_AMBER_DIM,
                       psramHist_, COL_CYAN);

    // 2. LCD Backlight Control (y=118..152)
    const bool blFocused = (focusIdx_ == 1);
    const bool blEditing = (sysEditTarget_ == SysEditTarget::Backlight);
    const uint16_t blBg  = blEditing ? COL_EMERALD : COL_CARD;
    const uint16_t blFg  = blEditing ? COL_DARK_TEXT : (blFocused ? COL_EMERALD : COL_TEXT);
    g_sprite.fillRoundRect(8, 118, 304, 34, 6, blBg);
    if (!blEditing) {
        g_sprite.drawRoundRect(8, 118, 304, 34, 6, blFocused ? COL_EMERALD : COL_BORDER);
        if (blFocused) {
            g_sprite.drawRoundRect(9, 119, 302, 32, 5, COL_EMERALD);
        }
    }

    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(blFg, blBg);
    g_sprite.drawString(blEditing ? "LCD Backlight (Turn to adjust)" : "LCD Backlight",
                        16, 122, 1);

    char blStr[8];
    snprintf(blStr, sizeof(blStr), "%u%%", static_cast<unsigned>(backlightPct_));
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(blEditing ? COL_DARK_TEXT : COL_EMERALD, blBg);
    g_sprite.drawString(blStr, 304, 122, 1);

    drawHorizontalSlider(16, 137, 288, 9, static_cast<float>(backlightPct_) / 100.0f,
                         blEditing ? COL_TEXT : COL_EMERALD,
                         blFocused, blEditing);

    // 3. Configurable Audio-Detect Amp Timers Row (y=156..192)
    auto drawTimerCard = [&](const Rect& r, const char* label, const char* valStr,
                             bool focused, bool editing) {
        const uint16_t bg     = editing ? COL_EMERALD : COL_CARD;
        const uint16_t lblCol = editing ? COL_DARK_TEXT : (focused ? COL_EMERALD : COL_MUTED);
        const uint16_t valCol = editing ? COL_DARK_TEXT : COL_TEXT;
        const uint16_t btnBg  = editing ? COL_BG : COL_TRACK;
        const uint16_t btnFg  = editing ? COL_TEXT : COL_TEXT;
        const uint16_t btnBrd = editing ? COL_BG : COL_BORDER;

        g_sprite.fillRoundRect(r.x, r.y, r.w, r.h, 6, bg);
        if (!editing) {
            g_sprite.drawRoundRect(r.x, r.y, r.w, r.h, 6, focused ? COL_EMERALD : COL_BORDER);
            if (focused) {
                g_sprite.drawRoundRect(r.x + 1, r.y + 1, r.w - 2, r.h - 2, 5, COL_EMERALD);
            }
        }

        g_sprite.setTextDatum(TL_DATUM);
        g_sprite.setTextColor(lblCol, bg);
        g_sprite.drawString(label, r.x + 6, r.y + 4, 1);

        drawStatusPill(static_cast<int16_t>(r.x + 6), static_cast<int16_t>(r.y + 15), 26, 16,
                       "-", btnBg, btnFg, btnBrd);
        drawStatusPill(static_cast<int16_t>(r.x + r.w - 32), static_cast<int16_t>(r.y + 15), 26, 16,
                       "+", btnBg, btnFg, btnBrd);

        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(valCol, bg);
        g_sprite.drawString(valStr, static_cast<int16_t>(r.x + r.w / 2), static_cast<int16_t>(r.y + 23), 2);
    };

    char onValBuf[16], offValBuf[16];
    formatAmpOnDelay(hw_->ampOnDelayMs(), onValBuf, sizeof(onValBuf));
    formatAmpOffDelay(hw_->ampOffDelaySec(), offValBuf, sizeof(offValBuf));

    drawTimerCard(kSysAmpOnCardRect, "AMP ON DELAY", onValBuf,
                  focusIdx_ == 2, sysEditTarget_ == SysEditTarget::AmpOnDelay);
    drawTimerCard(kSysAmpOffCardRect, "AMP OFF DELAY", offValBuf,
                  focusIdx_ == 3, sysEditTarget_ == SysEditTarget::AmpOffDelay);

    // 4. Bottom Action Row (y=196..234): AMP RESET + Wi-Fi IP Address & Uptime Box
    const bool rstFocused = (focusIdx_ == 4);
    const bool rstFlash   = st.ampResetActive ||
                            (ampResetFlashUntilMs_ != 0u &&
                             static_cast<int32_t>(nowMs - ampResetFlashUntilMs_) < 0);
    const uint16_t rstBg  = rstFlash ? COL_GREEN_FLASH : COL_CARD;
    const uint16_t rstFg  = rstFlash ? COL_DARK_TEXT : (rstFocused ? COL_EMERALD : COL_TEXT);
    const uint16_t rstSub = rstFlash ? COL_DARK_TEXT : COL_MUTED;

    g_sprite.fillRoundRect(kSysAmpResetRect.x, kSysAmpResetRect.y,
                           kSysAmpResetRect.w, kSysAmpResetRect.h, 6, rstBg);
    if (!rstFlash) {
        g_sprite.drawRoundRect(kSysAmpResetRect.x, kSysAmpResetRect.y,
                               kSysAmpResetRect.w, kSysAmpResetRect.h, 6,
                               rstFocused ? COL_EMERALD : (st.ampFault ? COL_RED : COL_BORDER));
        if (rstFocused) {
            g_sprite.drawRoundRect(kSysAmpResetRect.x + 1, kSysAmpResetRect.y + 1,
                                   kSysAmpResetRect.w - 2, kSysAmpResetRect.h - 2, 5, COL_EMERALD);
        }
    }
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(rstFg, rstBg);
    g_sprite.drawString(st.ampResetActive ? "RESETTING..." : (rstFlash ? "RESET SENT" : "AMP RESET"),
                        kSysAmpResetRect.x + kSysAmpResetRect.w / 2,
                        kSysAmpResetRect.y + 13, 2);
    g_sprite.setTextColor(rstSub, rstBg);
    g_sprite.drawString(rstFlash ? "Amp reset triggered" : "Pulse RESETn 250ms",
                        kSysAmpResetRect.x + kSysAmpResetRect.w / 2,
                        kSysAmpResetRect.y + 29, 1);

    // Wi-Fi IP Address & Uptime box
    g_sprite.fillRoundRect(163, 196, 149, 38, 6, COL_CARD);
    g_sprite.drawRoundRect(163, 196, 149, 38, 6, COL_BORDER);
    const uint32_t upSec = nowMs / 1000u;
    char upBuf[32];
    snprintf(upBuf, sizeof(upBuf), "Up %02lu:%02lu - %s",
             static_cast<unsigned long>(upSec / 60u),
             static_cast<unsigned long>(upSec % 60u),
             st.audioDetected ? "Audio ON" : "No Audio");
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(lastWifiStatusLine_, 237, 209, 1);
    g_sprite.setTextColor(st.audioDetected ? COL_EMERALD : COL_MUTED, COL_CARD);
    g_sprite.drawString(upBuf, 237, 223, 1);
}

bool UiManager::isInputSourceLive(uint8_t idx, const BoardStatus& st) const {
    switch (idx) {
        case 0: return true;
        case 1: return st.analogJack;
        case 2: return audio_ != nullptr && (audio_->isUsbMounted() || audio_->isUsbStreaming());
        case 3: return audio_ != nullptr && audio_->isSpdifLocked();
        default: return false;
    }
}

void UiManager::snapshotDrawnMeters() {
    const BoardStatus st = hw_->status();
    for (uint8_t i = 0; i < kInputCount; ++i) {
        const bool active = !inputMuted_[i] && isInputSourceLive(i, st);
        drawnInLeftDb_[i]  = active ? liveInLeftDb_[i]  : kMeterFloorDb;
        drawnInRightDb_[i] = active ? liveInRightDb_[i] : kMeterFloorDb;
        drawnInPkL_[i]     = active ? peakInLeftDb_[i]  : kMeterFloorDb;
        drawnInPkR_[i]     = active ? peakInRightDb_[i] : kMeterFloorDb;
    }
    drawnOutLeftDb_  = liveLeftDb_;
    drawnOutRightDb_ = liveRightDb_;
    drawnOutPkL_     = peakLeftDb_;
    drawnOutPkR_     = peakRightDb_;
}

void UiManager::renderHomeLiveRegions() {
    const BoardStatus st = hw_->status();

    // 1. 4 Input mini VU meter pairs (only push pairs whose level/peak changed)
    for (uint8_t i = 0; i < kInputCount; ++i) {
        const bool active = !inputMuted_[i] && isInputSourceLive(i, st);
        const float lvlL  = active ? liveInLeftDb_[i]  : kMeterFloorDb;
        const float lvlR  = active ? liveInRightDb_[i] : kMeterFloorDb;
        const float pkL   = active ? peakInLeftDb_[i]  : kMeterFloorDb;
        const float pkR   = active ? peakInRightDb_[i] : kMeterFloorDb;

        if (meterPairChanged(lvlL, lvlR, pkL, pkR,
                             drawnInLeftDb_[i], drawnInRightDb_[i], drawnInPkL_[i], drawnInPkR_[i])) {
            const int16_t gx = static_cast<int16_t>(65 + i * 42);
            drawVerticalMeter(gx,      41, 10, 38, lvlL, pkL, COL_TRACK);
            drawVerticalMeter(gx + 12, 41, 10, 38, lvlR, pkR, COL_TRACK);
            pushSpriteRegion(gx, 41, 22, 38);
            drawnInLeftDb_[i]  = lvlL;
            drawnInRightDb_[i] = lvlR;
            drawnInPkL_[i]     = pkL;
            drawnInPkR_[i]     = pkR;
        }
    }

    // 2. Output L/R VU meters (post-volume)
    if (meterPairChanged(liveLeftDb_, liveRightDb_, peakLeftDb_, peakRightDb_,
                         drawnOutLeftDb_, drawnOutRightDb_, drawnOutPkL_, drawnOutPkR_)) {
        drawVerticalMeter(248, kHomeFaderY, 13, kHomeFaderH, liveLeftDb_,  peakLeftDb_,  COL_TRACK);
        drawVerticalMeter(264, kHomeFaderY, 13, kHomeFaderH, liveRightDb_, peakRightDb_, COL_TRACK);
        pushSpriteRegion(248, kHomeFaderY, 29, kHomeFaderH);
        drawnOutLeftDb_  = liveLeftDb_;
        drawnOutRightDb_ = liveRightDb_;
        drawnOutPkL_     = peakLeftDb_;
        drawnOutPkR_     = peakRightDb_;
    }

    // 3. Mini FFT plot region (throttled to ~15 Hz to keep 10 MHz SPI load low on Core 0)
    if (fftDirty_ && elapsedSince(millis(), lastFftPushMs_) >= kFftPushIntervalMs) {
        fftDirty_      = false;
        lastFftPushMs_ = millis();
        drawHomeFftPlot();
        pushSpriteRegion(62, 119, 166, 97);
    }
}

void UiManager::renderInputsLiveRegions() {
    const BoardStatus st = hw_->status();

    for (uint8_t i = 0; i < kInputCount; ++i) {
        const bool active = !inputMuted_[i] && isInputSourceLive(i, st);
        const float lvlL  = active ? liveInLeftDb_[i]  : kMeterFloorDb;
        const float lvlR  = active ? liveInRightDb_[i] : kMeterFloorDb;
        const float pkL   = active ? peakInLeftDb_[i]  : kMeterFloorDb;
        const float pkR   = active ? peakInRightDb_[i] : kMeterFloorDb;

        if (meterPairChanged(lvlL, lvlR, pkL, pkR,
                             drawnInLeftDb_[i], drawnInRightDb_[i], drawnInPkL_[i], drawnInPkR_[i])) {
            const int16_t x = static_cast<int16_t>(8 + i * 77);
            drawVerticalMeter(static_cast<int16_t>(x + 39), 75, 11, 79, lvlL, pkL, COL_TRACK);
            drawVerticalMeter(static_cast<int16_t>(x + 53), 75, 11, 79, lvlR, pkR, COL_TRACK);
            pushSpriteRegion(static_cast<int16_t>(x + 39), 75, 25, 79);
            drawnInLeftDb_[i]  = lvlL;
            drawnInRightDb_[i] = lvlR;
            drawnInPkL_[i]     = pkL;
            drawnInPkR_[i]     = pkR;
        }
    }
}

void UiManager::renderMetersLiveRegions() {
    const BoardStatus st = hw_->status();
    constexpr int16_t kMeterY = 58;
    constexpr int16_t kMeterH = 136;
    const bool live[5] = {
        isInputSourceLive(0, st),
        isInputSourceLive(1, st),
        isInputSourceLive(2, st),
        isInputSourceLive(3, st),
        true
    };

    for (uint8_t i = 0; i < 5; ++i) {
        if (!live[i]) continue;
        const bool isOut  = (i == 4);
        const float lvlL  = isOut ? liveLeftDb_  : (!inputMuted_[i] ? liveInLeftDb_[i]  : kMeterFloorDb);
        const float lvlR  = isOut ? liveRightDb_ : (!inputMuted_[i] ? liveInRightDb_[i] : kMeterFloorDb);
        const float pkL   = isOut ? peakLeftDb_  : (!inputMuted_[i] ? peakInLeftDb_[i]  : kMeterFloorDb);
        const float pkR   = isOut ? peakRightDb_ : (!inputMuted_[i] ? peakInRightDb_[i] : kMeterFloorDb);

        const float prevL   = isOut ? drawnOutLeftDb_  : drawnInLeftDb_[i];
        const float prevR   = isOut ? drawnOutRightDb_ : drawnInRightDb_[i];
        const float prevPkL = isOut ? drawnOutPkL_     : drawnInPkL_[i];
        const float prevPkR = isOut ? drawnOutPkR_     : drawnInPkR_[i];

        if (!meterPairChanged(lvlL, lvlR, pkL, pkR, prevL, prevR, prevPkL, prevPkR)) {
            continue;
        }

        const int16_t x     = isOut ? 260 : static_cast<int16_t>(29 + i * 55);
        const int16_t w     = isOut ? 54  : 52;
        const int16_t mOffL = isOut ? 9   : 8;
        const int16_t mOffR = isOut ? 29  : 28;

        drawVerticalMeter(static_cast<int16_t>(x + mOffL), kMeterY, 16, kMeterH, lvlL, pkL, COL_TRACK);
        drawVerticalMeter(static_cast<int16_t>(x + mOffR), kMeterY, 16, kMeterH, lvlR, pkR, COL_TRACK);
        pushSpriteRegion(static_cast<int16_t>(x + mOffL), kMeterY, 36, kMeterH);

        // Update peak dB readout pill text only when peak readout changes
        const float pk = fmaxf(pkL, pkR);
        char pkBuf[10];
        if (pk <= kMeterFloorDb + 0.5f) snprintf(pkBuf, sizeof(pkBuf), "-inf");
        else                            snprintf(pkBuf, sizeof(pkBuf), "%.0fdB", pk);
        g_sprite.fillRect(static_cast<int16_t>(x + 4), 215, static_cast<int16_t>(w - 8), 12, COL_CARD);
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(pk > -6.0f ? COL_RED : COL_TEXT, COL_CARD);
        g_sprite.drawString(pkBuf, x + w / 2, 221, 1);
        pushSpriteRegion(static_cast<int16_t>(x + 4), 215, static_cast<int16_t>(w - 8), 12);

        if (isOut) {
            drawnOutLeftDb_  = lvlL;
            drawnOutRightDb_ = lvlR;
            drawnOutPkL_     = pkL;
            drawnOutPkR_     = pkR;
        } else {
            drawnInLeftDb_[i]  = lvlL;
            drawnInRightDb_[i] = lvlR;
            drawnInPkL_[i]     = pkL;
            drawnInPkR_[i]     = pkR;
        }
    }
}

void UiManager::renderSystemLiveRegions() {
    if (!sysLiveDirty_) return;
    sysLiveDirty_ = false;

    const BoardStatus st = hw_->status();
    const uint32_t nowMs = millis();

    // 1. CPU sparkline header + graph
    g_sprite.fillRect(12, 45, 141, 12, COL_CARD);
    char c0Buf[14], c1Buf[14];
    snprintf(c0Buf, sizeof(c0Buf), "CPU0:%u%%", static_cast<unsigned>(cpu0Pct_));
    snprintf(c1Buf, sizeof(c1Buf), "CPU1:%u%%", static_cast<unsigned>(cpu1Pct_));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(c0Buf, 14, 46, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(COL_EMERALD, COL_CARD);
    g_sprite.drawString(c1Buf, 151, 46, 1);
    drawSparklineGraph(14, 57, 137, 52,
                       cpu1Hist_, COL_EMERALD, COL_EMERALD_DIM,
                       cpu0Hist_, COL_CYAN);
    pushSpriteRegion(12, 45, 141, 65);

    // 2. RAM sparkline header + graph
    g_sprite.fillRect(165, 45, 145, 12, COL_CARD);
    char srBuf[16], psBuf[16];
    snprintf(srBuf, sizeof(srBuf), "SRAM:%u%%", static_cast<unsigned>(sramUsedPct_));
    snprintf(psBuf, sizeof(psBuf), "PSRAM:%u%%", static_cast<unsigned>(psramUsedPct_));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_AMBER, COL_CARD);
    g_sprite.drawString(srBuf, 169, 46, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(psBuf, 306, 46, 1);
    drawSparklineGraph(169, 57, 137, 52,
                       sramHist_, COL_AMBER, COL_AMBER_DIM,
                       psramHist_, COL_CYAN);
    pushSpriteRegion(165, 45, 145, 65);

    // 3. Uptime / audio status line
    const uint32_t upSec = nowMs / 1000u;
    char upBuf[32];
    snprintf(upBuf, sizeof(upBuf), "Up %02lu:%02lu - %s",
             static_cast<unsigned long>(upSec / 60u),
             static_cast<unsigned long>(upSec % 60u),
             st.audioDetected ? "Audio ON" : "No Audio");
    g_sprite.fillRect(167, 217, 141, 13, COL_CARD);
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(st.audioDetected ? COL_EMERALD : COL_MUTED, COL_CARD);
    g_sprite.drawString(upBuf, 237, 223, 1);
    pushSpriteRegion(167, 217, 141, 13);
}

void UiManager::renderLiveRegions() {
    if (!spriteReady_) return;

    switch (screen_) {
        case Screen::Home:      renderHomeLiveRegions();   break;
        case Screen::Inputs:    renderInputsLiveRegions(); break;
        case Screen::Meters:    renderMetersLiveRegions(); break;
        case Screen::System:    renderSystemLiveRegions(); break;
        case Screen::Spectrum:
            if (fftDirty_ && elapsedSince(millis(), lastFftPushMs_) >= kFftPushIntervalMs) {
                fftDirty_      = false;
                lastFftPushMs_ = millis();
                drawSpectrumFftPlot();
                pushSpriteRegion(14, 76, 292, 140);
            }
            break;
        case Screen::Equalizer:
            if (fftDirty_ && eqFftOverlay_ && elapsedSince(millis(), lastFftPushMs_) >= kFftPushIntervalMs) {
                fftDirty_      = false;
                lastFftPushMs_ = millis();
                drawEqualizerPlotBox();
                pushSpriteRegion(10, 44, 300, 92);
            }
            break;
    }
}

void UiManager::render() {
    if (!spriteReady_) return;

    g_sprite.fillSprite(COL_BG);

    switch (screen_) {
        case Screen::Home:      drawHomeScreen();      break;
        case Screen::Inputs:    drawInputsScreen();    break;
        case Screen::Equalizer: drawEqualizerScreen(); break;
        case Screen::Spectrum:  drawSpectrumScreen();  break;
        case Screen::Meters:    drawMetersScreen();    break;
        case Screen::System:    drawSystemScreen();    break;
    }

    g_sprite.pushSprite(0, 0);
    snapshotDrawnMeters();
}
