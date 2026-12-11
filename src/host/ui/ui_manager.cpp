#include "ui_manager.h"

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <bb_captouch.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>

#include "../audio/audio_engine.h"
#include "../hw/board_hw.h"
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

// Shared subpage Back button (Row 2 left, directly below top HW status strip)
constexpr Rect kBackBtnRect        = {4,   20,  48,  17};

// Home screen hit rects
constexpr Rect kHomeMiniPlotRect   = {56,  100, 178, 134};
constexpr Rect kHomeFaderTouchRect = {282, 38,  36,  166};
constexpr Rect kHomeMuteRect       = {244, 209, 66,  22};
constexpr int16_t kHomeFaderY      = 46;
constexpr int16_t kHomeFaderH      = 146;

// Equalizer hit rects (FFT ON/OFF & EQ ON/OFF inside the EQ preview box)
constexpr Rect kEqFftOverlayRect   = {199, 44,  54,  18};
constexpr Rect kEqBypassRect       = {255, 44,  54,  18};
constexpr Rect kEqBandDoneRect     = {12,  179, 50,  19};
constexpr Rect kEqTypeBtnRect      = {64,  179, 118, 19};
constexpr Rect kEqParamMinusRect   = {252, 179, 28,  20};
constexpr Rect kEqParamPlusRect    = {281, 179, 28,  20};
constexpr Rect kEqParamTileRects[3] = {
    {14,  201, 93, 27},  // 0: FREQ
    {113, 201, 93, 27},  // 1: GAIN
    {212, 201, 93, 27},  // 2: Q
};

// System hit rects
constexpr Rect kSysBlSliderRect    = {14,  166, 292, 22};
constexpr Rect kSysAmpResetRect    = {8,   196, 149, 38};

TFT_eSPI    g_tft;
TFT_eSprite g_sprite{&g_tft};
BBCapTouch  g_touch;

float abs32ToDb(uint32_t peakAbs) {
    if (peakAbs == 0u) return kMeterFloorDb;
    const float norm = static_cast<float>(peakAbs) / 2147483648.0f;
    const float db = 20.0f * log10f(norm);
    return (db < kMeterFloorDb) ? kMeterFloorDb : (db > 0.0f ? 0.0f : db);
}

float dbToNorm01(float db) {
    float n = (db - kMeterFloorDb) / (0.0f - kMeterFloorDb);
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

bool UiManager::begin(BoardHw& hw, AudioEngine& audio) {
    hw_    = &hw;
    audio_ = &audio;

    // 1. Initialize ILI9341V LCD via TFT_eSPI (FSPI / SPI2, 10 MHz)
    g_tft.init();
    g_tft.setRotation(LCD_ROTATION);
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
        setBacklightPercent(LCD_BL_DEFAULT_PCT);
    }
    Serial.printf("[UI] Backlight PWM (GPIO %d): %s (%lu Hz, %u-bit, %u%%)\n",
                  PIN_LCD_BL,
                  backlightReady_ ? "OK" : "FAILED",
                  static_cast<unsigned long>(LCD_BL_PWM_FREQ_HZ),
                  LCD_BL_PWM_RES_BITS,
                  backlightPct_);

    // 5. Prime initial CPU & SRAM telemetry baseline
    sampleSystemStats(millis());

    dirty_ = true;
    render();
    return spriteReady_;
}

bool UiManager::startTask() {
    BaseType_t ok = xTaskCreatePinnedToCore(
        uiTaskTrampoline,
        "ui_core0",
        6144,
        this,
        2,
        nullptr,
        0);
    Serial.printf("[UI] Core 0 UI task: %s (Emerald hybrid UI + 60s CPU/SRAM graphs)\n",
                  ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

void UiManager::setBacklightPercent(uint8_t percent) {
    if (percent > 100u) percent = 100u;
    backlightPct_ = percent;
    if (!backlightReady_) return;

    constexpr uint32_t kMaxDuty = (1u << LCD_BL_PWM_RES_BITS) - 1u;
    uint32_t duty = 0u;
    if (percent > 0u) {
        const float norm = static_cast<float>(percent) / 100.0f;
        const float curved = 0.03f + 0.97f * (norm * norm);
        duty = static_cast<uint32_t>(curved * static_cast<float>(kMaxDuty) + 0.5f);
        if (duty > kMaxDuty) duty = kMaxDuty;
    }
    ledcWrite(PIN_LCD_BL, duty);
}

void UiManager::uiTaskTrampoline(void* arg) {
    static_cast<UiManager*>(arg)->taskLoop();
}

void UiManager::taskLoop() {
    for (;;) {
        const uint32_t nowMs = millis();

        // 1. Poll encoder, push switch, and hardware status/amp FSM on Core 0
        hw_->update();
        const int32_t encDelta = hw_->consumeEncoderDelta();
        const bool btnPressed  = hw_->consumeButtonPressed();
        if (encDelta != 0 || btnPressed) {
            handleEncoder(encDelta, btnPressed);
        }

        // 2. Poll FT6336G capacitive touch
        if (touchReady_) {
            handleTouch(nowMs);
        }

        // 3. Expire temporary AMP RESET green confirmation flash
        if (ampResetFlashUntilMs_ != 0u &&
            static_cast<int32_t>(nowMs - ampResetFlashUntilMs_) >= 0) {
            ampResetFlashUntilMs_ = 0u;
            if (screen_ == Screen::System) {
                dirty_ = true;
            }
        }

        // 4. Update live L/R audio meters & 1 s peak-hold from AudioEngine
        updateAudioMeters(nowMs);

        // 5. Sample per-core CPU % & internal SRAM % at 1 Hz for rolling 60 s graphs
        if (static_cast<uint32_t>(nowMs - lastSysTickMs_) >= 1000u) {
            lastSysTickMs_ = nowMs;
            sampleSystemStats(nowMs);
            if (screen_ == Screen::System) {
                dirty_ = true;
            }
        }

        // 6. Periodic refresh for live meters (~10 Hz)
        if (static_cast<uint32_t>(nowMs - lastSlowTickMs_) >= 100u) {
            lastSlowTickMs_ = nowMs;
            if (screen_ == Screen::Home || screen_ == Screen::Meters ||
                screen_ == Screen::Inputs) {
                dirty_ = true;
            }
        }

        // 7. Render if dirty (capped to ~15 fps so SPI pushes never starve Core 0)
        if (dirty_ && static_cast<uint32_t>(nowMs - lastRenderMs_) >= 65u) {
            render();
            lastRenderMs_ = millis();
            dirty_ = false;
        }

        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

void UiManager::updateAudioMeters(uint32_t nowMs) {
    const AudioPassthroughStats stats = audio_->readAndResetStats();
    const float rawL = abs32ToDb(stats.peakLeftAbs);
    const float rawR = abs32ToDb(stats.peakRightAbs);

    constexpr float kDecayPerTickDb = 0.45f;
    liveLeftDb_  = (rawL > liveLeftDb_)  ? rawL : fmaxf(kMeterFloorDb, liveLeftDb_  - kDecayPerTickDb);
    liveRightDb_ = (rawR > liveRightDb_) ? rawR : fmaxf(kMeterFloorDb, liveRightDb_ - kDecayPerTickDb);

    if (liveLeftDb_ >= peakLeftDb_ || static_cast<uint32_t>(nowMs - peakLeftTimeMs_) >= METER_PEAK_HOLD_MS) {
        peakLeftDb_     = liveLeftDb_;
        peakLeftTimeMs_ = nowMs;
    }
    if (liveRightDb_ >= peakRightDb_ || static_cast<uint32_t>(nowMs - peakRightTimeMs_) >= METER_PEAK_HOLD_MS) {
        peakRightDb_     = liveRightDb_;
        peakRightTimeMs_ = nowMs;
    }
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
}

void UiManager::triggerAmpResetFeedback(uint32_t nowMs) {
    ampResetFlashUntilMs_ = nowMs + kAmpResetFlashMs;
    hw_->triggerManualAmpReset();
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
            eqGainDb_[b] = roundf(nextDb * 2.0f) * 0.5f;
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
}

uint8_t UiManager::focusCountForScreen(Screen s) const {
    switch (s) {
        case Screen::Home:      return 8;   // 0..4 sidebar, 5=FFT+EQ, 6=Mute, 7=VolSlider
        case Screen::Inputs:    return 5;   // Level 1: 0=Back, 1..4 = BT, ANA, USB, SPD boxes
        case Screen::Equalizer: return 13;  // Level 1: 0=Back, 1=FFT+, 2=Bypass, 3..12 = Band 1..10 boxes
        case Screen::Spectrum:  return 6;   // 0=Back, 1..5 = BT, ANA, USB, SPD, OUT
        case Screen::Meters:    return 1;   // 0=Back
        case Screen::System:    return 3;   // 0=Back, 1=Backlight, 2=Amp Reset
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
    editingBacklight_ = false;
    dirty_ = true;
}

void UiManager::handleEncoder(int32_t delta, bool pressed) {
    // 1. Active Value Edit Modes (turn modifies value, press exits Edit Mode)
    if (screen_ == Screen::System && editingBacklight_) {
        if (delta != 0) {
            int32_t nextPct = static_cast<int32_t>(backlightPct_) + delta * 5;
            if (nextPct < 5)   nextPct = 5;
            if (nextPct > 100) nextPct = 100;
            setBacklightPercent(static_cast<uint8_t>(nextPct));
            dirty_ = true;
        }
        if (pressed) {
            editingBacklight_ = false;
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
            } else if (inputEditTarget_ == InputEditTarget::Pan) {
                int32_t p = static_cast<int32_t>(inputPan_[ch]) + delta * 5;
                if (p < -100) p = -100;
                if (p > 100)  p = 100;
                inputPan_[ch] = static_cast<int8_t>(p);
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
                    eqType_[eqSelectedBand_] = static_cast<EqFilterType>(next);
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
                case 2: inputMuted_[ch]  = !inputMuted_[ch];        break;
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
                eqFftOverlay_ = !eqFftOverlay_;
                dirty_ = true;
            } else if (focusIdx_ == 2) {
                eqBypassed_ = !eqBypassed_;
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
                fftSourceIdx_ = static_cast<uint8_t>(focusIdx_ - 1);
                dirty_ = true;
            }
            break;

        case Screen::Meters:
            goToScreen(Screen::Home);
            break;

        case Screen::System:
            if (focusIdx_ == 0) {
                goToScreen(Screen::Home);
            } else if (focusIdx_ == 1) {
                editingBacklight_ = true;
                dirty_ = true;
            } else if (focusIdx_ == 2) {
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
            if (static_cast<uint32_t>(nowMs - lastTouchUpMs_) >= 50u) {
                handleTap(tx, ty, false);
            }
            touchWasDown_ = true;
        } else {
            handleTap(tx, ty, true);
        }
    } else if (touchWasDown_) {
        touchWasDown_  = false;
        lastTouchUpMs_ = nowMs;
    }
}

void UiManager::handleTap(int16_t x, int16_t y, bool isDrag) {
    if (!isDrag && screen_ != Screen::Home && kBackBtnRect.contains(x, y)) {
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
                focusIdx_        = 7;
                homeVolSelected_ = false;
                dirty_ = true;
                return;
            }
            if (isDrag) return;

            if (x < 50 && y >= 19) {
                const int16_t idx = (y - 19) / 44;
                if (idx == 0) goToScreen(Screen::Inputs);
                else if (idx == 1) goToScreen(Screen::Equalizer);
                else if (idx == 2) goToScreen(Screen::Spectrum);
                else if (idx == 3) goToScreen(Screen::Meters);
                else if (idx == 4) goToScreen(Screen::System);
                return;
            }

            if (kHomeMuteRect.contains(x, y)) {
                masterMuted_ = !masterMuted_;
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
                    focusIdx_        = static_cast<int8_t>(i + 1);
                    inputBoxActive_  = static_cast<int8_t>(i);
                    inputSubFocus_   = 0;
                    inputEditTarget_ = InputEditTarget::None;
                    dirty_ = true;
                    return;
                }
                const Rect panHit{static_cast<int16_t>(sx + 4), 170, 64, 28};
                if (panHit.contains(x, y)) {
                    float norm = static_cast<float>(x - (sx + 8)) / 56.0f;
                    if (norm < 0.0f) norm = 0.0f;
                    if (norm > 1.0f) norm = 1.0f;
                    int32_t pan = static_cast<int32_t>(roundf((norm * 2.0f - 1.0f) * 100.0f));
                    if (pan > -8 && pan < 8) pan = 0;  // Soft center detent
                    inputPan_[i]     = static_cast<int8_t>(pan);
                    focusIdx_        = static_cast<int8_t>(i + 1);
                    inputBoxActive_  = static_cast<int8_t>(i);
                    inputSubFocus_   = 1;
                    inputEditTarget_ = InputEditTarget::None;
                    dirty_ = true;
                    return;
                }
                if (!isDrag) {
                    const Rect headerHit{sx, 42, 72, 26};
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
                    const Rect muteHit{static_cast<int16_t>(sx + 5), 202, 62, 26};
                    if (muteHit.contains(x, y)) {
                        inputMuted_[i]   = !inputMuted_[i];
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
                eqFftOverlay_ = !eqFftOverlay_;
                eqInBandBox_  = false;
                focusIdx_     = 1;
                dirty_ = true;
                return;
            }
            if (kEqBypassRect.contains(x, y)) {
                eqBypassed_  = !eqBypassed_;
                eqInBandBox_ = false;
                focusIdx_    = 2;
                dirty_ = true;
                return;
            }
            if (kEqBandDoneRect.contains(x, y) && eqInBandBox_) {
                eqInBandBox_ = false;
                focusIdx_    = static_cast<int8_t>(3 + eqSelectedBand_);
                dirty_ = true;
                return;
            }
            if (kEqTypeBtnRect.contains(x, y)) {
                const uint8_t next = static_cast<uint8_t>(
                    (static_cast<uint8_t>(eqType_[eqSelectedBand_]) + 1u) %
                    static_cast<uint8_t>(EqFilterType::Count));
                eqType_[eqSelectedBand_] = static_cast<EqFilterType>(next);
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
                if (kEqParamTileRects[p].contains(x, y)) {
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
                const Rect pill{static_cast<int16_t>(11 + i * 30), 144, 28, 28};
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
                const Rect pill{static_cast<int16_t>(8 + i * 61), 42, 57, 22};
                if (pill.contains(x, y)) {
                    fftSourceIdx_ = i;
                    focusIdx_     = static_cast<int8_t>(1 + i);
                    dirty_        = true;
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
                focusIdx_         = 1;
                editingBacklight_ = false;
                dirty_            = true;
                return;
            }
            if (!isDrag && kSysAmpResetRect.contains(x, y)) {
                focusIdx_         = 2;
                editingBacklight_ = false;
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

    // 1. CODEC ERR / CODEC ERR! (rightmost, w=67)
    const int16_t dacX = static_cast<int16_t>(rightX - 67);
    drawStatusPill(dacX, y, 67, 14,
                   st.codecError ? "CODEC ERR!" : "CODEC ERR",
                   st.codecError ? COL_RED : COL_CARD,
                   st.codecError ? COL_TEXT : COL_EMERALD,
                   st.codecError ? COL_RED : COL_BORDER);

    // 2. AMP CLIP/OTW / AMP CLIP/OTW! (w=85)
    const int16_t clipX = static_cast<int16_t>(dacX - 88);
    drawStatusPill(clipX, y, 85, 14,
                   st.ampClipOtw ? "AMP CLIP/OTW!" : "AMP CLIP/OTW",
                   st.ampClipOtw ? COL_AMBER : COL_CARD,
                   st.ampClipOtw ? COL_DARK_TEXT : COL_EMERALD,
                   st.ampClipOtw ? COL_AMBER : COL_BORDER);

    // 3. AMP FAULT / AMP FAULT! (w=68)
    const int16_t ampX = static_cast<int16_t>(clipX - 71);
    if (st.ampResetActive) {
        drawStatusPill(ampX, y, 68, 14, "AMP RST", COL_GREEN_FLASH, COL_DARK_TEXT, COL_GREEN_FLASH);
    } else {
        drawStatusPill(ampX, y, 68, 14,
                       st.ampFault ? "AMP FAULT!" : "AMP FAULT",
                       st.ampFault ? COL_RED : COL_CARD,
                       st.ampFault ? COL_TEXT : COL_EMERALD,
                       st.ampFault ? COL_RED : COL_BORDER);
    }
}

void UiManager::drawSubHeader(const char* title, bool backFocused, bool showDefaultBadges) {
    // Row 1 (y=0..18): Consistent top hardware status strip across every page
    g_sprite.fillRect(0, 0, LCD_WIDTH, 38, COL_HEADER);
    g_sprite.setTextDatum(ML_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_HEADER);
    g_sprite.drawString(DEFAULT_DEVICE_NAME, 6, 9, 1);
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
    if (eqBypassed_) return 0.0f;
    float sum = 0.0f;
    constexpr float kLogRange = 3.0f;  // log10(20000 / 20)
    const float f = 20.0f * powf(10.0f, xNorm01 * kLogRange);
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        const EqFilterType ft = eqType_[i];
        const float g  = eqGainDb_[i];
        const float fc = eqFreqHz_[i];
        const float q  = eqQ_[i];
        const float bx = log10f(fc / 20.0f) / kLogRange;

        switch (ft) {
            case EqFilterType::Peak: {
                if (fabsf(g) < 0.05f) break;
                const float sigma = 0.095f / sqrtf(fmaxf(q, 0.1f));
                const float d = (xNorm01 - bx) / sigma;
                sum += g * expf(-0.5f * d * d);
                break;
            }
            case EqFilterType::LowShelf: {
                if (fabsf(g) < 0.05f) break;
                const float slope = 12.0f + 8.0f * fminf(q, 3.0f);
                sum += g / (1.0f + expf((xNorm01 - bx) * slope));
                break;
            }
            case EqFilterType::HighShelf: {
                if (fabsf(g) < 0.05f) break;
                const float slope = 12.0f + 8.0f * fminf(q, 3.0f);
                sum += g / (1.0f + expf(-(xNorm01 - bx) * slope));
                break;
            }
            case EqFilterType::LowPass: {
                const float r = f / fc;
                const float r2 = r * r;
                const float invQ = 1.0f / fmaxf(q, 0.1f);
                const float denom = sqrtf((1.0f - r2) * (1.0f - r2) + (r * invQ) * (r * invQ));
                const float mag = 1.0f / fmaxf(denom, 0.05f);
                sum += 20.0f * log10f(fmaxf(mag, 0.01f));
                break;
            }
            case EqFilterType::HighPass: {
                const float r = fc / f;
                const float r2 = r * r;
                const float invQ = 1.0f / fmaxf(q, 0.1f);
                const float denom = sqrtf((1.0f - r2) * (1.0f - r2) + (r * invQ) * (r * invQ));
                const float mag = 1.0f / fmaxf(denom, 0.05f);
                sum += 20.0f * log10f(fmaxf(mag, 0.01f));
                break;
            }
            case EqFilterType::Notch: {
                const float sigma = 0.045f / sqrtf(fmaxf(q, 0.1f));
                const float d = (xNorm01 - bx) / sigma;
                sum -= 18.0f * expf(-0.5f * d * d);
                break;
            }
            case EqFilterType::AllPass:
            case EqFilterType::Count:
                break;
        }
    }
    if (sum < EQ_GAIN_MIN_DB) sum = EQ_GAIN_MIN_DB;
    if (sum > EQ_GAIN_MAX_DB) sum = EQ_GAIN_MAX_DB;
    return sum;
}

float UiManager::maxEqPreviewBoostDb() const {
    if (eqBypassed_) return 0.0f;
    float peak = 0.0f;
    for (int i = 0; i <= 48; ++i) {
        const float v = evalEqPreviewDb(static_cast<float>(i) / 48.0f);
        if (v > peak) peak = v;
    }
    return peak;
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

    const uint16_t curveCol = eqBypassed_ ? COL_MUTED : COL_EMERALD;
    int16_t prevX = gx;
    int16_t prevY = zeroY;

    for (int16_t dx = 0; dx <= gw; dx += 2) {
        const float xNorm = static_cast<float>(dx) / static_cast<float>(gw);
        const float db = evalEqPreviewDb(xNorm);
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
            const float db = evalEqPreviewDb(xNorm);
            const int16_t by = static_cast<int16_t>(zeroY - (db / EQ_GAIN_MAX_DB) * (static_cast<float>(gh) * 0.44f));
            const bool sel = bandActive && (i == eqSelectedBand_);
            const bool active = !eqBypassed_ &&
                (fabsf(eqGainDb_[i]) > 0.05f ||
                 eqType_[i] == EqFilterType::LowPass ||
                 eqType_[i] == EqFilterType::HighPass ||
                 eqType_[i] == EqFilterType::Notch);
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

void UiManager::drawHomeScreen() {
    // 1. Full-width Top Header Strip (y=0..18 — identical to subpage Row 1)
    g_sprite.fillRect(0, 0, LCD_WIDTH, 19, COL_HEADER);
    g_sprite.setTextDatum(ML_DATUM);
    g_sprite.setTextColor(COL_MUTED, COL_HEADER);
    g_sprite.drawString(DEFAULT_DEVICE_NAME, 6, 9, 1);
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

    for (uint8_t i = 0; i < kInputCount; ++i) {
        const int16_t gx = static_cast<int16_t>(65 + i * 42);
        const bool liveBt = (i == 0 && !inputMuted_[0]);
        const float lvlL  = liveBt ? liveLeftDb_  : kMeterFloorDb;
        const float lvlR  = liveBt ? liveRightDb_ : kMeterFloorDb;
        const float pkL   = liveBt ? peakLeftDb_  : kMeterFloorDb;
        const float pkR   = liveBt ? peakRightDb_ : kMeterFloorDb;

        drawVerticalMeter(gx,      41, 10, 38, lvlL, pkL, COL_TRACK);
        drawVerticalMeter(gx + 12, 41, 10, 38, lvlR, pkR, COL_TRACK);

        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(liveBt ? COL_TEXT : COL_MUTED, COL_CARD);
        g_sprite.drawString(kInputShortNames[i], gx + 11, 86, 1);
    }

    // 4. Center-Bottom Card: Live Mini FFT with tap-to-toggle EQ Curve Overlay
    g_sprite.fillRoundRect(56, 100, 178, 134, 6, COL_CARD);
    g_sprite.drawRoundRect(56, 100, 178, 134, 6, plotFocused ? COL_EMERALD : COL_BORDER);
    if (plotFocused) {
        g_sprite.drawRoundRect(57, 101, 176, 132, 5, COL_EMERALD);
    }

    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(plotFocused ? COL_EMERALD : COL_MUTED, COL_CARD);
    g_sprite.drawString("SPECTRUM OUT", 63, 106, 1);

    constexpr int16_t kGx = 62;
    constexpr int16_t kGy = 119;
    constexpr int16_t kGw = 166;
    constexpr int16_t kGh = 97;
    constexpr float kHomeGridHz[5] = {100.0f, 300.0f, 1000.0f, 3000.0f, 10000.0f};

    for (int r = 1; r <= 3; ++r) {
        g_sprite.drawFastHLine(kGx, static_cast<int16_t>(kGy + (kGh * r) / 4), kGw, COL_TRACK);
    }
    for (int c = 0; c < 5; ++c) {
        const float norm = log10f(kHomeGridHz[c] / 20.0f) / 3.0f;
        const int16_t gxLine = static_cast<int16_t>(kGx + lroundf(norm * static_cast<float>(kGw)));
        g_sprite.drawFastVLine(gxLine, kGy, kGh, COL_TRACK);
    }
    g_sprite.drawFastHLine(kGx, kGy + kGh - 2, kGw, COL_CYAN_DIM);

    if (homeEqOverlay_) {
        drawEqCurvePlot(kGx, kGy, kGw, kGh, false, true);
    } else {
        g_sprite.setTextDatum(MC_DATUM);
        g_sprite.setTextColor(COL_MUTED, COL_CARD);
        g_sprite.drawString("64-Bin FFT", kGx + kGw / 2, kGy + kGh / 2 - 6, 2);
        g_sprite.drawString("DSP Task Pending", kGx + kGw / 2, kGy + kGh / 2 + 12, 1);
    }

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

    drawVerticalMeter(248, kHomeFaderY, 13, kHomeFaderH,
                      masterMuted_ ? kMeterFloorDb : liveLeftDb_,
                      masterMuted_ ? kMeterFloorDb : peakLeftDb_,
                      COL_TRACK);
    drawVerticalMeter(264, kHomeFaderY, 13, kHomeFaderH,
                      masterMuted_ ? kMeterFloorDb : liveRightDb_,
                      masterMuted_ ? kMeterFloorDb : peakRightDb_,
                      COL_TRACK);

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
        } else {
            drawStatusPill(x + 10, 61, 52, 11, "PEND", COL_TRACK, COL_MUTED, COL_BORDER);
        }

        // Vertical Volume Fader + Vertical L/R VU Meters
        const float fNorm = muted ? 0.0f : dbToNorm01(inputVolDb_[i]);
        drawVerticalFader(static_cast<int16_t>(x + 15), 75, 8, 79, fNorm,
                          muted ? COL_RED : COL_EMERALD,
                          volFocus, volEdit);

        const float lvlL = (i == 0 && !muted) ? liveLeftDb_  : kMeterFloorDb;
        const float lvlR = (i == 0 && !muted) ? liveRightDb_ : kMeterFloorDb;
        const float pkL  = (i == 0 && !muted) ? peakLeftDb_  : kMeterFloorDb;
        const float pkR  = (i == 0 && !muted) ? peakRightDb_ : kMeterFloorDb;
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

    const bool fftFocused    = !eqInBandBox_ && (focusIdx_ == 1);
    const bool bypassFocused = !eqInBandBox_ && (focusIdx_ == 2);

    // Frequency response plot area
    g_sprite.fillRoundRect(8, 42, 304, 96, 6, COL_CARD);
    g_sprite.drawRoundRect(8, 42, 304, 96, 6, COL_BORDER);
    drawEqCurvePlot(14, 48, 292, 82, true, false);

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

    char preBuf[28];
    snprintf(preBuf, sizeof(preBuf), "PRE-GAIN: -%.1f dB", maxEqPreviewBoostDb());
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(maxEqPreviewBoostDb() > 0.1f ? COL_AMBER : COL_MUTED, COL_CARD);
    g_sprite.drawString(preBuf, 306, 126, 1);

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
    constexpr int16_t kGy = 76;
    constexpr int16_t kGw = 292;
    constexpr int16_t kGh = 140;
    constexpr float kTickHz[10] = {
        20.0f, 50.0f, 100.0f, 200.0f, 500.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f, 20000.0f
    };
    const char* fTicks[10] = {
        "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k"
    };

    for (int row = 1; row <= 4; ++row) {
        g_sprite.drawFastHLine(kGx, static_cast<int16_t>(kGy + (kGh * row) / 5), kGw, COL_TRACK);
    }
    for (int i = 1; i <= 8; ++i) {
        const float norm = log10f(kTickHz[i] / 20.0f) / 3.0f;
        const int16_t gxLine = static_cast<int16_t>(kGx + lroundf(norm * static_cast<float>(kGw)));
        g_sprite.drawFastVLine(gxLine, kGy, kGh, COL_TRACK);
    }

    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(COL_TEXT, COL_CARD);
    g_sprite.drawString("AudioRealFFT (2048-pt @ 48 kHz)", 160, 138, 2);
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.drawString("64 Log Frequency Bins - Task Pending", 160, 158, 1);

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
    const char* labels[5] = {"BT", "ANA", "USB", "SPD", "OUT"};
    const bool  live[5]   = {true, false, false, false, true};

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

        const float lvlL = live[i] ? liveLeftDb_  : kMeterFloorDb;
        const float lvlR = live[i] ? liveRightDb_ : kMeterFloorDb;
        const float pkL  = live[i] ? peakLeftDb_  : kMeterFloorDb;
        const float pkR  = live[i] ? peakRightDb_ : kMeterFloorDb;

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
            g_sprite.setTextColor(COL_MUTED, COL_CARD);
            g_sprite.drawString("PEND", x + w / 2, 221, 1);
        }
    }
}

void UiManager::drawSystemScreen() {
    drawSubHeader("System / Status", focusIdx_ == 0, true);

    const BoardStatus st = hw_->status();
    const uint32_t nowMs = millis();

    // Side-by-Side 60 s Rolling CPU (CPU0 / CPU1) & RAM (INT SRAM / EXT PSRAM) Graphs
    g_sprite.fillRoundRect(8, 42, 149, 104, 6, COL_CARD);
    g_sprite.drawRoundRect(8, 42, 149, 104, 6, COL_BORDER);

    char c0Buf[14], c1Buf[14];
    snprintf(c0Buf, sizeof(c0Buf), "CPU0:%u%%", static_cast<unsigned>(cpu0Pct_));
    snprintf(c1Buf, sizeof(c1Buf), "CPU1:%u%%", static_cast<unsigned>(cpu1Pct_));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(c0Buf, 14, 47, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(COL_EMERALD, COL_CARD);
    g_sprite.drawString(c1Buf, 151, 47, 1);

    drawSparklineGraph(14, 59, 137, 81,
                       cpu1Hist_, COL_EMERALD, COL_EMERALD_DIM,
                       cpu0Hist_, COL_CYAN);

    // Shared INT SRAM + EXT PSRAM graph
    g_sprite.fillRoundRect(163, 42, 149, 104, 6, COL_CARD);
    g_sprite.drawRoundRect(163, 42, 149, 104, 6, COL_BORDER);

    char srBuf[16], psBuf[16];
    snprintf(srBuf, sizeof(srBuf), "INT SRAM:%u%%", static_cast<unsigned>(sramUsedPct_));
    snprintf(psBuf, sizeof(psBuf), "EXT PSRAM:%u%%", static_cast<unsigned>(psramUsedPct_));
    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(COL_AMBER, COL_CARD);
    g_sprite.drawString(srBuf, 166, 47, 1);
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString(psBuf, 309, 47, 1);

    drawSparklineGraph(169, 59, 137, 81,
                       sramHist_, COL_AMBER, COL_AMBER_DIM,
                       psramHist_, COL_CYAN);

    // LCD Backlight Control: unselected focus -> emerald outline; selected/editing -> solid emerald fill
    const bool blFocused = (focusIdx_ == 1);
    const uint16_t blBg  = editingBacklight_ ? COL_EMERALD : COL_CARD;
    const uint16_t blFg  = editingBacklight_ ? COL_DARK_TEXT : (blFocused ? COL_EMERALD : COL_TEXT);
    g_sprite.fillRoundRect(8, 152, 304, 38, 6, blBg);
    if (!editingBacklight_) {
        g_sprite.drawRoundRect(8, 152, 304, 38, 6, blFocused ? COL_EMERALD : COL_BORDER);
        if (blFocused) {
            g_sprite.drawRoundRect(9, 153, 302, 36, 5, COL_EMERALD);
        }
    }

    g_sprite.setTextDatum(TL_DATUM);
    g_sprite.setTextColor(blFg, blBg);
    g_sprite.drawString(editingBacklight_ ? "LCD Backlight (Turn to adjust)" : "LCD Backlight (32 kHz PWM)",
                        16, 157, 1);

    char blStr[8];
    snprintf(blStr, sizeof(blStr), "%u%%", static_cast<unsigned>(backlightPct_));
    g_sprite.setTextDatum(TR_DATUM);
    g_sprite.setTextColor(editingBacklight_ ? COL_DARK_TEXT : COL_EMERALD, blBg);
    g_sprite.drawString(blStr, 304, 157, 1);

    drawHorizontalSlider(16, 173, 288, 9, static_cast<float>(backlightPct_) / 100.0f,
                         editingBacklight_ ? COL_TEXT : COL_EMERALD,
                         blFocused, editingBacklight_);

    // Bottom Action Row: AMP RESET (brief green flash on press) + Wi-Fi IP Address & Uptime Box
    const bool rstFocused = (focusIdx_ == 2);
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

    // Wi-Fi IP Address & Uptime box (moved from header; PSRAM now shared with SRAM graph)
    g_sprite.fillRoundRect(163, 196, 149, 38, 6, COL_CARD);
    g_sprite.drawRoundRect(163, 196, 149, 38, 6, COL_BORDER);
    const uint32_t upSec = nowMs / 1000u;
    char upBuf[32];
    snprintf(upBuf, sizeof(upBuf), "Up %02lu:%02lu - %s",
             static_cast<unsigned long>(upSec / 60u),
             static_cast<unsigned long>(upSec % 60u),
             "WiFi Pend");
    g_sprite.setTextDatum(MC_DATUM);
    g_sprite.setTextColor(COL_CYAN, COL_CARD);
    g_sprite.drawString("IP: WiFi Pending", 237, 209, 1);
    g_sprite.setTextColor(COL_MUTED, COL_CARD);
    g_sprite.drawString(upBuf, 237, 223, 1);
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
}
