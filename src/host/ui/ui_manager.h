#pragma once

#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "../audio/eq_types.h"
#include "config.h"
#include "../hw/board_hw.h"

class AudioEngine;
class SettingsStore;
class WebManager;

struct UiLiveTelemetry {
    int8_t  meterRms[METER_CHANNEL_COUNT];   // 0..7 inputs L/R, 8..9 output L/R (dBFS)
    int8_t  meterPeak[METER_CHANNEL_COUNT];  // 1 s peak-hold (dBFS)
    uint8_t cpu0Pct;
    uint8_t cpu1Pct;
    uint8_t sramUsedPct;
    uint8_t psramUsedPct;
};

class UiManager {
public:
    UiManager();

    // Initializes TFT_eSPI (ILI9341V), PSRAM full-screen sprite, 32 kHz LEDC backlight PWM,
    // and FT6336G capacitive touch (bb_captouch). Must be called from Core 0.
    bool begin(BoardHw& hw, AudioEngine& audio, SettingsStore& settings);

    // Attaches WebManager so the System screen displays live STA/AP IP status.
    void setWebManager(WebManager* web) { web_ = web; }

    // Launches the Core 0 UI rendering and input polling task.
    bool startTask();

    // Sets user target LCD backlight brightness (5..100%) and persists via NVS debounce.
    void setBacklightPercent(uint8_t percent);
    uint8_t backlightPercent() const { return backlightPct_; }
    bool    isDisplayAwake() const { return displayAwake_; }
    uint8_t cpu0Percent() const { return cpu0Pct_; }
    uint8_t cpu1Percent() const { return cpu1Pct_; }

    // Thread-safe copy of live 10-channel meters (instantaneous + 1 s peak) and CPU/RAM %.
    void readLiveTelemetry(UiLiveTelemetry& out) const;

private:
    static constexpr uint8_t kInputCount = 4;   // BT, Analog, USB, SPDIF
    static constexpr uint8_t kSysHistLen = 60;  // 60 s rolling CPU & SRAM history @ 1 Hz

    enum class EqParam : uint8_t {
        Freq = 0,
        Gain = 1,
        Q    = 2,
    };

    enum class EqEditTarget : uint8_t {
        None = 0,
        Type,
        Freq,
        Gain,
        Q,
    };

    enum class InputEditTarget : uint8_t {
        None = 0,
        Volume,
        Pan,
    };

    enum class SysEditTarget : uint8_t {
        None = 0,
        Backlight,
        AmpOnDelay,
        AmpOffDelay,
    };

    enum class Screen : uint8_t {
        Home = 0,
        Inputs,
        Equalizer,
        Spectrum,
        Meters,
        System,
    };

    static void uiTaskTrampoline(void* arg);
    void taskLoop();

    void updateAudioMeters(uint32_t nowMs);
    void updateFftDisplay(uint32_t nowMs);
    void setFftSourceIdx(uint8_t idx);
    void toggleEqFftOverlay();
    void updateBacklightStandby(uint32_t nowMs, bool audioDetected);
    void applyBacklightPwm(float percent);
    void wakeDisplay(uint32_t nowMs, const char* source);
    void stepAmpOnDelay(int32_t steps);
    void stepAmpOffDelay(int32_t steps);
    void sampleSystemStats(uint32_t nowMs);
    void adjustActiveEqParam(int32_t steps, bool fineStep);
    void pushEqToAudioAndSettings();
    void syncFromExternalState(uint32_t nowMs);
    void publishLiveTelemetry();
    void triggerAmpResetFeedback(uint32_t nowMs);
    void handleEncoder(int32_t delta, bool pressed);
    void handleTouch(uint32_t nowMs);
    void handleTap(int16_t x, int16_t y, bool isDrag);

    void render();
    void renderLiveRegions();
    void renderHomeLiveRegions();
    void renderInputsLiveRegions();
    void renderMetersLiveRegions();
    void renderSystemLiveRegions();
    void snapshotDrawnMeters();
    bool isInputSourceLive(uint8_t idx, const BoardStatus& st) const;
    void drawStatusPill(int16_t x, int16_t y, int16_t w, int16_t h,
                        const char* text, uint16_t bg, uint16_t fg, uint16_t border);
    void drawHwStatusBadges(int16_t rightX, int16_t y);
    void drawSubHeader(const char* title, bool backFocused, bool showDefaultBadges);
    void drawSidebarIcon(uint8_t idx, int16_t cx, int16_t cy, uint16_t col, uint16_t accentBg);
    void drawVerticalMeter(int16_t x, int16_t y, int16_t w, int16_t h,
                           float levelDb, float peakDb, uint16_t trackCol);
    void drawVerticalFader(int16_t x, int16_t y, int16_t trackW, int16_t h,
                           float norm01, uint16_t fillCol, bool focused, bool editing);
    void drawPanControl(int16_t x, int16_t y, int16_t w, int16_t h,
                        int8_t panPct, bool focused, bool editing);
    void drawHorizontalSlider(int16_t x, int16_t y, int16_t w, int16_t h,
                              float norm01, uint16_t fillCol, bool focused, bool editing);
    void drawEqCurvePlot(int16_t gx, int16_t gy, int16_t gw, int16_t gh,
                         bool showDots, bool overlayOnly);
    void drawFftBars(int16_t gx, int16_t gy, int16_t gw, int16_t gh,
                     uint16_t barCol, uint16_t peakCol, bool drawPeak, float heightScale);
    void drawHomeFftPlot();
    void drawSpectrumFftPlot();
    void drawEqualizerPlotBox();
    void drawSparklineGraph(int16_t x, int16_t y, int16_t w, int16_t h,
                            const uint8_t* primary, uint16_t priCol, uint16_t priFill,
                            const uint8_t* secondary, uint16_t secCol);

    void drawHomeScreen();
    void drawInputsScreen();
    void drawEqualizerScreen();
    void drawSpectrumScreen();
    void drawMetersScreen();
    void drawSystemScreen();

    float evalEqPreviewDb(float xNorm01) const;
    float maxEqPreviewBoostDb() const;

    void goToScreen(Screen next);
    uint8_t focusCountForScreen(Screen s) const;

    BoardHw*        hw_                   = nullptr;
    AudioEngine*    audio_                = nullptr;
    SettingsStore*  settings_             = nullptr;
    WebManager*     web_                  = nullptr;

    mutable StaticSemaphore_t telemMutexBuf_{};
    mutable SemaphoreHandle_t telemMutex_ = nullptr;
    UiLiveTelemetry           liveTelemetry_{};
    uint16_t                  lastSyncedStateRev_   = 0;
    uint32_t                  lastSyncedResetSeq_   = 0;
    char                      deviceName_[33]       = "mason-preamp";
    char                      lastWifiStatusLine_[32] = "IP: WiFi Pending";

    bool            spriteReady_          = false;
    bool            touchReady_           = false;
    bool            backlightReady_       = false;
    uint8_t         backlightPct_         = LCD_BL_DEFAULT_PCT;
    float           appliedBacklightPct_  = static_cast<float>(LCD_BL_DEFAULT_PCT);
    bool            displayAwake_         = true;
    uint32_t        lastDisplayActivityMs_= 0;
    uint32_t        lastBacklightTickMs_  = 0;
    bool            touchWakeSwallow_     = false;
    BoardStatus     lastRenderedStatus_{};
    bool            lastUsbMounted_       = false;
    bool            lastUsbStreaming_     = false;
    bool            lastSpdifLocked_      = false;

    Screen          screen_               = Screen::Home;
    bool            homeVolSelected_      = false; // true only when user presses to select Master Volume
    int8_t          focusIdx_             = 7;     // Default cursor on Home Master Volume slider (unselected)

    // 2-level hierarchical focus & edit state for Inputs / Mixer
    int8_t          inputBoxActive_       = -1;   // -1 = box level, 0..3 = inside channel box
    int8_t          inputSubFocus_        = 0;    // 0=Vol, 1=Pan, 2=Mute, 3=Done
    InputEditTarget inputEditTarget_      = InputEditTarget::None;

    // 2-level hierarchical focus & edit state for Equalizer
    bool            eqInBandBox_          = false;
    int8_t          eqSubFocus_           = 0;    // 0=Type, 1=Freq, 2=Gain, 3=Q, 4=Done
    EqEditTarget    eqEditTarget_         = EqEditTarget::None;
    EqParam         eqActiveParam_        = EqParam::Gain;

    // System edit & visual feedback state
    SysEditTarget   sysEditTarget_        = SysEditTarget::None;
    uint32_t        ampResetFlashUntilMs_ = 0;

    bool            homeEqOverlay_        = false;
    bool            dirty_                = true;
    bool            sysLiveDirty_         = false;
    bool            fftDirty_             = false;

    // Live UI state synchronized bidirectionally with AudioEngine, SettingsStore (NVS), and WebManager
    float           masterVolDb_          = -20.0f;
    bool            masterMuted_          = false;
    float           inputVolDb_[kInputCount] = {0.0f, 0.0f, 0.0f, 0.0f};
    int8_t          inputPan_[kInputCount]   = {0, 0, 0, 0};  // -100 (L) .. 0 (C) .. +100 (R)
    bool            inputMuted_[kInputCount] = {false, false, false, false};
    bool            eqBypassed_           = false;
    bool            eqFftOverlay_         = true;
    uint8_t         eqSelectedBand_       = 0;    // 0..9
    bool            eqEnabled_[EQ_BAND_COUNT] = {
        true, true, true, true, true, true, true, true, true, true
    };
    EqFilterType    eqType_[EQ_BAND_COUNT] = {
        EqFilterType::LowShelf,
        EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak,
        EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak, EqFilterType::Peak,
        EqFilterType::HighShelf,
    };
    float           eqFreqHz_[EQ_BAND_COUNT] = {
        31.5f, 63.0f, 125.0f, 250.0f, 500.0f, 1000.0f, 2000.0f, 4000.0f, 8000.0f, 16000.0f
    };
    float           eqGainDb_[EQ_BAND_COUNT] = {0.0f};
    float           eqQ_[EQ_BAND_COUNT] = {
        0.70f, 1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 0.70f
    };
    uint8_t         fftSourceIdx_         = 4;    // 0..4 (BT, ANA, USB, SPD, OUT)

    // Live stereo meter smoothing & 1 s peak-hold per input + output (driven by AudioEngine)
    float           liveInLeftDb_[kInputCount]  = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           liveInRightDb_[kInputCount] = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           peakInLeftDb_[kInputCount]  = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           peakInRightDb_[kInputCount] = {-80.0f, -80.0f, -80.0f, -80.0f};
    uint32_t        peakInLeftMs_[kInputCount]  = {0};
    uint32_t        peakInRightMs_[kInputCount] = {0};
    bool            sourceDetected_[kInputCount]= {false, false, false, false};
    uint32_t        lastSourceSigMs_[kInputCount] = {0};
    float           liveLeftDb_           = -80.0f;
    float           liveRightDb_          = -80.0f;
    float           peakLeftDb_           = -80.0f;
    float           peakRightDb_          = -80.0f;
    uint32_t        peakLeftTimeMs_       = 0;
    uint32_t        peakRightTimeMs_      = 0;
    uint32_t        lastMeterUpdateMs_    = 0;

    // Last pushed meter values so partial updates skip idle/unchanged meter regions
    float           drawnInLeftDb_[kInputCount]  = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           drawnInRightDb_[kInputCount] = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           drawnInPkL_[kInputCount]     = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           drawnInPkR_[kInputCount]     = {-80.0f, -80.0f, -80.0f, -80.0f};
    float           drawnOutLeftDb_              = -80.0f;
    float           drawnOutRightDb_             = -80.0f;
    float           drawnOutPkL_                 = -80.0f;
    float           drawnOutPkR_                 = -80.0f;

    // Live 64-bin FFT display smoothing & peak caps (read directly from AudioEngine precomputed snapshot)
    float           fftDispDb_[FFT_LOG_BINS]     = {};
    float           fftPeakDb_[FFT_LOG_BINS]     = {};
    int8_t          fftTargetDb_[FFT_LOG_BINS]   = {};
    uint32_t        lastFftFrameSeq_             = 0;
    uint32_t        lastFftUpdateMs_             = 0;
    uint32_t        lastFftPushMs_               = 0;

    // Rolling 1 Hz CPU (Core 0 / Core 1) & RAM (Internal SRAM / PSRAM) telemetry history
    uint8_t         cpu0Hist_[kSysHistLen]  = {0};
    uint8_t         cpu1Hist_[kSysHistLen]  = {0};
    uint8_t         sramHist_[kSysHistLen]  = {0};
    uint8_t         psramHist_[kSysHistLen] = {0};
    uint8_t         sysHistHead_          = 0;
    uint8_t         sysHistCount_         = 0;
    uint8_t         cpu0Pct_              = 0;
    uint8_t         cpu1Pct_              = 0;
    uint8_t         sramUsedPct_          = 0;
    uint8_t         psramUsedPct_         = 0;
    uint64_t        lastSysSampleUs_      = 0;
    uint32_t        lastIdleRun0_         = 0;
    uint32_t        lastIdleRun1_         = 0;
    uint32_t        lastSysTickMs_        = 0;

    // Touch edge / drag tracking
    bool            touchWasDown_         = false;
    uint32_t        lastTouchUpMs_        = 0;
    uint32_t        lastRenderMs_         = 0;
    uint32_t        lastSlowTickMs_       = 0;
    uint32_t        lastExtRedrawMs_      = 0;
    bool            extRedrawPending_     = false;
};
