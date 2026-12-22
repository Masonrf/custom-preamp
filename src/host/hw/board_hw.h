#pragma once

#include <atomic>
#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "config.h"

struct BoardStatus {
    bool    ampFault;          // FAULTn asserted (LOW) while amplifier is active
    bool    ampClipOtw;        // CLIP/OTWn asserted (LOW)
    bool    codecError;        // Codec error latch asserted (HIGH)
    bool    analogJack;        // Analog jack inserted (HIGH)
    bool    ampInReset;        // PIN_AMP_RESET_N currently held LOW (boot, standby OFF, or reset pulse)
    bool    ampStandby;        // Amplifier intentionally held in standby reset (awaiting audio)
    bool    ampResetActive;    // RESETn currently held LOW for a 250 ms fault/manual reset pulse
    bool    ampResetCooldown;  // 60 s fault lockout active
    bool    audioDetected;     // True when any unmuted/active source currently has audio detected
    uint8_t audioSourceMask;   // Bitmask (AUDIO_SRC_*_BIT) of sources currently detecting audio
};

class BoardHw {
public:
    BoardHw();

    // Must be called immediately at boot before I2S/LCD initialization.
    void initSafeBootGpios();

    // Initializes rotary encoder (PCNT full-quad, no internal pull-ups) and Bounce2 switch.
    bool beginEncoder();

    // Waits AMP_STARTUP_SETTLE_MS after I2S clocks start, then enters StandbyReset (AMP OFF)
    // unless ampOffDelaySec == 0 ("Never"), in which case it releases RESETn HIGH (AMP ON).
    void completeStartupSequence();

    // Immediately initiates a 250 ms RESETn LOW pulse, clears fault lockout, and brings amp ON.
    void triggerManualAmpReset();

    // Forces amplifier safely into RESETn LOW standby during Host OTA SPI-flash writes.
    void setOtaAmpHold(bool hold);

    // Monotonic counter incremented on every manual amp reset (allows LCD flash on Web UI resets).
    uint32_t manualResetSeq() const { return manualResetSeq_.load(std::memory_order_acquire); }

    // Updates audio-detection input from Core 0 (debounced per-source mask).
    void setAudioDetected(bool detected, uint8_t sourceMask);

    // Configurable audio-detect -> amp ON delay (0..10000 ms) and no-audio -> amp OFF delay (0=Never, 10..3600 s).
    void     setAmpOnDelayMs(uint16_t ms);
    void     setAmpOffDelaySec(uint16_t sec);
    uint16_t ampOnDelayMs() const;
    uint16_t ampOffDelaySec() const;

    // Polls encoder, button, hardware status pins, and non-blocking amp standby/fault FSM.
    // Call regularly from Core 0.
    void update();

    // Returns signed detent clicks since last call (+ = clockwise).
    int32_t consumeEncoderDelta();

    // Returns true once per debounced encoder button press (falling edge).
    bool consumeButtonPressed();

    BoardStatus status() const;

private:
    enum class AmpState : uint8_t {
        InBootReset,
        StandbyReset,
        Normal,
        ResetPulseLow,
        RetryWait,
        Cooldown,
    };

    void lock() const;
    void unlock() const;
    void beginAmpResetPulse(uint32_t nowMs);
    void enterStandbyReset(uint32_t nowMs, const char* reason);
    void releaseAmpToNormal(uint32_t nowMs, const char* reason);
    void pollStatusPins();
    void updateAmpFsm(uint32_t nowMs);

    mutable StaticSemaphore_t mutexBuf_{};
    mutable SemaphoreHandle_t mutex_  = nullptr;
    std::atomic<uint32_t>     manualResetSeq_{0};
    BoardStatus               status_{};
    AmpState    ampState_             = AmpState::InBootReset;
    uint32_t    ampStateTimestampMs_  = 0;
    uint32_t    lastFaultClearedMs_   = 0;
    bool        hadPriorFault_        = false;
    uint8_t     retryCount_           = 0;

    // Audio-driven amp wake/standby configuration & timers
    uint16_t    ampOnDelayMs_         = AMP_ON_DELAY_DEFAULT_MS;
    uint16_t    ampOffDelaySec_       = AMP_OFF_DELAY_DEFAULT_SEC;
    bool        audioDetected_        = false;
    uint8_t     audioSourceMask_      = 0;
    bool        audioOnTimerActive_   = false;
    uint32_t    audioDetectedSinceMs_ = 0;
    uint32_t    lastAudioDetectedMs_  = 0;
    bool        otaAmpHold_           = false;

    // Encoder state
    int64_t     lastDetentCount_      = 0;
    int32_t     pendingDelta_         = 0;
    bool        pendingButtonPress_   = false;
    bool        encoderReady_         = false;
};
