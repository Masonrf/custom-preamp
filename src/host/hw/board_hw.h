#pragma once

#include <stdint.h>

struct BoardStatus {
    bool ampFault;          // FAULTn asserted (LOW)
    bool ampClipOtw;        // CLIP/OTWn asserted (LOW)
    bool codecError;        // Codec error latch asserted (HIGH)
    bool analogJack;        // Analog jack inserted (HIGH)
    bool ampResetActive;    // RESETn currently held LOW for reset pulse
    bool ampResetCooldown;  // 60 s fault lockout active
};

class BoardHw {
public:
    // Must be called immediately at boot before I2S/LCD initialization.
    void initSafeBootGpios();

    // Initializes rotary encoder (PCNT full-quad, no internal pull-ups) and Bounce2 switch.
    bool beginEncoder();

    // Waits AMP_STARTUP_SETTLE_MS and releases PIN_AMP_RESET_N HIGH.
    void releaseAmplifierAfterStartup();

    // Immediately initiates a 250 ms RESETn LOW pulse and clears auto-reset lockout.
    void triggerManualAmpReset();

    // Polls encoder, button, hardware status pins, and non-blocking amp fault auto-reset FSM.
    // Call regularly from Core 0.
    void update();

    // Returns signed detent clicks since last call (+ = clockwise).
    int32_t consumeEncoderDelta();

    // Returns true once per debounced encoder button press (falling edge).
    bool consumeButtonPressed();

    BoardStatus status() const { return status_; }

private:
    enum class AmpState : uint8_t {
        InBootReset,
        Normal,
        ResetPulseLow,
        RetryWait,
        Cooldown,
    };

    void beginAmpResetPulse(uint32_t nowMs);
    void pollStatusPins();
    void updateAmpFsm(uint32_t nowMs);

    BoardStatus status_{};
    AmpState    ampState_             = AmpState::InBootReset;
    uint32_t    ampStateTimestampMs_  = 0;
    uint32_t    lastFaultClearedMs_   = 0;
    bool        hadPriorFault_        = false;
    uint8_t     retryCount_           = 0;
    int64_t     lastDetentCount_      = 0;
    int32_t     pendingDelta_         = 0;
    bool        pendingButtonPress_   = false;
    bool        encoderReady_         = false;
};
