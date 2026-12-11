#include "board_hw.h"

#include <Arduino.h>
#include <Bounce2.h>
#include <ESP32Encoder.h>

#include "config.h"
#include "pins_host.h"

namespace {

ESP32Encoder g_encoder;
Bounce       g_encButton;

}  // namespace

void BoardHw::initSafeBootGpios() {
    // Hold amplifier safely in reset until codec I2S clocks are running
    pinMode(PIN_AMP_RESET_N, OUTPUT);
    digitalWrite(PIN_AMP_RESET_N, LOW);
    ampState_ = AmpState::InBootReset;

    // Keep unused BT I2S DOUT driven LOW (wired to ESP32-BT GPIO 14 with pull-down)
    pinMode(PIN_BT_I2S_DOUT, OUTPUT);
    digitalWrite(PIN_BT_I2S_DOUT, LOW);

    // Keep LCD backlight off until UI initializes LEDC PWM
    pinMode(PIN_LCD_BL, OUTPUT);
    digitalWrite(PIN_LCD_BL, LOW);

    // Status inputs (external pulls on board; do not enable internal pulls)
    pinMode(PIN_CODEC_ERR, INPUT);
    pinMode(PIN_AMP_FAULT_N, INPUT);
    pinMode(PIN_AMP_CLIP_OTW_N, INPUT);

    // Analog jack detect has no external pull; enable internal pull-down
    pinMode(PIN_ANALOG_JACK_DET, INPUT_PULLDOWN);

    // Encoder switch has external pull-up
    pinMode(PIN_ENC_SW, INPUT);
}

bool BoardHw::beginEncoder() {
    // GPIO 1, GPIO 2, and GPIO 9 have external pull-ups: disable internal weak pulls
    ESP32Encoder::useInternalWeakPullResistors = puType::none;
    g_encoder.attachFullQuad(PIN_ENC_A, PIN_ENC_B);
    g_encoder.setFilter(1023);
    g_encoder.clearCount();
    lastDetentCount_ = 0;
    pendingDelta_    = 0;

    g_encButton.attach(PIN_ENC_SW, INPUT);
    g_encButton.interval(ENCODER_SW_DEBOUNCE_MS);
    pendingButtonPress_ = false;
    encoderReady_       = true;

    Serial.printf("[HW] Encoder init: OK (A=%d B=%d SW=%d, full-quad PCNT, %u ms debounce)\n",
                  PIN_ENC_A, PIN_ENC_B, PIN_ENC_SW, ENCODER_SW_DEBOUNCE_MS);
    return true;
}

void BoardHw::releaseAmplifierAfterStartup() {
    delay(AMP_STARTUP_SETTLE_MS);
    digitalWrite(PIN_AMP_RESET_N, HIGH);
    ampState_            = AmpState::Normal;
    ampStateTimestampMs_ = millis();
    delay(10);

    pollStatusPins();
    status_.ampResetActive   = false;
    status_.ampResetCooldown = false;

    Serial.printf("[AMP] Released RESETn after %lu ms settle (FAULT=%d, CLIP_OTW=%d, CODEC_ERR=%d, JACK=%d)\n",
                  static_cast<unsigned long>(AMP_STARTUP_SETTLE_MS),
                  status_.ampFault ? 1 : 0,
                  status_.ampClipOtw ? 1 : 0,
                  status_.codecError ? 1 : 0,
                  status_.analogJack ? 1 : 0);
}

void BoardHw::triggerManualAmpReset() {
    const uint32_t nowMs = millis();
    retryCount_          = 0;
    hadPriorFault_       = false;
    Serial.println("[AMP] Manual RESETn pulse triggered (250 ms LOW)");
    beginAmpResetPulse(nowMs);
}

void BoardHw::beginAmpResetPulse(uint32_t nowMs) {
    digitalWrite(PIN_AMP_RESET_N, LOW);
    ampState_            = AmpState::ResetPulseLow;
    ampStateTimestampMs_ = nowMs;
    status_.ampResetActive   = true;
    status_.ampResetCooldown = false;
}

void BoardHw::pollStatusPins() {
    status_.ampFault   = (digitalRead(PIN_AMP_FAULT_N) == LOW);
    status_.ampClipOtw = (digitalRead(PIN_AMP_CLIP_OTW_N) == LOW);
    status_.codecError = (digitalRead(PIN_CODEC_ERR) == HIGH);
    status_.analogJack = (digitalRead(PIN_ANALOG_JACK_DET) == HIGH);
}

void BoardHw::updateAmpFsm(uint32_t nowMs) {
    if (ampState_ == AmpState::InBootReset) {
        return;
    }

    switch (ampState_) {
        case AmpState::Normal:
            if (status_.ampFault) {
                if (hadPriorFault_ &&
                    static_cast<uint32_t>(nowMs - lastFaultClearedMs_) < AMP_FAULT_WINDOW_MS) {
                    ampState_                = AmpState::Cooldown;
                    ampStateTimestampMs_     = nowMs;
                    retryCount_              = 0;
                    status_.ampResetCooldown = true;
                    Serial.println("[AMP] Fault recurred within 30 s window; entering 60 s cooldown");
                } else {
                    retryCount_ = 1;
                    Serial.printf("[AMP] FAULTn asserted; auto-reset attempt %u/%u\n",
                                  retryCount_, AMP_RESET_MAX_RETRIES);
                    beginAmpResetPulse(nowMs);
                }
            }
            break;

        case AmpState::ResetPulseLow:
            if (static_cast<uint32_t>(nowMs - ampStateTimestampMs_) >= AMP_RESET_PULSE_MS) {
                digitalWrite(PIN_AMP_RESET_N, HIGH);
                status_.ampResetActive = false;
                ampState_              = AmpState::RetryWait;
                ampStateTimestampMs_   = nowMs;
            }
            break;

        case AmpState::RetryWait: {
            // Wait remainder of the 1 s retry period after releasing RESETn HIGH
            const uint32_t waitMs = AMP_RESET_RETRY_PERIOD_MS - AMP_RESET_PULSE_MS;
            if (static_cast<uint32_t>(nowMs - ampStateTimestampMs_) >= waitMs) {
                if (!status_.ampFault) {
                    ampState_            = AmpState::Normal;
                    lastFaultClearedMs_  = nowMs;
                    hadPriorFault_       = (retryCount_ > 0);
                    retryCount_          = 0;
                    Serial.println("[AMP] Amplifier reset complete (FAULT cleared)");
                } else if (retryCount_ > 0 && retryCount_ < AMP_RESET_MAX_RETRIES) {
                    retryCount_++;
                    Serial.printf("[AMP] FAULTn still asserted; auto-reset attempt %u/%u\n",
                                  retryCount_, AMP_RESET_MAX_RETRIES);
                    beginAmpResetPulse(nowMs);
                } else {
                    ampState_                = AmpState::Cooldown;
                    ampStateTimestampMs_     = nowMs;
                    retryCount_              = 0;
                    status_.ampResetCooldown = true;
                    Serial.println("[AMP] Auto-reset retries exhausted; entering 60 s cooldown");
                }
            }
            break;
        }

        case AmpState::Cooldown:
            if (!status_.ampFault) {
                ampState_                = AmpState::Normal;
                status_.ampResetCooldown = false;
                lastFaultClearedMs_      = nowMs;
                hadPriorFault_           = false;
            } else if (static_cast<uint32_t>(nowMs - ampStateTimestampMs_) >= AMP_RESET_COOLDOWN_MS) {
                status_.ampResetCooldown = false;
                retryCount_              = 1;
                Serial.println("[AMP] Cooldown expired; retrying amplifier reset (1/3)");
                beginAmpResetPulse(nowMs);
            }
            break;

        case AmpState::InBootReset:
            break;
    }
}

void BoardHw::update() {
    const uint32_t nowMs = millis();

    if (encoderReady_) {
        // Full quadrature produces 4 counts per mechanical detent
        const int64_t detent = g_encoder.getCount() / 4;
        if (detent != lastDetentCount_) {
            pendingDelta_   += static_cast<int32_t>(detent - lastDetentCount_);
            lastDetentCount_ = detent;
        }

        g_encButton.update();
        if (g_encButton.fell()) {
            pendingButtonPress_ = true;
        }
    }

    pollStatusPins();
    updateAmpFsm(nowMs);
}

int32_t BoardHw::consumeEncoderDelta() {
    const int32_t d = pendingDelta_;
    pendingDelta_   = 0;
    return d;
}

bool BoardHw::consumeButtonPressed() {
    const bool p        = pendingButtonPress_;
    pendingButtonPress_ = false;
    return p;
}
