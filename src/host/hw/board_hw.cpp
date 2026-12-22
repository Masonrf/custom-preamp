#include "board_hw.h"

#include <Arduino.h>
#include <Bounce2.h>
#include <ESP32Encoder.h>

#include "config.h"
#include "pins_host.h"
#include "settings_store.h"

namespace {

ESP32Encoder g_encoder;
Bounce       g_encButton;

inline uint32_t elapsedSince(uint32_t nowMs, uint32_t sinceMs) {
    const int32_t diff = static_cast<int32_t>(nowMs - sinceMs);
    return (diff > 0) ? static_cast<uint32_t>(diff) : 0u;
}

}  // namespace

BoardHw::BoardHw() {
    mutex_ = xSemaphoreCreateMutexStatic(&mutexBuf_);
}

void BoardHw::lock() const {
    if (mutex_ != nullptr) {
        xSemaphoreTake(mutex_, portMAX_DELAY);
    }
}

void BoardHw::unlock() const {
    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

void BoardHw::initSafeBootGpios() {
    // Hold amplifier safely in reset until codec I2S clocks are running
    pinMode(PIN_AMP_RESET_N, OUTPUT);
    digitalWrite(PIN_AMP_RESET_N, LOW);
    ampState_           = AmpState::InBootReset;
    status_.ampInReset  = true;
    status_.ampStandby  = false;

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

void BoardHw::completeStartupSequence() {
    delay(AMP_STARTUP_SETTLE_MS);
    const uint32_t nowMs = millis();

    if (ampOffDelaySec_ == 0u) {
        // Standby disabled ("Never"): release amplifier ON immediately after startup settle
        releaseAmpToNormal(nowMs, "startup (standby=Never)");
        delay(10);
        pollStatusPins();
        Serial.printf("[AMP] Startup settle complete (%lu ms); AMP ON (FAULT=%d, CLIP_OTW=%d, CODEC_ERR=%d, JACK=%d)\n",
                      static_cast<unsigned long>(AMP_STARTUP_SETTLE_MS),
                      status_.ampFault ? 1 : 0,
                      status_.ampClipOtw ? 1 : 0,
                      status_.codecError ? 1 : 0,
                      status_.analogJack ? 1 : 0);
    } else {
        // Default: keep amplifier safely in reset (AMP OFF) until audio is detected
        digitalWrite(PIN_AMP_RESET_N, LOW);
        ampState_                = AmpState::StandbyReset;
        ampStateTimestampMs_     = nowMs;
        audioOnTimerActive_      = false;
        status_.ampInReset       = true;
        status_.ampStandby       = true;
        status_.ampResetActive   = false;
        status_.ampResetCooldown = false;

        const bool rawFault = (digitalRead(PIN_AMP_FAULT_N) == LOW);
        pollStatusPins();

        Serial.printf("[AMP] Startup settle complete (%lu ms); holding RESETn LOW -> AMP OFF "
                      "(onDelay=%u ms, offDelay=%u s, rawFAULT=%d, CLIP_OTW=%d, CODEC_ERR=%d, JACK=%d)\n",
                      static_cast<unsigned long>(AMP_STARTUP_SETTLE_MS),
                      static_cast<unsigned>(ampOnDelayMs_),
                      static_cast<unsigned>(ampOffDelaySec_),
                      rawFault ? 1 : 0,
                      status_.ampClipOtw ? 1 : 0,
                      status_.codecError ? 1 : 0,
                      status_.analogJack ? 1 : 0);
    }
}

void BoardHw::triggerManualAmpReset() {
    lock();
    if (ampState_ == AmpState::InBootReset || otaAmpHold_) {
        unlock();
        return;
    }
    const uint32_t nowMs = millis();
    retryCount_          = 0;
    hadPriorFault_       = false;
    lastAudioDetectedMs_ = nowMs;
    beginAmpResetPulse(nowMs);
    manualResetSeq_.fetch_add(1u, std::memory_order_release);
    unlock();
    Serial.println("[AMP] Manual RESETn pulse triggered (250 ms LOW -> AMP ON)");
}

void BoardHw::setOtaAmpHold(bool hold) {
    lock();
    otaAmpHold_ = hold;
    if (hold) {
        enterStandbyReset(millis(), "OTA flash safety hold");
    } else if (ampState_ == AmpState::StandbyReset && ampOffDelaySec_ == 0u) {
        releaseAmpToNormal(millis(), "OTA hold released (standby=Never)");
    }
    unlock();
}

void BoardHw::setAudioDetected(bool detected, uint8_t sourceMask) {
    lock();
    audioDetected_          = detected;
    audioSourceMask_        = sourceMask;
    status_.audioDetected   = detected;
    status_.audioSourceMask = sourceMask;
    unlock();
}

void BoardHw::setAmpOnDelayMs(uint16_t ms) {
    lock();
    ampOnDelayMs_ = SettingsStore::clampAmpOnDelayMs(ms);
    unlock();
}

void BoardHw::setAmpOffDelaySec(uint16_t sec) {
    const uint16_t clamped = SettingsStore::clampAmpOffDelaySec(sec);
    lock();
    if (clamped == ampOffDelaySec_) {
        unlock();
        return;
    }
    ampOffDelaySec_ = clamped;

    const uint32_t nowMs = millis();
    if (!otaAmpHold_ && ampState_ == AmpState::StandbyReset && ampOffDelaySec_ == 0u) {
        releaseAmpToNormal(nowMs, "standby disabled (Never)");
    } else if (ampState_ == AmpState::Normal && ampOffDelaySec_ > 0u) {
        // Restart silence countdown cleanly when user adjusts the timeout
        lastAudioDetectedMs_ = nowMs;
    }
    unlock();
}

uint16_t BoardHw::ampOnDelayMs() const {
    lock();
    const uint16_t v = ampOnDelayMs_;
    unlock();
    return v;
}

uint16_t BoardHw::ampOffDelaySec() const {
    lock();
    const uint16_t v = ampOffDelaySec_;
    unlock();
    return v;
}

BoardStatus BoardHw::status() const {
    lock();
    const BoardStatus copy = status_;
    unlock();
    return copy;
}

void BoardHw::beginAmpResetPulse(uint32_t nowMs) {
    digitalWrite(PIN_AMP_RESET_N, LOW);
    ampState_                = AmpState::ResetPulseLow;
    ampStateTimestampMs_     = nowMs;
    status_.ampInReset       = true;
    status_.ampStandby       = false;
    status_.ampResetActive   = true;
    status_.ampResetCooldown = false;
}

void BoardHw::enterStandbyReset(uint32_t nowMs, const char* reason) {
    digitalWrite(PIN_AMP_RESET_N, LOW);
    ampState_                = AmpState::StandbyReset;
    ampStateTimestampMs_     = nowMs;
    audioOnTimerActive_      = false;
    retryCount_              = 0;
    hadPriorFault_           = false;
    status_.ampInReset       = true;
    status_.ampStandby       = true;
    status_.ampResetActive   = false;
    status_.ampResetCooldown = false;
    status_.ampFault         = false;
    Serial.printf("[AMP] Entering standby (%s) -> RESETn LOW (AMP OFF)\n", reason);
}

void BoardHw::releaseAmpToNormal(uint32_t nowMs, const char* reason) {
    digitalWrite(PIN_AMP_RESET_N, HIGH);
    ampState_                = AmpState::Normal;
    ampStateTimestampMs_     = nowMs;
    lastAudioDetectedMs_     = nowMs;
    audioOnTimerActive_      = false;
    status_.ampInReset       = false;
    status_.ampStandby       = false;
    status_.ampResetActive   = false;
    status_.ampResetCooldown = false;
    Serial.printf("[AMP] Releasing RESETn HIGH (%s) -> AMP ON\n", reason);
}

void BoardHw::pollStatusPins() {
    const bool rawFault = (digitalRead(PIN_AMP_FAULT_N) == LOW);
    // Mask FAULTn while intentionally holding the amp in boot/standby reset
    status_.ampFault   = (ampState_ == AmpState::InBootReset || ampState_ == AmpState::StandbyReset)
                             ? false
                             : rawFault;
    status_.ampClipOtw = (digitalRead(PIN_AMP_CLIP_OTW_N) == LOW);
    status_.codecError = (digitalRead(PIN_CODEC_ERR) == HIGH);
    status_.analogJack = (digitalRead(PIN_ANALOG_JACK_DET) == HIGH);
}

void BoardHw::updateAmpFsm(uint32_t nowMs) {
    if (ampState_ == AmpState::InBootReset || otaAmpHold_) {
        return;
    }

    switch (ampState_) {
        case AmpState::StandbyReset:
            if (ampOffDelaySec_ == 0u) {
                releaseAmpToNormal(nowMs, "standby=Never");
                break;
            }
            if (audioDetected_) {
                if (!audioOnTimerActive_) {
                    audioOnTimerActive_   = true;
                    audioDetectedSinceMs_ = nowMs;
                }
                if (elapsedSince(nowMs, audioDetectedSinceMs_) >= ampOnDelayMs_) {
                    char reason[48];
                    snprintf(reason, sizeof(reason), "audio src=0x%02X >= %u ms",
                             static_cast<unsigned>(audioSourceMask_),
                             static_cast<unsigned>(ampOnDelayMs_));
                    releaseAmpToNormal(nowMs, reason);
                }
            } else {
                audioOnTimerActive_ = false;
            }
            break;

        case AmpState::Normal:
            if (audioDetected_) {
                lastAudioDetectedMs_ = nowMs;
            }

            if (status_.ampFault) {
                if (hadPriorFault_ &&
                    elapsedSince(nowMs, lastFaultClearedMs_) < AMP_FAULT_WINDOW_MS) {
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
                break;
            }

            if (ampOffDelaySec_ > 0u && !audioDetected_) {
                const uint32_t offDelayMs = static_cast<uint32_t>(ampOffDelaySec_) * 1000u;
                if (elapsedSince(nowMs, lastAudioDetectedMs_) >= offDelayMs) {
                    char reason[40];
                    snprintf(reason, sizeof(reason), "no audio for %u s",
                             static_cast<unsigned>(ampOffDelaySec_));
                    enterStandbyReset(nowMs, reason);
                }
            }
            break;

        case AmpState::ResetPulseLow:
            if (elapsedSince(nowMs, ampStateTimestampMs_) >= AMP_RESET_PULSE_MS) {
                digitalWrite(PIN_AMP_RESET_N, HIGH);
                status_.ampInReset     = false;
                status_.ampResetActive = false;
                ampState_              = AmpState::RetryWait;
                ampStateTimestampMs_   = nowMs;
            }
            break;

        case AmpState::RetryWait: {
            if (audioDetected_) {
                lastAudioDetectedMs_ = nowMs;
            }
            // Wait remainder of the 1 s retry period after releasing RESETn HIGH
            const uint32_t waitMs = AMP_RESET_RETRY_PERIOD_MS - AMP_RESET_PULSE_MS;
            if (elapsedSince(nowMs, ampStateTimestampMs_) >= waitMs) {
                if (!status_.ampFault) {
                    ampState_            = AmpState::Normal;
                    lastFaultClearedMs_  = nowMs;
                    lastAudioDetectedMs_ = nowMs;
                    hadPriorFault_       = (retryCount_ > 0);
                    retryCount_          = 0;
                    Serial.println("[AMP] Amplifier reset complete (FAULT cleared -> AMP ON)");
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
            if (audioDetected_) {
                lastAudioDetectedMs_ = nowMs;
            }
            if (!status_.ampFault) {
                ampState_                = AmpState::Normal;
                status_.ampResetCooldown = false;
                lastFaultClearedMs_      = nowMs;
                lastAudioDetectedMs_     = nowMs;
                hadPriorFault_           = false;
            } else if (elapsedSince(nowMs, ampStateTimestampMs_) >= AMP_RESET_COOLDOWN_MS) {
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

    lock();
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
    unlock();
}

int32_t BoardHw::consumeEncoderDelta() {
    lock();
    const int32_t d = pendingDelta_;
    pendingDelta_   = 0;
    unlock();
    return d;
}

bool BoardHw::consumeButtonPressed() {
    lock();
    const bool p        = pendingButtonPress_;
    pendingButtonPress_ = false;
    unlock();
    return p;
}
