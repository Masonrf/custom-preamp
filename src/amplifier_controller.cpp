#include "amplifier_controller.h"

#include "pins.h"

void AmplifierController::begin() {
  pinMode(pins::S3_AMP_FAULT_N, INPUT);
  pinMode(pins::S3_AMP_CLIP_OTW_N, INPUT);
  digitalWrite(pins::S3_AMP_RESET_N, HIGH);
  pinMode(pins::S3_AMP_RESET_N, OUTPUT);
}

void AmplifierController::loop() {
  if (reset_active &&
      millis() - reset_started_ms >= RESET_PULSE_DURATION_MS) {
    digitalWrite(pins::S3_AMP_RESET_N, HIGH);
    reset_active = false;
  }
}

bool AmplifierController::faulted() const {
  return digitalRead(pins::S3_AMP_FAULT_N) == LOW;
}

bool AmplifierController::clippingOrOvertemperature() const {
  return digitalRead(pins::S3_AMP_CLIP_OTW_N) == LOW;
}

bool AmplifierController::resetActive() const { return reset_active; }

bool AmplifierController::requestReset() {
  if (reset_active) {
    return false;
  }
  digitalWrite(pins::S3_AMP_RESET_N, LOW);
  reset_active = true;
  reset_started_ms = millis();
  return true;
}
