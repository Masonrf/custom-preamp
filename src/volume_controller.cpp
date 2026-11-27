#include "volume_controller.h"

#include <Arduino.h>
#include "pins.h"

namespace {

constexpr uint8_t MIN_VOLUME_PERCENT = 0;
constexpr uint8_t MAX_VOLUME_PERCENT = 100;
constexpr uint8_t VOLUME_STEP_PERCENT = 2;
constexpr uint32_t SWITCH_DEBOUNCE_MS = 30;
constexpr int8_t ENCODER_TRANSITIONS[16] = {
    0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

}  // namespace

bool VolumeController::begin(AudioStream &output, const AudioInfo &audio_info) {
  volume_stream.setOutput(output);
  if (!volume_stream.begin(audio_info)) {
    return false;
  }
  volume_stream.setVolumeControl(volume_control);
  if (!updateStreamVolume()) {
    return false;
  }

  pinMode(pins::S3_ENCODER_B, INPUT_PULLUP);
  pinMode(pins::S3_ENCODER_A, INPUT_PULLUP);
  pinMode(pins::S3_ENCODER_SWITCH, INPUT_PULLUP);
  previous_encoder_state = readEncoderState();
  previous_switch_state = digitalRead(pins::S3_ENCODER_SWITCH) == HIGH;
  debounced_switch_state = previous_switch_state;
  switch_state_changed_ms = millis();
  return true;
}

void VolumeController::loop() {
  const uint8_t previous_state = previous_encoder_state;
  const uint8_t encoder_state = readEncoderState();
  const uint8_t transition_index =
      static_cast<uint8_t>((previous_state << 2) | encoder_state);
  const int8_t transition = ENCODER_TRANSITIONS[transition_index];
  previous_encoder_state = encoder_state;

  if (transition == 0 && encoder_state != previous_state) {
    encoder_transition_count = 0;
  } else if (transition != 0) {
    encoder_transition_count += transition;
    if (encoder_transition_count >= 4) {
      if (!setVolumePercent(
              volume_percent + VOLUME_STEP_PERCENT > MAX_VOLUME_PERCENT
                  ? MAX_VOLUME_PERCENT
                  : volume_percent + VOLUME_STEP_PERCENT)) {
        Serial.println("Failed to update audio volume");
      }
      encoder_transition_count = 0;
    } else if (encoder_transition_count <= -4) {
      if (!setVolumePercent(
              volume_percent < VOLUME_STEP_PERCENT
                  ? MIN_VOLUME_PERCENT
                  : volume_percent - VOLUME_STEP_PERCENT)) {
        Serial.println("Failed to update audio volume");
      }
      encoder_transition_count = 0;
    }
  }

  const bool switch_state = digitalRead(pins::S3_ENCODER_SWITCH) == HIGH;
  if (switch_state != previous_switch_state) {
    previous_switch_state = switch_state;
    switch_state_changed_ms = millis();
  }
  if (switch_state != debounced_switch_state &&
      millis() - switch_state_changed_ms >= SWITCH_DEBOUNCE_MS) {
    debounced_switch_state = switch_state;
    if (!debounced_switch_state) {
      if (!setMuted(!muted_state)) {
        Serial.println("Failed to update audio mute state");
      }
    }
  }
}

size_t VolumeController::write(const uint8_t *data, size_t length) {
  return volume_stream.write(data, length);
}

bool VolumeController::setVolumePercent(uint8_t value) {
  volume_percent =
      value > MAX_VOLUME_PERCENT ? MAX_VOLUME_PERCENT : value;
  return updateStreamVolume();
}

bool VolumeController::setMuted(bool value) {
  muted_state = value;
  return updateStreamVolume();
}

uint8_t VolumeController::volumePercent() const { return volume_percent; }

bool VolumeController::muted() const { return muted_state; }

bool VolumeController::updateStreamVolume() {
  const float volume = muted_state ? 0.0f : volume_percent / 100.0f;
  return volume_stream.setVolume(volume);
}

uint8_t VolumeController::readEncoderState() const {
  const uint8_t encoder_b =
      digitalRead(pins::S3_ENCODER_B) == HIGH ? 1 : 0;
  const uint8_t encoder_a =
      digitalRead(pins::S3_ENCODER_A) == HIGH ? 1 : 0;
  return static_cast<uint8_t>((encoder_b << 1) | encoder_a);
}
