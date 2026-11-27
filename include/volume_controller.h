#pragma once

#include <AudioTools.h>
#include <stddef.h>
#include <stdint.h>

class VolumeController {
 public:
  bool begin(AudioStream &output, const AudioInfo &audio_info);
  void loop();
  size_t write(const uint8_t *data, size_t length);
  bool setVolumePercent(uint8_t volume_percent);
  bool setMuted(bool muted);
  uint8_t volumePercent() const;
  bool muted() const;

 private:
  bool updateStreamVolume();
  uint8_t readEncoderState() const;

  VolumeStream volume_stream;
  LinearVolumeControl volume_control;
  uint8_t volume_percent = 100;
  uint8_t previous_encoder_state = 0;
  int8_t encoder_transition_count = 0;
  bool muted_state = false;
  bool previous_switch_state = true;
  bool debounced_switch_state = true;
  uint32_t switch_state_changed_ms = 0;
};
