#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

class DisplayController {
 public:
  bool begin();
  bool setBacklightBrightness(uint8_t brightness);
  bool showAccessPointCredentials(const String &ssid, const String &password,
                                 const String &ip_address);
  void showOutputMeter();
  void setAudioStatus(uint8_t volume_percent, bool muted);
  void recordCodecOutput(const int32_t *samples, size_t count);
  void loop();

 private:
  void drawLayout();
  void drawMeter(size_t channel, float ratio);
  void drawAudioStatus();

  float output_peak_ratios[2] = {0.0f, 0.0f};
  uint8_t volume_percent = 100;
  uint32_t last_draw_ms = 0;
  bool backlight_configured = false;
  bool initialized = false;
  bool showing_access_point_credentials = false;
  bool muted = false;
};
