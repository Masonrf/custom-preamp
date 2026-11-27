#pragma once

#include <Arduino.h>

class AmplifierController {
 public:
  void begin();
  void loop();

  bool faulted() const;
  bool clippingOrOvertemperature() const;
  bool resetActive() const;
  bool requestReset();

 private:
  static constexpr uint32_t RESET_PULSE_DURATION_MS = 100;

  bool reset_active = false;
  uint32_t reset_started_ms = 0;
};
