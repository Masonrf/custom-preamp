#pragma once

#include <Arduino.h>
#include "AudioTools.h"
#include <stddef.h>
#include <stdint.h>

class AmplifierController;
class DisplayController;
class VolumeController;

class WebDashboard {
 public:
  void begin(AmplifierController &amplifier, DisplayController &display,
             VolumeController &volume);
  void loop();

  void recordBluetoothInput(const int32_t *samples, size_t count);
  void recordCodecInput(const int32_t *samples, size_t count);
  void recordUsbInput(const int32_t *samples, size_t count);
  void recordCodecOutput(const int32_t *samples, size_t count);

 private:
  struct StereoVolumeMeter {
    bool begin();
    void record(const int32_t *samples, size_t count);
    void snapshot(float peak_dbfs[2], float average_dbfs[2]);

    VolumeMeter meter;
    float peak_ratios[2] = {0.0f, 0.0f};
    float average_ratio_sums[2] = {0.0f, 0.0f};
    uint64_t sample_counts[2] = {0, 0};
  };

  enum class NetworkState {
    CONNECTING_TO_SAVED_NETWORK,
    ACCESS_POINT,
    CONNECTING_FROM_ACCESS_POINT,
    STATION
  };

  void configureRoutes();
  void startAccessPoint();
  void startServer();
  void beginStationConnection(const String &ssid, const String &password,
                              bool fromAccessPoint);
  void serviceNetwork();
  void handleMetrics();
  void handleSaveWifi();
  void handleBacklightBrightness();
  void handleVolume();
  void handleMute();
  void handleAmplifierReset();
  void updateCpuUsage();

  StereoVolumeMeter bluetooth_input_meter;
  StereoVolumeMeter codec_input_meter;
  StereoVolumeMeter usb_input_meter;
  StereoVolumeMeter codec_output_meter;
  AmplifierController *amplifier_controller = nullptr;
  DisplayController *display_controller = nullptr;
  VolumeController *volume_controller = nullptr;
  uint8_t backlight_brightness = 128;
  NetworkState network_state = NetworkState::CONNECTING_TO_SAVED_NETWORK;
  bool routes_configured = false;
  bool server_started = false;
  bool access_point_active = false;
  bool preferences_available = false;
  uint32_t connection_started_ms = 0;
  uint64_t previous_cpu_sample_us = 0;
  uint32_t previous_idle_runtime[2] = {0, 0};
  float cpu_usage_percent = 0.0f;
};
