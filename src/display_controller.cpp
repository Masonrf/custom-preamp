#include "display_controller.h"

#include <math.h>
#include <stdio.h>
#include <Wire.h>
#include <driver/ledc.h>
#include <TFT_eSPI.h>
#include "pins.h"

namespace {

constexpr ledc_mode_t BACKLIGHT_SPEED_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t BACKLIGHT_TIMER = LEDC_TIMER_0;
constexpr ledc_channel_t BACKLIGHT_CHANNEL = LEDC_CHANNEL_0;
constexpr uint32_t BACKLIGHT_PWM_FREQUENCY = 5000;
constexpr ledc_timer_bit_t BACKLIGHT_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t DISPLAY_UPDATE_INTERVAL_MS = 50;
constexpr uint16_t BACKGROUND_COLOR = TFT_BLACK;
constexpr uint16_t TRACK_COLOR = 0x2104;
constexpr uint16_t TEXT_COLOR = 0xFFFF;
constexpr uint16_t MUTED_TEXT_COLOR = 0x7BEF;
constexpr int METER_X = 68;
constexpr int METER_WIDTH = 230;
constexpr int METER_HEIGHT = 20;
constexpr int METER_Y[2] = {58, 112};
constexpr int DISPLAY_WIDTH = 320;
constexpr int DISPLAY_HEIGHT = 240;

TFT_eSPI tft(DISPLAY_WIDTH, DISPLAY_HEIGHT);

float toDbfs(float ratio) {
  if (ratio <= 0.0f) {
    return -120.0f;
  }
  return 20.0f * log10f(fminf(1.0f, ratio));
}

}  // namespace

bool DisplayController::begin() {
  pinMode(pins::S3_TOUCH_RESET_N, OUTPUT);
  digitalWrite(pins::S3_TOUCH_RESET_N, LOW);
  pinMode(pins::S3_TOUCH_INTERRUPT_N, INPUT_PULLUP);
  if (!Wire.begin(pins::S3_TOUCH_SDA, pins::S3_TOUCH_SCL, 400000)) {
    Serial.println("Failed to initialize FT6336G I2C bus");
  }
  delay(10);
  digitalWrite(pins::S3_TOUCH_RESET_N, HIGH);
  delay(200);

  ledc_timer_config_t timer_config = {};
  timer_config.speed_mode = BACKLIGHT_SPEED_MODE;
  timer_config.duty_resolution = BACKLIGHT_PWM_RESOLUTION;
  timer_config.timer_num = BACKLIGHT_TIMER;
  timer_config.freq_hz = BACKLIGHT_PWM_FREQUENCY;
  timer_config.clk_cfg = LEDC_AUTO_CLK;
  const bool timer_configured = ledc_timer_config(&timer_config) == ESP_OK;
  if (!timer_configured) {
    Serial.println("Failed to configure TFT backlight PWM timer");
  } else {
    ledc_channel_config_t channel_config = {};
    channel_config.gpio_num = pins::S3_TFT_BACKLIGHT;
    channel_config.speed_mode = BACKLIGHT_SPEED_MODE;
    channel_config.channel = BACKLIGHT_CHANNEL;
    channel_config.intr_type = LEDC_INTR_DISABLE;
    channel_config.timer_sel = BACKLIGHT_TIMER;
    channel_config.duty = 0;
    channel_config.hpoint = 0;
    if (ledc_channel_config(&channel_config) != ESP_OK) {
      Serial.println("Failed to configure TFT backlight PWM channel");
    } else {
      backlight_configured = true;
    }
  }

  tft.init();
  tft.setRotation(0);
  drawLayout();
  initialized = true;
  return backlight_configured;
}

bool DisplayController::setBacklightBrightness(uint8_t brightness) {
  if (!backlight_configured) {
    return false;
  }
  return ledc_set_duty(BACKLIGHT_SPEED_MODE, BACKLIGHT_CHANNEL, brightness) ==
             ESP_OK &&
         ledc_update_duty(BACKLIGHT_SPEED_MODE, BACKLIGHT_CHANNEL) == ESP_OK;
}

bool DisplayController::showAccessPointCredentials(const String &ssid,
                                                   const String &password,
                                                   const String &ip_address) {
  if (!initialized) {
    return false;
  }

  showing_access_point_credentials = true;
  tft.fillScreen(BACKGROUND_COLOR);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("WI-FI SETUP", 160, 24, 4);
  tft.drawFastHLine(20, 43, 280, TRACK_COLOR);
  tft.setTextColor(MUTED_TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("Connect to this network", 160, 67, 2);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString(ssid, 160, 94, 4);
  tft.setTextColor(MUTED_TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("Password", 160, 127, 2);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString(password, 160, 153, 4);
  tft.setTextColor(MUTED_TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("Then open this address", 160, 190, 2);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString(String("http://") + ip_address + "/", 160, 216, 2);
  return true;
}

void DisplayController::showOutputMeter() {
  if (!initialized) {
    return;
  }
  showing_access_point_credentials = false;
  drawLayout();
}

void DisplayController::setAudioStatus(uint8_t new_volume_percent,
                                       bool new_muted) {
  if (volume_percent == new_volume_percent && muted == new_muted) {
    return;
  }
  volume_percent = new_volume_percent;
  muted = new_muted;
  if (initialized && !showing_access_point_credentials) {
    drawAudioStatus();
  }
}

void DisplayController::recordCodecOutput(const int32_t *samples,
                                          size_t count) {
  count -= count % 2;
  output_peak_ratios[0] = 0.0f;
  output_peak_ratios[1] = 0.0f;
  for (size_t sample = 0; sample < count; sample += 2) {
    for (size_t channel = 0; channel < 2; ++channel) {
      const int64_t value = samples[sample + channel];
      const float ratio =
          static_cast<float>(value < 0 ? -value : value) / 2147483648.0f;
      output_peak_ratios[channel] =
          fmaxf(output_peak_ratios[channel], ratio);
    }
  }
}

void DisplayController::loop() {
  if (!initialized || showing_access_point_credentials ||
      millis() - last_draw_ms < DISPLAY_UPDATE_INTERVAL_MS) {
    return;
  }
  last_draw_ms = millis();
  drawMeter(0, output_peak_ratios[0]);
  drawMeter(1, output_peak_ratios[1]);
}

void DisplayController::drawLayout() {
  tft.fillScreen(BACKGROUND_COLOR);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("CODEC OUTPUT", 160, 20, 4);
  tft.drawFastHLine(20, 40, 280, TRACK_COLOR);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("LEFT", 20, 68, 2);
  tft.drawString("RIGHT", 20, 122, 2);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(MUTED_TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("-60", METER_X, 171, 2);
  tft.drawString("dBFS", 183, 171, 2);
  tft.drawString("0", METER_X + METER_WIDTH, 171, 2);
  tft.drawFastHLine(20, 190, 280, TRACK_COLOR);
  tft.setTextColor(MUTED_TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString("Stereo peak level", 160, 204, 2);
  drawAudioStatus();
}

void DisplayController::drawAudioStatus() {
  tft.fillRect(20, 216, 280, 24, BACKGROUND_COLOR);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(muted ? TFT_RED : TEXT_COLOR, BACKGROUND_COLOR);
  char status[32];
  snprintf(status, sizeof(status), "VOL %u%%  %s",
           static_cast<unsigned int>(volume_percent),
           muted ? "MUTED" : "UNMUTED");
  tft.drawString(status, 160, 228, 2);
}

void DisplayController::drawMeter(size_t channel, float ratio) {
  const int y = METER_Y[channel];
  const float dbfs = toDbfs(ratio);
  const float level = fmaxf(0.0f, fminf(1.0f, (dbfs + 60.0f) / 60.0f));
  const int filled_width = static_cast<int>(level * METER_WIDTH);
  const uint16_t fill_color =
      dbfs >= -3.0f ? TFT_RED : dbfs >= -12.0f ? TFT_YELLOW : TFT_GREEN;

  tft.drawRect(METER_X - 1, y - 1, METER_WIDTH + 2, METER_HEIGHT + 2,
               MUTED_TEXT_COLOR);
  tft.fillRect(METER_X, y, METER_WIDTH, METER_HEIGHT, TRACK_COLOR);
  if (filled_width > 0) {
    tft.fillRect(METER_X, y, filled_width, METER_HEIGHT, fill_color);
  }

  char level_text[16];
  if (dbfs <= -120.0f) {
    snprintf(level_text, sizeof(level_text), "-inf dBFS");
  } else {
    snprintf(level_text, sizeof(level_text), "%.1f dBFS", dbfs);
  }
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TEXT_COLOR, BACKGROUND_COLOR);
  tft.drawString(level_text, METER_X + METER_WIDTH / 2,
                 y + METER_HEIGHT + 12, 2);
}
