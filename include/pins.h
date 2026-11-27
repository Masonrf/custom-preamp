#pragma once

#define PREAMP_S3_TFT_CS_PIN 10
#define PREAMP_S3_TFT_MOSI_PIN 11
#define PREAMP_S3_TFT_SCLK_PIN 12
#define PREAMP_S3_TFT_MISO_PIN 13
#define PREAMP_S3_TFT_RESET_PIN 36
#define PREAMP_S3_TFT_RS_PIN 37

#ifdef __cplusplus
namespace pins {

constexpr int BT_I2S_BCLK = 25;
constexpr int BT_I2S_WCLK = 26;
constexpr int BT_I2S_DOUT = 27;
constexpr int BT_I2S_DIN = 14;
constexpr int BT_STATUS_LED = 23;

constexpr int S3_BT_I2S_BCLK = 16;
constexpr int S3_BT_I2S_WCLK = 17;
constexpr int S3_BT_I2S_DOUT = 8;
constexpr int S3_BT_I2S_DIN = 18;

constexpr int S3_CODEC_I2S_BCLK = 5;
constexpr int S3_CODEC_I2S_WCLK = 6;
constexpr int S3_CODEC_I2S_DOUT = 7;
constexpr int S3_CODEC_I2S_DIN = 15;
constexpr int S3_CODEC_JACK_DETECT = 40;
constexpr int S3_AMP_FAULT_N = 39;
constexpr int S3_AMP_CLIP_OTW_N = 41;
constexpr int S3_AMP_RESET_N = 42;

constexpr int S3_TFT_CS = PREAMP_S3_TFT_CS_PIN;
constexpr int S3_TFT_MOSI = PREAMP_S3_TFT_MOSI_PIN;
constexpr int S3_TFT_SCLK = PREAMP_S3_TFT_SCLK_PIN;
constexpr int S3_TFT_MISO = PREAMP_S3_TFT_MISO_PIN;
constexpr int S3_TFT_RESET_N = PREAMP_S3_TFT_RESET_PIN;
constexpr int S3_TFT_RS = PREAMP_S3_TFT_RS_PIN;
constexpr int S3_TFT_BACKLIGHT = 38;

constexpr int S3_TOUCH_RESET_N = 14;
constexpr int S3_TOUCH_INTERRUPT_N = 21;
constexpr int S3_TOUCH_SCL = 47;
constexpr int S3_TOUCH_SDA = 48;

constexpr int S3_ENCODER_B = 1;
constexpr int S3_ENCODER_A = 2;
constexpr int S3_ENCODER_SWITCH = 9;

}  // namespace pins
#endif
