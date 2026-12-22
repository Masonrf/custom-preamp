#pragma once

#include <stdint.h>

// ESP32-Host (ESP32-S3-WROOM-1U-N16R8 / N8R2) GPIO Pin Definitions
// Matches the hardware pinout in README.md.
//
// Reserved / Do NOT assign in firmware:
//   GPIO  0 : BOOTMODE hardware strap (external pull-up; HIGH = SPI boot, LOW = download)
//   N16R8 (Octal OPI PSRAM, default):
//     GPIO 35, 36, 37 : Reserved for Octal PSRAM (internal / NC); SPDIF/LCD use GPIO 3, 46, 45
//   N8R2 (Quad QSPI PSRAM, -DPREAMP_HOST_N8R2=1):
//     GPIO 35, 36, 37 : Free — used for original SPDIF (35), LCD reset n (36), LCD RS (37)
//     GPIO  3, 45, 46 : Unmodified hardware straps (JTAGMODE, SPIMODE, BOOTMODE2)

// --- TI TAC5242 Codec (I2S_NUM_0, full-duplex RXTX_MODE leader) ---
constexpr int PIN_CODEC_ERR        = 4;   // Input, active HIGH (driven by error latch; no internal pull)
constexpr int PIN_CODEC_I2S_BCLK   = 5;   // Output (external pull-up; no internal pull)
constexpr int PIN_CODEC_I2S_WCLK   = 6;   // Output (external pull-up; no internal pull)
constexpr int PIN_CODEC_I2S_DOUT   = 7;   // Output (external pull-up; no internal pull)
constexpr int PIN_CODEC_I2S_DIN    = 15;  // Input  (external pull-up; no internal pull)

// --- Bluetooth Coprocessor I2S (I2S_NUM_1, leader RX) ---
constexpr int PIN_BT_I2S_BCLK      = 16;  // Output (no internal pull)
constexpr int PIN_BT_I2S_WCLK      = 17;  // Output (no internal pull)
constexpr int PIN_BT_I2S_DIN       = 18;  // Input  (driven by ESP32-BT; no internal pull)
constexpr int PIN_BT_I2S_DOUT      = 8;   // Output (unused: drive LOW at boot; do not assign to I2S1 TX)

// --- USB OTG Audio (TinyUSB / USBStream) ---
constexpr int PIN_USB_DM           = 19;  // Bidirectional (differential pair; never enable internal pulls)
constexpr int PIN_USB_DP           = 20;  // Bidirectional (differential pair; never enable internal pulls)

// --- S/PDIF Digital Input (RMT peripheral) ---
#if defined(PREAMP_HOST_N8R2)
constexpr int PIN_SPDIF_IN         = 35;  // Input (external pull-up; original N8R2 Quad PSRAM pin)
#else
constexpr int PIN_SPDIF_IN         = 3;   // Input (external pull-up; JTAGMODE strap ignored when EFUSE=0)
#endif

// --- LCD Display (ILI9341V, 4-line SPI on FSPI / SPI2) ---
constexpr int PIN_LCD_CS           = 10;  // Output, active LOW (no internal pull)
constexpr int PIN_LCD_MOSI         = 11;  // Output (no internal pull)
constexpr int PIN_LCD_SCLK         = 12;  // Output (no internal pull)
constexpr int PIN_LCD_MISO         = 13;  // Input  (no internal pull)
#if defined(PREAMP_HOST_N8R2)
constexpr int PIN_LCD_RS           = 37;  // Output, D/C (external pull-down; original N8R2 Quad PSRAM pin)
constexpr int PIN_LCD_RST          = 36;  // Output, active LOW (external pull-down; original N8R2 Quad PSRAM pin)
#else
constexpr int PIN_LCD_RS           = 45;  // Output, D/C (external pull-down; SPIMODE strap; no internal pull)
constexpr int PIN_LCD_RST          = 46;  // Output, active LOW (external pull-down; BOOTMODE2 strap; no internal pull)
#endif
constexpr int PIN_LCD_BL           = 38;  // Output, active HIGH PWM (external pull-down; no internal pull)

// --- Capacitive Touch Panel (FT6336G, I2C @ 400 kHz, addr 0x38) ---
constexpr int PIN_CTP_RST          = 14;  // Output, active LOW (external pull-down; no internal pull)
constexpr int PIN_CTP_INT          = 21;  // Input,  active LOW (external pull-up; no internal pull)
constexpr int PIN_CTP_SCL          = 47;  // Output, I2C SCL (external pull-up; no internal pull)
constexpr int PIN_CTP_SDA          = 48;  // Bidirectional, I2C SDA (external pull-up; no internal pull)

// --- Rotary Encoder (all lines have external pull-ups; disable internal pulls) ---
constexpr int PIN_ENC_B            = 1;   // Input (external pull-up; no internal pull)
constexpr int PIN_ENC_A            = 2;   // Input (external pull-up; no internal pull)
constexpr int PIN_ENC_SW           = 9;   // Input, active LOW (external pull-up; no internal pull)

// --- Amplifier Control / Status & Analog Jack Detect ---
constexpr int PIN_AMP_FAULT_N      = 39;  // Input,  active LOW (external pull-up; no internal pull)
constexpr int PIN_ANALOG_JACK_DET  = 40;  // Input,  active HIGH (enable INTERNAL pull-down; no external pull)
constexpr int PIN_AMP_CLIP_OTW_N   = 41;  // Input,  active LOW (external pull-up; no internal pull)
constexpr int PIN_AMP_RESET_N      = 42;  // Output, active LOW (external pull-down; drive LOW immediately at boot)
