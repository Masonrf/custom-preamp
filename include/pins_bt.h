#pragma once

#include <stdint.h>

// ESP32-BT (ESP32-WROOM-32UE-N16) GPIO Pin Definitions
// Matches the hardware pinout in README.md.
//
// Hardware Straps (do NOT override; no internal pulls):
//   GPIO  0 : BOOTMODE (external pull-up; HIGH = SPI boot, LOW = download)
//   GPIO  2 : BOOTMODE2 (external pull-down; LOW required for serial download)
//   GPIO  5 : SDIO_TIMING (external pull-up)
//   GPIO 12 : BOOTMODE_MTDI (external pull-down; LOW = 3.3 V flash)
//   GPIO 15 : BOOTMODE_MTDO (external pull-up; HIGH = boot log enabled)
//   GPIO 16 : PSRAM_RSVD_PU (external pull-up)

constexpr int PIN_BT_LED           = 23;  // Output, heartbeat LED (no internal pull)
constexpr int PIN_BT_I2S_BCLK      = 25;  // Input,  driven by Host I2S leader (no internal pull)
constexpr int PIN_BT_I2S_WCLK      = 26;  // Input,  driven by Host I2S leader (no internal pull)
constexpr int PIN_BT_I2S_DOUT      = 27;  // Output, I2S TX to Host (no internal pull)
constexpr int PIN_BT_I2S_DIN       = 14;  // Input,  unused (enable INTERNAL pull-down; Host GPIO 8 driven LOW)
