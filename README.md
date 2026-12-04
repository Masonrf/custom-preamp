# Preamp ESP32

Clean PlatformIO workspace for the preamp ESP32-S3 main controller and ESP32 Bluetooth coprocessor.

## Environments

- `esp32-host`: ESP32-S3 host firmware using custom board [`boards/preamp_board_host.json`](boards/preamp_board_host.json) (`src/host/main.cpp`).
- `esp32-bt`: ESP32 Bluetooth coprocessor firmware using custom board [`boards/preamp_board_bt.json`](boards/preamp_board_bt.json) (`src/bt/main.cpp`).

## Build

```sh
pio run -e esp32-host
pio run -e esp32-bt
```
