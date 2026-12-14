# AI Agent Instructions — Preamp ESP32

See [`README.md`](README.md) for the complete architecture, subsystem specifications, audio block diagram, core assignments, pinouts, and codec configuration.

## Guardrails

* **Do NOT edit files in `.pio/`** (build artifacts and downloaded library dependencies).
* **Do NOT edit files in `boards/`** unless explicit permission is given.
* **Do NOT edit `platformio.ini`** unless explicit permission is given.
* **Do NOT edit pinouts or hardware configurations** in `README.md` (pin tables, codec straps, pull resistor specs).
* **Always keep `README.md` and `AGENTS.md` in sync** whenever architecture, module structure, features, software contracts, or tooling change.
* **Prompt before replacing external library classes with local implementations:** Always use the external library classes explicitly outlined in `README.md` (e.g., `arduino-audio-tools` `USBAudioStream`, `AdaptiveResamplingStream`, `ResampleStream`, `InputMixer`, `VolumeStream`, `I2SStream`, etc.). Always ask the user for confirmation before creating a local implementation instead of using an external library class specified in `README.md`.
* **Prompt before making UI changes & keep `tools/display_ui_preview.html` in sync:** Always ask the user for confirmation before modifying the LCD UI (`src/host/ui/`), unless the user explicitly requested that specific UI change. Whenever any LCD UI layout, visual styling, touch hit area, or rotary-encoder navigation changes, always update [`tools/display_ui_preview.html`](tools/display_ui_preview.html) to stay in sync with the firmware.
* **Core / IDF version:** This workspace builds on `framework-arduinoespressif32 4.x` (ESP-IDF `6.x`). Always use Arduino-ESP32 3.x/4.x APIs (e.g., `ledcAttach()`, not removed 2.x `ledcSetup()` / `ledcAttachPin()`). On `esp32-bt`, keep `#include "esp32-hal-alloc-bt-classic-mem.h"` so `initArduino()` does not release Classic BT controller memory before `A2DPStream::begin()` runs.
* **PSRAM vs. internal SRAM allocation:** With 8 MB Octal PSRAM enabled, large non-real-time UI buffers (such as a full-screen 320x240 RGB565 `TFT_eSprite` at 153.6 KB via `setAttribute(PSRAM_ENABLE, true)`) can live in PSRAM, while Core 1 real-time audio buffers, DMA descriptors, and hot DSP state must remain in internal SRAM.
* **Real-time audio loop safety:** Never perform dynamic heap allocations (`malloc`/`new`/`String`), blocking I/O (I2C/SPI/NVS/Wi-Fi), or heavy locks inside the real-time audio loop on Core 1.

## Build, Upload & Verification Requirements

Compiling alone is **not** sufficient for firmware changes. Unless the user explicitly asks for build-only work (or the board/debugger is disconnected), every firmware change must be **built, flashed to the board, and verified via live UART logs** before reporting completion:

1. **Build:** Compile the target environment (`esp32-host` or `esp32-bt`). Build **both** environments (`pio run`) whenever modifying shared headers in `include/`.
2. **Upload:** Flash the updated image to the board via `tools/pico_debug.py flash host` and/or `tools/pico_debug.py flash bt` (see below).
3. **Verify on hardware:** Immediately capture boot and runtime logs using `tools/pico_debug.py monitor <host|bt|both> --reset --seconds 10` and confirm:
   - Clean boot with no panics, `Guru Meditation Error`, watchdog resets, brownouts, or boot loops.
   - Expected platform health (e.g., ~8 MB Octal PSRAM initialized on `esp32-host`, healthy free internal SRAM).
   - Expected behavior/init output for the feature or fix being changed.
4. **Cross-chip changes:** When changes touch both MCUs or inter-chip interfaces (such as Bluetooth I2S audio), flash **both** `bt` and `host`, then run `tools/pico_debug.py monitor both --reset --seconds 15` so both chips boot together in lockstep.
5. **Log for observability:** Include concise, tagged UART0 boot/init logs (e.g., `[BOOT]`, `[AUDIO]`, `[AMP]`, `[UI]`, `[WEB]`, `[BT]`) when implementing subsystems so autonomous hardware verification over `COM6`/`COM7` is clear and deterministic.
6. **If hardware is unavailable:** If `COM5`–`COM7` cannot be opened or the board is powered off, report the exact failure and explicitly state that upload and hardware verification were not completed.

## PlatformIO & Sandbox Execution

PlatformIO (`pio`) and its toolchains/packages are installed outside this workspace under `~/.platformio` (on Windows: `%USERPROFILE%\.platformio\penv\Scripts\pio.exe`, which may not be on the default `PATH`).

* Running `pio`, PlatformIO's bundled `python.exe`, or serial port access (`COM5`–`COM7`) inside a workspace-restricted sandbox fails with access denied.
* Run `pio` and debugger/serial commands **outside the sandbox**, invoking `%USERPROFILE%\.platformio\penv\Scripts\pio.exe` (or `python.exe`) directly if `pio` is not on `PATH`.

```powershell
$PIO = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"

# Build individual or both environments
& $PIO run -e esp32-host
& $PIO run -e esp32-bt
& $PIO run

# Run unit tests / clean build
& $PIO test
& $PIO run -t clean
```

## Hardware-in-the-Loop Flashing & Testing (Pi Pico Debugger)

This PC is connected to the custom preamp board through a **Raspberry Pi Pico Multi-VCOM Debugger** exposing 3 USB CDC virtual COM ports: 1 GPIO control CLI and 2 USB-to-UART0 bridges (one per ESP32). Use it to build, flash, reset, and capture live UART boot/debug logs autonomously.

### VCOM Mapping (This PC)

| COM Port | Debugger VCOM | Purpose |
| --- | --- | --- |
| **`COM5`** | VCOM 0 | Pi Pico Debugger **GPIO Control CLI** (`115200 8N1`, `DTR=True`) |
| **`COM6`** | VCOM 1 | **ESP32-Host** (`esp32-host`) UART0 — debug logs & firmware upload (`115200` monitor / `460800` upload) |
| **`COM7`** | VCOM 2 | **ESP32-BT** (`esp32-bt`) UART0 — debug logs & firmware upload (`115200` monitor / `460800` upload) |

### Debugger GPIO Mapping (`COM5` CLI) & Open-Drain Rules

All three control signals are **open-drain with external pull-ups on the preamp board**:

| Debugger Channel | Signal | Behavior |
| --- | --- | --- |
| **`CH0`** (`GP6`) | Board `RESET_N` (open-drain, external pull-up) | Pulling LOW resets **both** ESP32-Host and ESP32-BT simultaneously |
| **`CH1`** (`GP7`) | ESP32-Host `BOOTMODE` (`GPIO0`, open-drain, external pull-up) | Pull LOW and pulse `CH0` LOW to put ESP32-Host into UART download mode |
| **`CH2`** (`GP8`) | ESP32-BT `BOOTMODE` (`GPIO0`, open-drain, external pull-up) | Pull LOW and pulse `CH0` LOW to put ESP32-BT into UART download mode |

> **CRITICAL — Open-Drain Safety Rules:**
> - **Assert LOW:** `set <ch> 0`
> - **Release HIGH (via external pull-up):** `mode <ch> in` (high-Z input)
> - **NEVER** run `set <ch> 1`, `toggle`, `mask`, or `pulse` on `CH0`, `CH1`, or `CH2`—those drive push-pull `3.3 V` against external pull-ups / buttons.
> - Sending `reset` on `COM5` safely returns all debugger channels to high-Z `INPUT`.

### Bridge Caveats

1. **DTR must be asserted (`DTR=True`)** on `COM5`, `COM6`, and `COM7`. The Pico TinyUSB CDC bridge discards UART RX bytes while `DTR=False`.
2. **Manual bootloader & post-flash reset (`esptool.cfg`):** `COM6` and `COM7` carry TX/RX only (no DTR/RTS auto-reset circuit). Because `esptool`'s default reset sequence de-asserts `DTR` (which would cause the Pico CDC bridge to drop RX bytes), the repo-root [`esptool.cfg`](esptool.cfg) sets `custom_reset_sequence = D1|W0.05` so `DTR` stays asserted during uploads (`tools/pico_debug.py` also sets `ESPTOOL_CFGFILE`). You still must enter download mode via `COM5` **before** running `pio run -t upload`, and reset the board via `COM5` **after** upload completes to boot the new firmware.
3. **Shared reset (`CH0`):** Resetting either ESP32 resets **both** chips. The other chip boots normally from SPI flash as long as its `BOOTMODE` channel is released (`mode <ch> in`).
4. **Capture early boot logs:** Open `COM6` and/or `COM7` (with `DTR=True`) **before** releasing `CH0` so initial ROM and `setup()` logs are not missed.

### Automated Workflow (`tools/pico_debug.py`)

[`tools/pico_debug.py`](tools/pico_debug.py) automates open-drain control, flashing, and log capture using PlatformIO's bundled Python (which already includes `pyserial`):

```powershell
$PY = "$env:USERPROFILE\.platformio\penv\Scripts\python.exe"

# Check debugger GPIO states and UART bridge counters
& $PY tools\pico_debug.py status

# Build, enter download mode, upload, and reset board (Host or BT)
& $PY tools\pico_debug.py flash host
& $PY tools\pico_debug.py flash bt

# Upload an already-built binary without rebuilding
& $PY tools\pico_debug.py flash host --skip-build

# Reset both ESP32s into normal boot and capture boot/runtime logs
& $PY tools\pico_debug.py monitor host --reset --seconds 10
& $PY tools\pico_debug.py monitor bt --reset --seconds 10
& $PY tools\pico_debug.py monitor both --reset --seconds 15

# Reset board only (normal SPI flash boot on both chips)
& $PY tools\pico_debug.py reset

# Put a single chip into UART download mode manually
& $PY tools\pico_debug.py bootloader host
& $PY tools\pico_debug.py bootloader bt
```

### Manual `COM5` CLI Sequences (Reference)

If operating `COM5` directly (send `\r\n`-terminated commands with `DTR=True`):

- **Enter ESP32-Host (`COM6`) UART download mode:**
  1. `mode 2 in` (ensure BT bootmode is released)
  2. `set 1 0` (assert Host `BOOTMODE` LOW)
  3. `set 0 0` (assert board `RESET_N` LOW) → wait ~100 ms
  4. `mode 0 in` (release `RESET_N` high-Z) → wait ~250 ms
  5. `mode 1 in` (release Host `BOOTMODE` high-Z)
  6. Upload: `pio run -e esp32-host -t upload --upload-port COM6`
  7. Perform **Normal board reset** below to boot the new image.
- **Enter ESP32-BT (`COM7`) UART download mode:**
  1. `mode 1 in` (ensure Host bootmode is released)
  2. `set 2 0` (assert BT `BOOTMODE` LOW)
  3. `set 0 0` (assert board `RESET_N` LOW) → wait ~100 ms
  4. `mode 0 in` (release `RESET_N` high-Z) → wait ~250 ms
  5. `mode 2 in` (release BT `BOOTMODE` high-Z)
  6. Upload: `pio run -e esp32-bt -t upload --upload-port COM7`
  7. Perform **Normal board reset** below to boot the new image.
- **Normal board reset (both chips boot from flash):**
  1. `mode 1 in` and `mode 2 in`
  2. `set 0 0` → wait ~100 ms → `mode 0 in`
