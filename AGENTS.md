# AI Agent Instructions — Preamp ESP32

See [`README.md`](README.md) for the complete architecture, subsystem specifications, audio block diagram, core assignments, pinouts, and codec configuration.

## Guardrails

* **Do NOT edit files in `.pio/`** (build artifacts and downloaded library dependencies).
* **Do NOT edit files in `boards/`** unless explicit permission is given.
* **Do NOT edit `platformio.ini`** unless explicit permission is given.
* **Do NOT edit pinouts or hardware configurations** in `README.md` (pin tables, codec straps, pull resistor specs).
* **Always keep `README.md` and `AGENTS.md` in sync** whenever architecture, module structure, features, software contracts, or tooling change.
* **Increment firmware version on EVERY new build (`include/version.h`):** Both `esp32-host` (`N16R8`/`N8R2`) and `esp32-bt` share the semantic firmware version defined in [`include/version.h`](include/version.h) formatted as `v(Major).(Minor).(Patch)` (e.g., `v1.1.1`). Always increment `PREAMP_FW_VERSION_PATCH` (bug fixes / polish), `PREAMP_FW_VERSION_MINOR` (new features, resetting patch to `0`), or `PREAMP_FW_VERSION_MAJOR` (breaking changes, resetting minor & patch to `0`) before building and flashing a new firmware release.
* **Prompt before replacing external library classes with local implementations:** Always use the external library classes explicitly outlined in `README.md` (e.g., `arduino-audio-tools` `USBAudioStream`, `InputMixer`, `VolumeStream`, `I2SStream`, `AudioRealFFT`, `QualityAnalysisStream`, etc.; note that `StereoAsrc` in `include/stereo_asrc.h` is the approved local lock-free Cubic Hermite ASRC replacing `AdaptiveResamplingStream`). Always ask the user for confirmation before creating a local implementation instead of using an external library class specified in `README.md`.
* **Prompt before making UI changes & keep `tools/display_ui_preview.html` in sync:** Always ask the user for confirmation before modifying the LCD UI (`src/host/ui/`), unless the user explicitly requested that specific UI change. Whenever any LCD UI layout, visual styling, touch hit area, or rotary-encoder navigation changes, always update [`tools/display_ui_preview.html`](tools/display_ui_preview.html) to stay in sync with the firmware.
* **Core / IDF version:** This workspace builds on `framework-arduinoespressif32 4.x` (ESP-IDF `6.x`). Always use Arduino-ESP32 3.x/4.x APIs (e.g., `ledcAttach()`, not removed 2.x `ledcSetup()` / `ledcAttachPin()`). On `esp32-bt`, keep `#include "esp32-hal-alloc-bt-classic-mem.h"` so `initArduino()` does not release Classic BT controller memory before `A2DPStream::begin()` runs.
* **PSRAM vs. internal SRAM allocation:** With PSRAM enabled (8 MB Octal on `esp32-host` / 2 MB Quad SPI on `esp32-host-n8r2`; ~556 KB used at runtime), large non-real-time Core 0 buffers (320x240 RGB565 `TFT_eSprite`, 96 KB 3-slot 50%-overlap FFT capture pool, 64 KB QA SPSC ring, 16 KB USB TX raw SPSC ring, 16 KB S/PDIF `pcm_ring_` & `StereoAsrc` ring, 25 KB continuous 48 kHz A-weighted meter SPSC ring, WebManager JSON/Wi-Fi scan buffers) and **non-flash-writing Core 0 task stacks** (`meter_core0`, `fft_core0`, `usb_feed`, `usb_tx`, `spdif_feed`, `spdif_decoder`, `qa_core0`, `uart_cli` via `xTaskCreatePinnedToCoreWithCaps(..., MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)`) live in PSRAM, keeping ~78 KB of internal SRAM free at runtime. Keep flash/NVS/OTA-writing task stacks (`ui_core0`, `web_core0`, `httpd` — 6 KB stack for `esp_ota_*` streaming), OTA chunk buffers (4 KB), Core 1 real-time audio buffers, I2S/RMT DMA buffers, TinyUSB RX/TX FIFOs (`12 × 294 = 3528 B <= 4096 B`), USB RX `StereoAsrc` ring (`8 KB`), and hot DSP state strictly in internal SRAM.
* **Dual-chip OTA safety contract (`include/bt_ota_protocol.h`, `src/host/hw/ota_manager.*`):** Host `GPIO 8` triggers `ESP32-BT` (`GPIO 14`) to reboot into early-boot Firmware Update Mode before Bluedroid/A2DP/I2S init, then transfers firmware or Bluetooth name pseudo-updates over `UART1` on the remaining BT I2S pins (`Host GPIO 16/18` ↔ `BT GPIO 25/27`, zero pin direction reversals) at `921600` baud. Preserve all safety guardrails: pre-erase ESP image header + flash variant (`N16R8` vs. `N8R2`) + chip ID checks, streaming `PREAMP_FW_TAG` target checks, per-chunk CRC32 + end-to-end SHA-256 verification, amplifier `RESETn` standby hold and Core 1 audio pause during Host flash writes, and `esp_ota_mark_app_valid_cancel_rollback()` on both MCUs.
* **Real-time audio loop safety:** Never perform dynamic heap allocations (`malloc`/`new`/`String`), blocking I/O (I2C/SPI/NVS/Wi-Fi), or heavy locks inside the real-time audio loop on Core 1.

## Build, Upload & Verification Requirements

Compiling alone is **not** sufficient for firmware changes. Unless the user explicitly asks for build-only work (or the board/debugger is disconnected), every firmware change must be **built, flashed to the board, and verified via live UART logs** before reporting completion:

1. **Build:** Compile the target environment (`esp32-host`, `esp32-host-n8r2`, or `esp32-bt`). Build **all** default environments (`pio run`) whenever modifying shared headers in `include/`.
2. **Upload:** Flash the matching image to the board via `tools/pico_debug.py flash host` (for `N16R8`), `tools/pico_debug.py flash host-n8r2` (for `N8R2`), and/or `tools/pico_debug.py flash bt` (see below). Never flash an `esp32-host-n8r2` (`qio_qspi`) image onto an `N16R8` (`qio_opi`) board or vice versa.
3. **Verify on hardware:** Immediately capture boot and runtime logs using `tools/pico_debug.py monitor <host|bt|both> --reset --seconds 10` and confirm:
   - Clean boot with no panics, `Guru Meditation Error`, watchdog resets, brownouts, or boot loops.
   - Expected platform health (e.g., ~8 MB Octal PSRAM initialized on `esp32-host` or ~2 MB Quad SPI PSRAM on `esp32-host-n8r2`, healthy free internal SRAM).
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

# Build individual or default environments
& $PIO run -e esp32-host
& $PIO run -e esp32-host-n8r2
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
| **`COM6`** | VCOM 1 | **ESP32-Host** (`esp32-host` / `esp32-host-n8r2`) UART0 — debug logs & firmware upload (`115200` monitor / `460800` upload) |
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

# Build, enter download mode, upload, and reset board (Host N16R8, Host N8R2, or BT)
& $PY tools\pico_debug.py flash host
& $PY tools\pico_debug.py flash host-n8r2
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

# Build, flash, and run PlatformIO Unity hardware unit tests (test_parametric_eq, test_dsp_core, test_hardware_peripherals)
& $PY tools\pico_debug.py test host --reflash
& $PY tools\pico_debug.py test bt --reflash
& $PY tools\pico_debug.py test host -f test_hardware_peripherals --reflash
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

## Audio Debug & Autonomous Testing Tools

ESP32-Host includes built-in audio debugging and verification tools so an AI agent can test the entire DSP/EQ/volume/mixer/DAC/USB audio path autonomously over **USB Audio** and **UART0 (`COM6`, `115200 8N1`, `DTR=True`)**.

### 1. Full-Duplex USB Audio Output (Debug Capture)

- `USBAudioStream` runs in full-duplex **`RXTX_MODE` at `48 kHz / 24-bit` stereo** (VID `0x303A`, PID `0x40A2`, product `mason-preamp`), chosen to fit comfortably within ESP32-S3's 1024 B DWC2 hardware FIFO and USB 1.1 Full-Speed 12 Mbps bandwidth while permitting simultaneous playback (RX) and capture (TX) loopback.
- **What it captures:** The USB capture (IN) endpoint pulls off the **exact same post-MasterVol / post-EQ digital output stream** sent to the TI TAC5242 analog DAC (`I2S_NUM_0` TX), handed off via a 16 KB PSRAM SPSC ring to Core 0, decimated `96 kHz -> 48 kHz` (inline overflow-safe 2:1 stereo averager), packed to 24-bit LE, and written directly to `USBAudioStream` (no TX ASRC; gentle 1-frame slip guard only outside 20%–80% FIFO fill). When no host app is recording, Core 1 incurs zero overhead.
- **Calibration & Windows capture note:** USB TX capture is always unity-calibrated (OS host speaker volume/mute is applied to USB RX only, never attenuating USB TX). Because `InputMixer` applies a fixed `1/4` (`-12.04 dB`) mix weight to match the external `+12 dB` analog preamp stage, a single `0 dBFS` input at `0 dB` master volume appears at `-12.04 dBFS` on both the DAC and USB capture output; injecting at `pre` or `post` bypasses `InputMixer` and appears directly at the configured dBFS level (scaled by EQ/MasterVol for `pre`). On Windows, open the capture endpoint in **WASAPI Exclusive** (or Raw) mode rather than shared-mode `waveIn`, since Windows may attach microphone noise-suppression / mono APOs (e.g. `VocaEffectPack`) in shared mode.

### 2. UART0 Debug CLI (`COM6`, `115200 8N1`, `DTR=True`)

Send `\n`-terminated commands on `COM6` (always open with `DTR=True`, never hold `COM6` open while flashing). All `vol` and `eq` CLI commands are **volatile** (they do not overwrite saved NVS user settings), and `gen`/`qa` default to **OFF** at boot. Always disable `gen off` and `qa off` when finished testing.

| Command | Purpose & Arguments |
| --- | --- |
| `help` | Prints full UART CLI command reference |
| `status` | Prints pipeline block count, CPU0/1%, free SRAM/PSRAM, amp/jack/codec state, master vol/pan/EQ pre-gain, USB RX & TX diagnostics (`armed`, ASRC fill, overruns/underflows, TX bytes/xfers), S/PDIF lock, FFT stats, Wi-Fi status, and active generator/QA state |
| `gen` | Prints current generator configuration |
| `gen off` | Disables signal generator immediately |
| `gen <type> [freq] [db] [inject] [ch] [freq2] [sweep_ms]` | Enables an `arduino-audio-tools` `SoundGenerator` on Core 1:<br>- `type`: `sine` (`FloatSineGenerator`), `square` (`SquareWaveGenerator`), `saw` (`SawToothGenerator`), `white` (`WhiteNoiseGenerator`), `pink` (`PinkNoiseGenerator`, DC-centered), `ramp` (`TestGenerator`), `dual` (`GeneratorMixer` of 2 `FloatSineGenerator`s), `sweep` (phase-continuous log sweep via `FastIntSineGenerator`), `silence` (`SilenceGenerator`)<br>- `freq`: Hz (`20..40000`, default `1000`; omitted for `white`/`pink`/`ramp`/`silence`)<br>- `db`: peak level in dBFS (`-80..0`, default `-12`)<br>- `inject`: `pre` (before EQ/MasterVol, default), `post` (straight to DAC + USB TX), or `bt` / `ana` / `usb` / `spdif` (before per-input `VolumeStream` & `InputMixer`)<br>- `ch`: `both` (default), `l`, or `r`<br>- `freq2` / `sweep_ms`: secondary frequency (`dual` def `7000 Hz`, `sweep` end def `20000 Hz`) and sweep period (`def 5000 ms`) |
| `qa` | Prints current `QualityAnalysisStream` config and stats |
| `qa on [tap] [period_ms]` | Enables Core 0 `QualityAnalysisStream` (`AudioTools/CoreAudio/Analysis/QualityAnalysisStream.h`, 2:1 decimated to `48 kHz` on Core 0 via a 64 KB PSRAM SPSC ring) on `tap` (`out`, `pre`, `bt`, `ana`, `usb`, `spdif`; default `out`) with periodic `[QA]` reporting every `period_ms` (default `1000`, `0` = quiet/manual-only) |
| `qa off` | Disables `QualityAnalysisStream` (zero Core 1 cost) |
| `qa stats` / `qa reset` | Prints one-shot `[QA]` stats (`rms`, `floor`, `snr`, `clicks`, `dropouts`, `clips`, `sig`, `ton`, `rdrops`) or resets counters |
| `qa tonality <on\|off> [buf]` | Toggles built-in `FrequencyDetectorAutoCorrelation` tonality gate (default **OFF** to keep Core 0 CPU low; default `buf=512` when enabled) |
| `qa thresh <key> <val>` | Tunes QA thresholds (`click`, `silence`, `clip_margin` ratios; `dropout`, `clip` min sample counts) |
| `meters` | Prints non-destructive live A-weighted L/R peak levels (dBFS) for `BT`, `ANA`, `USB`, `SPDIF`, and `OUT` |
| `fft [tap]` | Prints 32-bin log FFT magnitudes (dBFS) and peak bin frequency; optional `tap` (`out`/`bt`/`ana`/`usb`/`spdif`) switches the FFT tap first |
| `vol [db] [pan] [mute\|unmute]` | Live volatile master volume (`-80..0`), pan (`-100..+100`), and mute override (NVS unchanged) |
| `eq [status\|bypass\|enable\|flat]` | Inspects, bypasses, enables, or flattens the 10-band TPT SVF EQ (NVS unchanged) |
| `eq band <1-10> <type> <freq> <gain> <q> [on\|off]` | Programs a single EQ band live (`peak`/`lowshelf`/`highshelf`/`lowpass`/`highpass`/`notch`/`allpass`, NVS unchanged) |
| `amp [status\|reset]` | Prints amplifier FSM status or triggers a 250 ms manual `RESETn` pulse |
| `tasks [ms]` | Profiles per-task CPU% and stack high-water mark (bytes) over `ms` (default `1000`, range `100..5000`) using FreeRTOS runtime stats |

### 3. Example Autonomous Agent Audio-Path Verification Workflow

```powershell
# Example: verify EQ notch + QualityAnalysisStream + FFT over COM6 using PlatformIO Python (DTR=True)
$PY = "$env:USERPROFILE\.platformio\penv\Scripts\python.exe"
& $PY -c "
import serial, time
s = serial.Serial('COM6', 115200, timeout=0.2)
s.dtr = True
def cmd(c, wait=0.4):
    s.write((c + '\n').encode()); time.sleep(wait)
    print(s.read(s.in_waiting or 1).decode(errors='replace'), end='')
cmd('vol 0 0 unmute')
cmd('eq flat')
cmd('gen sine 1000 -12 pre both')
cmd('qa on out 0', 0.8)
cmd('qa stats')
cmd('fft out')
cmd('eq band 6 notch 1000 0 2.0 on', 0.4)
cmd('qa reset', 0.8)
cmd('qa stats')
cmd('fft out')
cmd('gen off')
cmd('qa off')
s.close()
"
```

To verify analog/USB output waveforms directly on the host PC, open the `mason-preamp` `48 kHz / 24-bit` stereo USB capture device (e.g. via Python `sounddevice` / `pyaudio` / WASAPI) while driving `gen sine`, `gen dual`, `gen pink`, or `gen sweep` over `COM6`, or stream test audio into the `mason-preamp` USB playback device simultaneously for full-duplex loopback analysis.
