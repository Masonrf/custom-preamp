# Preamp ESP32

Clean PlatformIO workspace for the preamp ESP32-S3 main controller and ESP32 Bluetooth coprocessor.

## Environments

- `esp32-host`: ESP32-S3-WROOM-1U-N16R8 host firmware (16 MB QIO flash, 8 MB Octal PSRAM) using custom board [`boards/preamp_board_host.json`](boards/preamp_board_host.json) (`src/host/main.cpp`).
- `esp32-host-n8r2`: ESP32-S3-WROOM-1U-N8R2 host firmware (8 MB QIO flash, 2 MB Quad SPI PSRAM) using custom board [`boards/preamp_board_host_n8r2.json`](boards/preamp_board_host_n8r2.json) (`src/host/main.cpp`).
- `esp32-bt`: ESP32 Bluetooth coprocessor firmware using custom board [`boards/preamp_board_bt.json`](boards/preamp_board_bt.json) (`src/bt/main.cpp`).


## Folder Structure

```text
├── AGENTS.md                # AI coding agent guardrails, sandbox notes, and Pi Pico Debugger HIL workflow
├── boards/                  # Custom PlatformIO board definitions
├── esptool.cfg              # Keeps DTR asserted for esptool uploads over the Pi Pico CDC UART bridge
├── include/                 # Shared headers (version.h, pins_host.h, pins_bt.h, config.h, telemetry.h, stereo_asrc.h, bt_ota_protocol.h)
├── src/
│   ├── bt/                  # ESP32-BT firmware (A2DP -> ASRC -> I2S follower, heartbeat, UART1 OTA/name service)
│   │   └── main.cpp
│   └── host/                # ESP32-Host firmware
│       ├── main.cpp         # Setup, FreeRTOS task creation & core pinning
│       ├── audio/           # I2S, USB RXTX, SPDIF, ASRC, InputMixer, TPT SVF EQ, Volume, Meters, FFT, Debug CLI/QA/Generators
│       ├── hw/              # Amp control/sequencing, jack detect, codec error, encoder, NVS, dual-chip OTA manager
│       ├── ui/              # TFT_eSPI screens, menu system, bb_captouch input handling
│       └── web/             # esp_http_server (HTTP + WS + OTA), Wi-Fi/AP manager, PROGMEM HTML/CSS/JS assets
├── test/                    # PlatformIO Unity hardware unit tests (test_parametric_eq, test_dsp_core, test_hardware_peripherals)
├── tools/
│   ├── display_ui_preview.html  # Standalone interactive 320x240 display UI & rotary encoder simulator
│   └── pico_debug.py            # Pi Pico Debugger automation (open-drain reset/bootmode, flash, hardware Unity tests, UART log capture)
└── platformio.ini           # PlatformIO environments & dependencies
```

## Useful PlatformIO Commands

```sh
# Build individual environments
pio run -e esp32-host
pio run -e esp32-host-n8r2
pio run -e esp32-bt

# Build default environments (esp32-host + esp32-bt)
pio run

# Upload firmware over dedicated UART0 (TXD0/RXD0)
pio run -e esp32-host -t upload
pio run -e esp32-host-n8r2 -t upload
pio run -e esp32-bt -t upload

# Open serial monitor (UART0 @ 115200 baud with exception decoder)
pio device monitor -e esp32-host
pio device monitor -e esp32-bt

# Run unit tests / clean build
pio test
pio run -t clean
```

> For AI agent guardrails and Pi Pico Debugger flashing/testing procedures, see [`AGENTS.md`](AGENTS.md).

# Detailed Information

These next sections describe what each processor and subsystem does.

## Libraries
* Audio sources/sinks/processing/etc. - [Arduino Audio Tools](https://github.com/pschatzmann/arduino-audio-tools) (`v1.3.0` on both `esp32-host` and `esp32-bt`; local `SPDIFInputESP32` derived from the `SPDIF` branch in `src/host/audio/spdif_input_esp32.*`)
* Bluetooth audio - [ESP32-A2DP library](https://github.com/pschatzmann/ESP32-A2DP) (`v1.8.11`)
* LCD Display - [TFT_eSPI](https://github.com/Bodmer/TFT_eSPI) (`v2.5.43`)
* Capacitive Touch Panel - [bb_captouch](https://github.com/bitbank2/bb_captouch) (`v1.3.2`)
* Rotary Encoder - [ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder) (`v6.0.0`) + [Bounce2](https://github.com/thomasfredericks/Bounce2) (`v2.72`)
* Webserver & WebSockets - `esp_http_server.h` (ESP-IDF HTTP server with native WebSocket support, built into Arduino-ESP32 core; `CONFIG_HTTPD_WS_SUPPORT=1`)
* JSON - `cJSON.h` (ESP-IDF built-in JSON parser/serializer, bundled with Arduino-ESP32 core)

## ESP32-BT
Part number: ESP32-WROOM-32UE-N16

This is the ESP32 responsible for the bluetooth classic audio connection.

### List of Functionality

* Receive stereo audio over bluetooth and transmit it over I2S to the host ESP32
  * Default Bluetooth A2DP sink device name: `mason-preamp`, updated from ESP32-Host over the inter-chip serial bus whenever the Amplifier Name changes
  * Uses the `A2DPStream` class from audio tools
  * Convert the bluetooth audio to 96kHz/32 bit and handle clock drift relative to the host I2S leader clock using the shared lock-free Cubic Hermite `StereoAsrc` (`include/stereo_asrc.h`)
    * Includes format conversion to 32-bit
  * Send the converted audio over I2S to the host ESP32 using audio tools `I2SStream`
    * The host ESP32 is the I2S leader
* Blink the heartbeat LED in a double-pulse heartbeat pattern (~1 s cycle), or fast blink in Firmware Update Mode
* Dual-chip OTA & maintenance service mode
  * Monitors the Host OTA trigger line and reboots into early-boot Firmware Update Mode before Bluedroid/A2DP or I2S initialize
  * Re-muxes the remaining BT I2S pins to `UART1` to receive OTA firmware images with CRC32, target tag, and SHA-256 verification or apply Bluetooth name updates, then reboots back to normal A2DP mode

### Core Assignment
* **Core 0:** Bluetooth Classic controller / Bluedroid stack (`A2DPStream`) and heartbeat LED task (double-pulse heartbeat).
* **Core 1:** Lock-free Cubic Hermite `StereoAsrc` (44.1/48 kHz -> 96 kHz / 32-bit + ppm drift in one pass) and `I2SStream` (follower) TX pipeline to ESP32-Host.

### Pinout

| Pin | Function | Direction | Pull Resistors |
| --- | --- | --- | --- |
| 23 | LED | Output | None (no internal pull) |
| 25 | I2S BCLK | Input | None (driven by Host I2S leader; no internal pull) |
| 26 | I2S WCLK | Input | None (driven by Host I2S leader; no internal pull) |
| 27 | I2S DOUT | Output | None (no internal pull) |
| 14 | I2S DIN | Input | Internal pull-down (Host GPIO 8 is unused; prevent floating) |
| 12 | BOOTMODE_MTDI (`MTDI` / `VDD_SDIO` voltage select) | Hardware Strap | External pull-down (LOW = 3.3 V flash; do not override; no internal pull) |
| 15 | BOOTMODE_MTDO (`MTDO` / ROM `U0TXD` log & SDIO timing) | Hardware Strap | External pull-up (HIGH = boot log enabled; do not override; no internal pull) |
| 2 | BOOTMODE2 (`GPIO2` / Download boot mode) | Hardware Strap | External pull-down (LOW required for serial download; do not override; no internal pull) |
| 0 | BOOTMODE (`GPIO0` / SPI vs. Download boot select) | Hardware Strap | External pull-up (HIGH = SPI boot, LOW = download; do not override; no internal pull) |
| 16 | PSRAM_RSVD_PU (`U2RXD` / WROVER PSRAM `CS` reserved PU) | Hardware Strap | External pull-up (do not override; no internal pull) |
| 5 | SDIO_TIMING (`GPIO5` / SDIO slave timing) | Hardware Strap | External pull-up (do not override; no internal pull) |


## ESP32-Host
Part number: ESP32-S3-WROOM-1U-N16R8

This is the main ESP32 responsible for the system.

### List of Functionality
* Audio
  * Inputs
    * Bluetooth
      * From ESP32-BT via I2S
      * `I2SStream` in leader configuration
      * 96kHz/32 bit stereo input
      * Synchronous on host
        * ASRC handled on ESP32-BT via shared Cubic Hermite `StereoAsrc` (`include/stereo_asrc.h`)
    * Analog
      * From Codec via I2S
      * `I2SStream` in leader configuration
      * 96kHz/32 bit stereo input
      * Synchronous with host I2S leader clock
        * No ASRC needed
    * USB
      * `48 kHz / 24-bit` full-duplex stereo input
      * Uses `USBAudioStream` from audio tools
      * Unpacks 24-bit LE to 32-bit and resamples `48 kHz -> 96 kHz` with clock-drift tracking via `StereoAsrc` (`include/stereo_asrc.h`)
    * SPDIF
      * Uses local `SPDIFInputESP32` (`src/host/audio/spdif_input_esp32.*`) on `GPIO 3` with 32/44.1/48/88.2/96 kHz auto-lock
      * Resamples to `96 kHz / 32-bit` with clock-drift tracking via `StereoAsrc`
  * Output
    * Analog
      * To Codec via I2S
      * `I2SStream` in leader configuration
      * 96kHz/32 bit stereo output
    * USB Debug Capture Output (Device → PC)
      * Pulls off the exact same post-MasterVol/post-EQ stereo output stream sent to the analog codec DAC
      * Runs full-duplex alongside USB input at `48 kHz / 24-bit` stereo via `USBAudioStream`
      * Decimates `96 kHz -> 48 kHz` and packs to 24-bit LE on Core 0 directly to `USBAudioStream`
      * Designed for automated audio-path testing (frequency response, EQ, volume/pan, THD/SNR, and USB loopback verification)
  * Processing
    * Volume Control
      * Output volume control using audio tools `VolumeStream` class
      * Stereo panning using constant-power pan law
      * Volume range: `-80 dB` to `0 dB` with logarithmic taper
        * Values `<= -80 dB` mute to `0.0` linear gain
      * Input volume control done in the `InputMixer`
        * Same `-80 dB` to `0 dB` logarithmic scale with per-input mute
    * Parametric EQ
      * 10 band parametric EQ
        * Defaults to flat on initialization: `0 dB` gain / bypassed
      * Selectable filter types: Peak, Notch, low/high shelf, low/high pass, all pass
      * Parameter limits
        * Frequency: `20 Hz – 20 kHz`
        * Gain: `-18 dB` to `+18 dB`
        * Q: `0.1 <= Q <= 10.0`
      * Applies to both output channels
      * Pre-gain via an audio tools `VolumeStream` before the EQ
        * Automatically attenuates by the peak positive gain, `max(0 dB, max |H(f)|)`, of the combined 10-band curve to prevent clipping
      * Implemented as a custom block-processed `ModifyingStream` running 10 stereo Cytomic TPT State Variable Filter stages in `float`
        * Computes filter coefficients in `double` on parameter updates and casts to `float` for the audio loop
          * Same coefficients are used to plot the combined frequency-response curve on the LCD and webserver
        * Double-buffers coefficient sets for lock-free updates between audio blocks across cores
        * Converts each block once between `int32_t` and `float`
        * Skips bypassed or `0 dB` bands
        * Saturates on conversion back to `int32_t`
  * Routing
    * A stream can be sent to multiple destinations using the `MultiOutput` class from audio tools
    * Multiple stream sources can be combined using the `InputMixer` class from audio tools
      * Asynchronous inputs (`USB` and `SPDIF`) must never block `InputMixer`; disconnected, underrun, or unlocked inputs supply zero-filled silence so active inputs never stall
      * All 4 `InputMixer` channel weights remain locked equal (`1/4` = `-12.04 dB` fixed per-channel gain) to match the external `+12 dB` analog output preamp stage without level shifts when sources connect or mute
    * Audio tools `Pipeline` objects can be used to simplify routing between audio processing blocks in a chain by combining multiple blocks into a pipeline
  * Monitoring
    * All of these available on the LCD display and on the webserver
    * Audio meters
      * Using the audio tools `VolumeMeter` class with always-on **IEC 61672-1 A-weighting** (`StereoAWeightingFilter`, 6 cascaded real-pole bilinear stages normalized to `0.0 dB` at `1 kHz` on Core 0; BT/Analog/Output continuously 2:1 decimated to `48 kHz` via a PSRAM SPSC ring, USB/SPDIF filtered continuously at their native sample rates)
      * Audio-presence detection (`g_sourceSignalMask` for auto-standby/wake) remains unweighted so low-frequency content still reliably wakes/holds the amplifier
      * Peak hold display with a `1 s` hold time
      * One meter for each input and output channel
      * Output meter applies a `+12 dB` display offset (`OUTPUT_METER_OFFSET_DB`) to reflect the external `+12 dB` analog preamp stage on the codec output
    * FFT
      * Select between the 5 taps — Bluetooth, Analog, USB, SPDIF, and Output — using a lightweight FFT source mux gate controlled by an atomic `FftSource` enum
      * Combine stereo channels to mono using audio tools `ChannelFormatConverterStream` (`L/2 + R/2`)
      * Decimate the mono FFT tap from `96 kHz` to `48 kHz` using audio tools `ResampleStream`
        * `step_size = 2.0` (`96000 / 48000`)
        * Placed after `ChannelFormatConverterStream` so it only processes 1 channel
      * One instance of `AudioRealFFT` from audio tools with FFT size `4096` at `48 kHz` and a Kaiser-Bessel window
        * `11.72 Hz` raw bin spacing
        * Captures 50%-overlapping contiguous 4096-sample windows at ~15 frames/s
      * Monitoring only: compute magnitude in dB per bin (`-100..0 dBFS`, applying `+12 dB` `OUTPUT_METER_OFFSET_DB` on the `Output` tap) and discard phase information
      * Average into 32 logarithmically spaced frequency bins once inside the shared FFT/monitoring processor
        * Publish the 32-bin array to a double-buffered, lock-free telemetry snapshot
        * Both the LCD and webserver must read directly from this precomputed 32-bin snapshot
        * Neither the webserver nor the LCD should independently compute dB magnitudes or logarithmic bin averaging
  * Audio Debug & Test Tools
    * Core 0 non-blocking UART0 CLI (`115200 8N1`, type `help`) for automated audio-path testing without altering saved NVS settings
    * **Signal Generators:** Uses `audio-tools` `SoundGenerator` classes (`sine`, `square`, `saw`, `white`, `pink`, `ramp`, `dual`, `sweep`, `silence`) with configurable frequency, dBFS level, channel routing, and injection point (`pre`, `post`, or individual inputs).
    * **`QualityAnalysisStream`:** Runs on Core 0 on any selectable tap (`out`, `pre`, `bt`, `ana`, `usb`, `spdif`), tracking RMS dBFS, adaptive noise floor, SNR, clicks/pops, dropouts, clipping, signal presence, and optional tonality.
    * **Live Inspection & Volatile Controls:** `status`, `tasks [ms]`, `meters`, `fft [tap]`, volatile `vol` and `eq` overrides, and `amp [status|reset]`. See [`AGENTS.md`](AGENTS.md) for the full CLI reference.
* Control/Status
  * Audio Input Detection & Auto-Standby
    * Monitors all 4 input sources in real time on Core 1 with a `250 ms` per-source debounce hold (respecting per-input mute states):
      * Digital sources (`Bluetooth`, `USB`, `SPDIF`): any non-zero sample triggers detection
      * `Analog` (gated by hardware jack detect): `-80 dBFS` signal threshold
    * Controls the amplifier `RESETn` standby state (independent of display backlight dimming)
    * Configurable timers persisted in NVS and exposed on the LCD System/Status page and the webserver:
      * **Audio detected → Amp ON delay (`amp_on_delay_ms`):** default `0.5 s`, range `0.0 s – 10.0 s`
      * **No audio → Amp OFF delay (`amp_off_delay_sec`):** default `5 min` (`300 s`), range `10 s – 60 min` or `Never` (`0`, always on)
  * Amplifier
    * `RESETn` - holding LOW resets the amplifier IC (held LOW at boot after codec settling until audio is detected for `amp_on_delay_ms`, unless `amp_off_delay_sec` is set to `Never`; returns LOW after `amp_off_delay_sec` of no audio)
    * `FAULTn` - active LOW; indicates the amplifier is in its fault state and cleared only on amplifier reset (masked while intentionally held in standby/boot reset)
      * Does not need to mute audio output since the amplifier enters hardware shutdown on its own
      * Auto-reset policy
        * Attempt automatic reset by pulsing `RESETn` LOW for `250 ms` then HIGH once per second for up to 3 retries
        * If the amplifier faults again within a 30 second window, wait 60 seconds before retrying
        * Manual reset from the LCD or webserver can be triggered immediately (pulses `RESETn` LOW for 250 ms and brings the amplifier ON)
    * `CLIP/OTWn` - active LOW; indicates the signal is clipping or the amplifier is over temperature
  * Analog jack detect
    * Active HIGH; indicates an input is connected to the analog input jack
    * Mute the codec input if there is nothing connected
  * Codec error latch
    * Active HIGH; indicates clocks are stopped or there was a clock error on the codec IC
    * Can only be cleared with a board power cycle
    * Status only
* Display
  * LCD
    * 320x240 pixel RGB LCD
    * ILI9341V driver IC
    * Use `TFT_eSPI` library
      * Configure via `-DUSER_SETUP_LOADED=1` and `-DUSE_FSPI_PORT=1` build flags in `platformio.ini` (required on ESP32-S3 with Arduino-ESP32 4.x so `SPI_PORT` maps to `SPI2` registers instead of `0`)
      * Driver: `ILI9341_DRIVER`
      * Rotation: `1` for 320x240 landscape
      * Color order: `TFT_RGB`
      * Display inversion: `OFF` via `TFT_INVERSION_OFF`
      * Hardware SPI bus: 4-line SPI on `FSPI` / `SPI2` using the `RS` pin for D/C
      * SPI write clock: `20 MHz`
      * SPI read clock: `6.67 MHz` per datasheet `150 ns` read cycle
    * Backlight PWM
      * Active HIGH polarity
      * LEDC PWM frequency `> 25 kHz` via `ledcAttach()` to stay above the audible audio band; target `32 kHz` at 10-bit resolution
      * Default brightness: `50%`
      * UI-inactivity auto-dim: uses a dedicated timer (`60 s`, separate from `AMP OFF DELAY`) to smoothly fade the backlight to `0%` after the last encoder or touch interaction when no audio is present; never dims while audio is detected and wakes smoothly on audio detection or any encoder/touch input (first wake UI input is swallowed so hidden controls are not triggered accidentally)
    * Menu system that is navigated using the encoder or capacitive touch option
  * Capacitive Touch
    * FT6336G driver IC
    * I2C bus at `400 kHz` Fast Mode max spec, I2C address `0x38`
    * Use `bb_captouch` library
      * Match TFT rotation `1` via `setOrientation(90, 240, 320)` using 90 degrees and native portrait panel dimensions
      * Active-LOW reset and active-LOW interrupt pins
  * Encoder
    * Use `ESP32Encoder` for rotation
      * Hardware PCNT full-quadrature decoding via `attachFullQuad()` with hardware glitch filter
      * Clockwise rotation increments values, increases volume, and scrolls down menus
    * Use `Bounce2` for software debouncing on the encoder push switch
      * `10 ms` debounce interval
      * Supplements existing hardware debounce
    * Scroll through menu system
    * Button press to select
* Webserver
  * Uses `esp_http_server.h` on port `80` with `cJSON.h` for JSON serialization and parsing
    * Enable `lru_purge_enable = true` and `keep_alive_enable = true`
    * Cap `max_open_sockets` conservatively at 4–6 sockets to conserve internal SRAM
    * Endpoints
      * `GET /` — serves the single webpage in STA mode, or Wi-Fi setup page in AP mode, from embedded raw string literals in `PROGMEM`
        * HTML/CSS/JS stored in flash headers (`src/host/web/web_assets.h`) with no separate filesystem image required
      * `GET /wifi` — serves the Wi-Fi configuration page in STA mode to change saved Wi-Fi credentials or device name
      * `GET /api/wifi/scan` — scans nearby 2.4 GHz Wi-Fi networks and returns a deduplicated JSON list serialized with `cJSON`
      * `GET /ws` — bidirectional WebSocket endpoint with `.is_websocket = true`
        * Handles live telemetry, real-time control commands, and hardware-to-browser state sync
      * `POST /api/wifi` — saves Wi-Fi credentials and optional device name to NVS and reconnects
      * `GET /api/ota/status` — returns live dual-chip firmware update status JSON
      * `POST /api/ota/host` — streams an `ESP32-Host` `.bin` firmware image into the inactive OTA slot with header, variant, target tag, and SHA-256 verification, holding the amplifier in standby and pausing Core 1 audio before rebooting
      * `POST /api/ota/bt` — streams an `ESP32-BT` `.bin` firmware image over the re-muxed BT I2S `UART1` bus with header, CRC32, target tag, and SHA-256 verification before committing and rebooting `ESP32-BT`
    * WebSocket telemetry and control protocol
      * Live telemetry from server to browser at ~10 Hz
        * Acceptable update range: 5–15 Hz
        * Uses packed binary frames with `HTTPD_WS_TYPE_BINARY` matching `TelemetryPacket` in [`include/telemetry.h`](include/telemetry.h)
        * Broadcast from a static buffer via `httpd_queue_work()` and `httpd_ws_send_frame_async()` to avoid per-frame heap fragmentation
        * Enumerate active WebSocket clients via `httpd_get_client_list()` and `httpd_ws_get_fd_info()`
      * Bidirectional state and controls
        * Push full configuration JSON serialized with `cJSON` on client connect and whenever parameters change via the physical encoder or capacitive touch LCD
        * Browser sends slider, EQ, and control updates directly over `/ws`
      * Client JS includes automatic reconnect with backoff on socket close or error
  * Single webpage features
    * Vertical output volume fader, stereo panning slider, and vertical output L/R peak-hold meters
    * Vertical per-input volume faders, panning sliders, mute toggles, and vertical L/R peak-hold meters for all 4 inputs
    * FFT display with selection controls
    * Parametric EQ controls (`Reset Band` and `Reset All`) and curve display with an option to overlay the FFT onto the curve display
    * Indicators and buttons for all signals in the Control/Status section, plus `Reset All Settings`, **Amplifier Name** editor updating Web UI, LCD, mDNS, USB Audio, and Bluetooth names, **Firmware Update** upload controls for both `ESP32-Host` and `ESP32-BT`, and live **Firmware Update Status** with progress bar
    * Configurable `Audio → Amp On` delay and `No Audio → Amp Off` delay controls
    * System monitor with 60 s rolling `CPU0`/`CPU1` and `SRAM`/`PSRAM` sparklines
  * WiFi Behavior
    * Default device name: `mason-preamp`
      * Used for fallback AP SSID and mDNS/network hostname `mason-preamp.local`
    * On boot, attempt to connect to the saved Wi-Fi SSID with a **10 second timeout**
    * When no Wi-Fi SSID is saved, or the saved SSID cannot be connected to within 10 seconds, create an **open** `mason-preamp` Wi-Fi AP with **captive portal redirect**
      * Run a lightweight DNS server resolving all queries to the AP IP and redirect unmatched HTTP requests to the Wi-Fi configuration page on `GET /`
    * When connected to the SSID, do not broadcast an AP. Serve the home webpage instead

### NVS Persistence

User settings are stored in ESP32 NVS (`Preferences`) from **Core 0** with write debouncing (save 1–2 seconds after the last knob/slider change to limit flash wear):

* **Network & Identity:** Saved Wi-Fi SSID and password, device name/hostname (default `mason-preamp`; also applied to USB Audio product name and synced to `ESP32-BT` Bluetooth A2DP name).
* **Output Controls:** Master volume (always boot at the saved level), master mute state, stereo pan/balance.
* **Input Mixer:** Per-input volume, pan, and mute state for Bluetooth, Analog, USB, and SPDIF.
* **Parametric EQ:** Global EQ bypass flag, plus per-band enabled/bypass, filter type, frequency, gain, and Q for all 10 bands.
* **Monitoring Preferences:** Selected FFT source and EQ curve FFT overlay toggle.
* **Display & Auto-Standby:** LCD backlight brightness level, audio-detected → amp ON delay (`amp_on_delay_ms`), and no-audio → amp OFF delay (`amp_off_delay_sec`).

### UI Tree

Emerald/cyan dark pro-audio theme rendered on a full-screen 320x240 PSRAM sprite (`TFT_eSPI`), navigated via capacitive touch or rotary encoder + push switch (see [`tools/display_ui_preview.html`](tools/display_ui_preview.html) for an interactive simulator). Frequently changing regions (live VU meters with real-time decay and `1 s` peak hold + release, FFT plots, and 1 Hz System sparklines) push only their changed sub-rectangles over SPI (~15 Hz meters & FFT) instead of redrawing the full display. Turning the encoder moves an **emerald outline** cursor across unselected controls; pressing selects/edits the control (filling it **solid emerald**).

* **Top Status Strip (shared across all screens, full 320 px width):**
  * Device name (`mason-preamp`) on the left
  * Hardware status badges on the right: amplifier state badge (`AMP ON` solid emerald when active / not in reset; `AMP OFF` emerald text on dark background when in reset/standby; `AMP FAULT!` solid red when faulted), `AMP OKAY` (solid amber `AMP CLIP/OTW!` when active), and `CODEC OKAY` (solid red `CODEC ERR!` when active)
* **Home (default dashboard):**
  * Left 50 px navigation sidebar (Home only): 5 tiles (`MIX`, `EQ`, `FFT`, `MTR`, `SYS`)
  * Center-top: passive 4-input vertical mini VU meters (`BT`, `ANA`, `USB`, `SPD`)
  * Center-bottom: `SPECTRUM OUT` live 32-bin mini FFT (`20`, `100`, `300`, `1k`, `3k`, `10k`, `20k` log axis); tapping or pressing overlays the EQ curve directly onto the FFT
  * Right column: vertical Output L/R peak-hold VU meters, vertical Master Volume fader (to the right of the VU meters), and Master `MUTE` button
  * Default encoder cursor starts **unselected** on the Master Volume slider (emerald outline); press to select (solid emerald) and turn to adjust volume, press again to deselect and navigate
* **Subpages (full 320 px width, no sidebar; `< Back` button and page title directly below the top status strip):**
  * **Inputs / Mixer:**
    * Four vertical channel strips (`BT`, `ANA` with `JACK IN`/`OPEN` badge, `USB`, `SPD`) with vertical volume fader, dual vertical L/R VU meters, center-detent `PAN` control (`L100`..`C`..`R100`), and `MUTE` toggle
    * 2-level encoder navigation: Level 1 selects `< Back` or a channel strip; pressing enters Level 2 (`VOL`, `PAN`, `MUTE`, and box-exit stop) with the channel name filled solid emerald until deselected
  * **Equalizer:**
    * 10-band frequency response curve plot with `FFT ON`/`FFT OFF` (blue/white) and `EQ ON`/`EQ OFF` (orange/white) buttons inside the top-right of the plot and auto `PRE-GAIN` readout at bottom-right
    * 10-band selector strip (`1`–`10`) and band parameter card with filter `TYPE` (`Peak`, `Low Shelf`, `High Shelf`, `Low Pass`, `High Pass`, `Notch`, `All Pass`), `FREQ`, `GAIN`, `Q` tiles, and touch `−`/`+` step buttons
    * 2-level encoder navigation: Level 1 selects `< Back`, `FFT`, `EQ`, or Band `1`–`10`; pressing a band enters Level 2 (`TYPE`, `FREQ`, `GAIN`, `Q`, and band-exit stop)
  * **Spectrum (FFT):**
    * 5 source tap pills (`BT`, `ANA`, `USB`, `SPD`, `OUT`) above a full-height 32-bin log `AudioRealFFT` view with log-spaced ticks and gridlines (`20`, `50`, `100`, `200`, `500`, `1k`, `2k`, `5k`, `10k`, `20k`)
  * **Meters:**
    * Calibrated 10-channel tall vertical peak-hold VU meter bridge (`BT`, `ANA`, `USB`, `SPD` inputs separated by a divider from `OUT` L/R)
  * **System / Status:**
    * Side-by-side 60-second rolling sparkline graphs for CPU (`CPU0` / `CPU1` %) and RAM (`SRAM` / `PSRAM` %)
    * LCD backlight brightness slider (`32 kHz` PWM)
    * Configurable `AMP ON DELAY` (`0.0–10.0 s`, default `0.5 s`) and `AMP OFF DELAY` (`10 s–60 min` or `Never`, default `5 min`) timer cards with touch `−`/`+` buttons and rotary-encoder edit mode
    * `AMP RESET` button (pulses `RESETn` 250 ms and flashes bright green `RESET SENT` briefly on press) and Wi-Fi IP address / uptime / audio-detect status box

### Audio Processing Block Diagram

```mermaid
flowchart LR
    subgraph BT_MCU["ESP32-BT"]
        A2DP["A2DPStream"] --> BT_ASRC["StereoAsrc<br/>(Cubic Hermite -> 96kHz/32b)"]
        BT_ASRC --> BT_I2S_OUT["I2SStream (Follower)"]
    end

    subgraph HOST_MCU["ESP32-Host (96kHz / 32-bit Sync Domain)"]
        BT_I2S_OUT -- I2S --> IN_BT["I2SStream (BT Leader)"]
        CODEC_ADC["TAC5242 ADC"] -- I2S --> IN_ANA["I2SStream (Codec Leader)<br/>+ Jack-Detect Mute"]
        USB_SRC["USB Host (48k/24b)"] --> IN_USB["USBAudioStream RX"] --> USB_CONV["24->32b Carry Unpack"] --> USB_ASRC["StereoAsrc<br/>(Cubic Hermite 48k->96k)"]
        SPDIF_SRC["SPDIF In"] --> IN_SPDIF["SPDIFInputESP32"] --> SPDIF_ASRC["StereoAsrc<br/>(Cubic Hermite -> 96k)"]

        IN_BT --> TAP_BT["MultiOutput"]
        IN_ANA --> TAP_ANA["MultiOutput"]
        USB_ASRC --> TAP_USB["MultiOutput"]
        SPDIF_ASRC --> TAP_SPDIF["MultiOutput"]

        TAP_BT --> MIX["InputMixer<br/>(Per-Input Volume)"]
        TAP_ANA --> MIX
        TAP_USB --> MIX
        TAP_SPDIF --> MIX

        TAP_BT --> M_IN["Per-Input VolumeMeters"]
        TAP_ANA --> M_IN
        TAP_USB --> M_IN
        TAP_SPDIF --> M_IN

        GEN["UART SoundGenerators<br/>(Optional Injection)"] -.->|"pre / post / input"| MIX
        MIX --> PRE["VolumeStream<br/>(EQ Auto Pre-Gain)"]
        PRE --> EQ["ModifyingStream<br/>(10-Band TPT SVF EQ)"]
        EQ -.->|"Auto-track max EQ boost"| PRE
        EQ --> VOL["VolumeStream<br/>(Master Vol & Pan)"]
        VOL --> TAP_OUT["MultiOutput"]

        TAP_OUT --> OUT_DAC["I2SStream (Codec Leader)"] --> CODEC_DAC["TAC5242 DAC -> Amp"]
        TAP_OUT --> USB_TX_DEC["Inline 2:1 Decim (48k)<br/>+ 32->24b Direct TX"] --> OUT_USB["USBAudioStream TX<br/>(Debug Capture)"]
        TAP_OUT --> M_OUT["Output L/R VolumeMeters"]
        TAP_OUT -.-> QA["Core 0 QualityAnalysisStream<br/>(UART-Enabled, Selectable Tap)"]

        TAP_BT -.-> FFT_SEL["FFT Source Mux<br/>(Atomic FftSource Gate)"]
        TAP_ANA -.-> FFT_SEL
        TAP_USB -.-> FFT_SEL
        TAP_SPDIF -.-> FFT_SEL
        TAP_OUT -.-> FFT_SEL
        FFT_SEL --> MERGE["ChannelFormatConverterStream<br/>(Stereo -> Mono)"] --> DECIM["ResampleStream<br/>(96k -> 48k Mono)"] --> FFT["Low-Priority FFT Task<br/>AudioRealFFT (4096-pt) -> 32 Log dB Bins"]
    end
```

### Estimated Latency

All four inputs share the 96 kHz / 32-bit Core 1 output path (~11–13.5 ms across block processing, `I2S_NUM_0` TX DMA, and TAC5242 DAC).

| Input | Input-Side Buffering / Processing | Estimated Latency (to Analog Out) | Notes |
| --- | --- | --- | --- |
| **Analog In** | TAC5242 ADC + `I2S_NUM_0` RX DMA | **~14–19 ms** (~16 ms typical) | Synchronous to `I2S_NUM_0` clocks; no ASRC |
| **USB Audio In** | TinyUSB RX FIFO + `StereoAsrc` (`1024`-frm ring @ 50%) | **~24–28 ms** | Plus ~2–10 ms host OS USB audio stack |
| **S/PDIF Coax In** | RMT DMA + BMC decode + `StereoAsrc` (`2048`-frm ring @ 50%) | **~23–26 ms** @ 96 kHz<br>**~33–37 ms** @ 48 kHz<br>**~35–39 ms** @ 44.1 kHz | Scales with input sample rate |
| **Bluetooth A2DP In** | `ESP32-BT` `StereoAsrc` (`4096`-frm ring @ 50%) + BT I2S TX/RX DMA | **~70–81 ms** on-board<br>**~170–280 ms** end-to-end | End-to-end includes ~100–200 ms A2DP + SBC wireless transport |

### Hardware Notes
* **PSRAM enabled:** The primary `ESP32-S3-WROOM-1U-N16R8` target enables 8 MB Octal (OPI) PSRAM via [`boards/preamp_board_host.json`](boards/preamp_board_host.json) (`"memory_type": "qio_opi"`, `"psram_type": "opi"`, `-DBOARD_HAS_PSRAM`); **GPIO 35, 36, and 37** are internally reserved for Octal PSRAM and left unconnected on the N16R8 PCB—never assign them on `esp32-host`. The alternate `esp32-host-n8r2` target for `ESP32-S3-WROOM-1U-N8R2` enables 2 MB Quad SPI PSRAM and 8 MB flash via [`boards/preamp_board_host_n8r2.json`](boards/preamp_board_host_n8r2.json) (`"memory_type": "qio_qspi"`, `"psram_type": "qspi"`, `default_8MB.csv`, `-DBOARD_HAS_PSRAM`, `-DPREAMP_HOST_N8R2=1`), which frees **GPIO 35, 36, and 37** so the original `SPDIF` (`GPIO 35`), `LCD reset n` (`GPIO 36`), and `LCD RS` (`GPIO 37`) pins are used.
* **Reused strapping pins on N16R8 (`GPIO 3`, `GPIO 45`, `GPIO 46`):** (On `N8R2`, these remain unmodified hardware straps and `SPDIF` / `LCD reset n` / `LCD RS` stay on `GPIO 35` / `36` / `37`.)
  * `GPIO 3` (`SPDIF` / `JTAGMODE`): The separate `SPDIF` pull-up was removed on N16R8; the existing external pull-up on `GPIO 3` remains. Safe for an active input because factory-default `EFUSE_STRAP_JTAG_SEL = 0` ignores `GPIO 3` at boot.
  * `GPIO 46` (`LCD reset n` / `BOOTMODE2`): The separate `LCD reset n` pull-down was removed on N16R8; the existing external pull-down on `GPIO 46` remains, keeping `BOOTMODE2` LOW during reset and holding the LCD in reset until firmware initializes it.
  * `GPIO 45` (`LCD RS` / `SPIMODE`): The separate `LCD RS` pull-down was removed on N16R8; the existing external pull-down on `GPIO 45` remains, keeping `VDD_SPI` strapped to 3.3 V during reset.
* **I2S peripheral budget (2 ports total on ESP32-S3):**
  * **`I2S_NUM_0`:** Dedicated to the TI TAC5242 codec in **full-duplex (`RXTX_MODE`)** leader configuration—both Analog Input (ADC) and Analog Output (DAC) share this single I2S interface (`BCLK`=5, `WCLK`=6, `DOUT`=7, `DIN`=15). Do not instantiate separate `I2SStream` ports for Codec RX and TX.
  * **`I2S_NUM_1`:** Dedicated to Bluetooth I2S (`BCLK`=16, `WCLK`=17, `DIN`=18) in leader configuration.
* **SPDIF peripheral:** `SPDIFInputESP32` uses the ESP32-S3 **RMT (Remote Control)** peripheral on `GPIO 3` (`N16R8`) or `GPIO 35` (`N8R2`) to decode S/PDIF pulse timings into PCM, so it does not consume an I2S peripheral.
* **Debug, flashing, and USB OTG mode:** Flashing and serial debugging are performed over the dedicated **UART0 (`TXD0` / `RXD0`)** interface, **not** over USB. `GPIO 19` (`USB D-`) and `GPIO 20` (`USB D+`) are dedicated to USB Audio (`USBStream` / TinyUSB). Build flags must configure USB-OTG mode and keep `Serial` on UART0:
  * `-DARDUINO_USB_MODE=0` (enables USB-OTG / TinyUSB instead of Hardware CDC/JTAG)
  * `-DARDUINO_USB_CDC_ON_BOOT=0` (keeps `Serial` mapped to UART0 on `TXD0`/`RXD0`)
* **Amplifier power-up sequence:** `GPIO 42` (`Amplifier Reset n`) has an external pull-down resistor that holds the amplifier safely in reset during boot.
  1. Configure `GPIO 42` as `OUTPUT` driven `LOW` immediately at boot.
  2. Initialize `I2S_NUM_0` (Codec full-duplex `RXTX_MODE`) and confirm clocks are running with silence on the DAC output.
  3. Wait briefly for codec/rail settling (e.g., 50–100 ms), then hold `GPIO 42` `LOW` in standby (`AMP OFF`) until audio is detected for `amp_on_delay_ms` (or drive `GPIO 42` `HIGH` immediately if `amp_off_delay_sec` is configured to `Never`).
* **Unused Bluetooth I2S DOUT (`GPIO 8`):** Host `GPIO 8` (`Bluetooth I2S DOUT`) is intentionally wired to ESP32-BT `GPIO 14` (`I2S DIN`) for potential future bidirectional audio, but is currently unused. Configure Host `GPIO 8` as `OUTPUT` driven **`LOW`** (do not assign it to `I2S_NUM_1` TX); ESP32-BT keeps its internal pull-down enabled on `GPIO 14`.
* **Encoder pull-ups:** `GPIO 1`, `GPIO 2`, and `GPIO 9` have external pull-ups. Disable internal pull-ups in `ESP32Encoder` (`ESP32Encoder::useInternalWeakPullResistors = puType::none;`).

### Core Assignment
* **Core 1 (Real-Time Audio):** Runs the 96 kHz / 32-bit audio task at high FreeRTOS priority: `I2S_NUM_0` Codec RX/TX, `I2S_NUM_1` BT RX, `StereoAsrc` reads for USB and S/PDIF, optional UART `SoundGenerator` injection, per-input `VolumeStream`s + `InputMixer`, EQ auto pre-gain, 10-band TPT SVF EQ, master `VolumeStream`, and lock-free handoff to Core 0 for USB TX capture, `QualityAnalysisStream`, metering, and FFT.
* **Core 0 (System / Comms / UI / Monitoring / Debug):** Runs USB RX/TX (`USBAudioStream`), S/PDIF decoding (`SPDIFInputESP32`), `VolumeMeter` metering and audio detection, optional `QualityAnalysisStream` and UART0 debug CLI, Wi-Fi/AP and captive portal DNS, `esp_http_server` (WebSocket + HTTP), the low-priority `AudioRealFFT` task, LCD rendering (`TFT_eSPI`), capacitive touch (`bb_captouch`), rotary encoder/button polling (`ESP32Encoder` + `Bounce2`), Control/Status GPIO and amp fault-retry monitoring, and debounced NVS persistence. Shared parameters are passed to Core 1 via lock-free atomics and double-buffered structs.


### Pinout

| Pin | Function | Direction | Pull Resistors |
| --- | --- | --- | --- |
| 4 | Codec error latch | Input | None (driven by error latch; no internal pull) |
| 5 | Codec I2S BCLK | Output | External pull-up (no internal pull) |
| 6 | Codec I2S WCLK | Output | External pull-up (no internal pull) |
| 7 | Codec I2S DOUT | Output | External pull-up (no internal pull) |
| 15 | Codec I2S DIN | Input | External pull-up (no internal pull) |
| 16 | Bluetooth I2S BCLK | Output | None (no internal pull) |
| 17 | Bluetooth I2S WCLK | Output | None (no internal pull) |
| 18 | Bluetooth I2S DIN | Input | None (driven by ESP32-BT; no internal pull) |
| 8 | Bluetooth I2S DOUT | Output | None (drive `LOW`; unused) |
| 19 | USB D- | Bidirectional | None (USB OTG differential pair; never enable internal pulls) |
| 20 | USB D+ | Bidirectional | None (USB OTG differential pair; never enable internal pulls) |
| 9 | Encoder switch | Input | External pull-up (no internal pull) |
| 10 | LCD SPI CSn | Output | None (no internal pull) |
| 11 | LCD SPI MOSI | Output | None (no internal pull) |
| 12 | LCD SPI SCLK | Output | None (no internal pull) |
| 13 | LCD SPI MISO | Input | None (no internal pull) |
| 14 | LCD CTP reset n | Output | External pull-down (holds CTP in reset at boot; no internal pull) |
| 21 | LCD CTP interrupt n | Input | External pull-up (no internal pull) |
| 47 | LCD CTP SCL | Output | External pull-up (I2C; no internal pull) |
| 48 | LCD CTP SDA | Bidirectional | External pull-up (I2C; no internal pull) |
| 35 | **N16R8:** Reserved (Octal PSRAM)<br>**N8R2:** SPDIF | **N16R8:** Internal / NC<br>**N8R2:** Input | **N16R8:** None (unconnected; reserved for OPI PSRAM)<br>**N8R2:** External pull-up (no internal pull) |
| 36 | **N16R8:** Reserved (Octal PSRAM)<br>**N8R2:** LCD reset n | **N16R8:** Internal / NC<br>**N8R2:** Output | **N16R8:** None (unconnected; reserved for OPI PSRAM)<br>**N8R2:** External pull-down (holds LCD in reset at boot; no internal pull) |
| 37 | **N16R8:** Reserved (Octal PSRAM)<br>**N8R2:** LCD RS | **N16R8:** Internal / NC<br>**N8R2:** Output | **N16R8:** None (unconnected; reserved for OPI PSRAM)<br>**N8R2:** External pull-down (no internal pull) |
| 38 | LCD backlight PWM | Output | External pull-down (keeps backlight off at boot; no internal pull) |
| 39 | Amplifier fault n | Input | External pull-up (no internal pull) |
| 40 | Audio jack detect | Input | Internal pull-down (no external pull; ensures LOW when jack is open/unplugged) |
| 41 | Amplifier clip/OTW n | Input | External pull-up (no internal pull) |
| 42 | Amplifier Reset n | Output | External pull-down (holds amp in reset at boot; no internal pull) |
| 2 | Encoder A | Input | External pull-up (no internal pull) |
| 1 | Encoder B | Input | External pull-up (no internal pull) |
| 3 | **N16R8:** SPDIF (`JTAGMODE` / JTAG signal source strap)<br>**N8R2:** `JTAGMODE` (Hardware Strap) | **N16R8:** Input<br>**N8R2:** Hardware Strap | External pull-up (on `GPIO 3`; ignored at boot when `EFUSE_STRAP_JTAG_SEL = 0`; no internal pull) |
| 46 | **N16R8:** LCD reset n (`BOOTMODE2` / Boot mode & ROM log print strap)<br>**N8R2:** `BOOTMODE2` (Hardware Strap) | **N16R8:** Output<br>**N8R2:** Hardware Strap | External pull-down (on `GPIO 46`; holds strap LOW and N16R8 LCD in reset at boot; no internal pull) |
| 45 | **N16R8:** LCD RS (`SPIMODE` / `VDD_SPI` voltage select strap)<br>**N8R2:** `SPIMODE` (Hardware Strap) | **N16R8:** Output<br>**N8R2:** Hardware Strap | External pull-down (on `GPIO 45`; LOW = 3.3 V `VDD_SPI` at boot; no internal pull) |
| 0 | BOOTMODE (`GPIO0` / SPI vs. Joint Download boot strap) | Hardware Strap | External pull-up (HIGH = SPI boot, LOW = download; do not override; no internal pull) |


## Codec Configuration

The TI TAC5242 codec is hardware strapped in the following configuration (no MCLK pin required—derives internal clocks from BCLK in Target I2S mode; standard Philips I2S 32-bit MSB-first):

| Pin | Hardware strap | Function |
| --- | --- | --- |
| MD0 | 0 Ohm to GND | Target I2S Mode |
| MD1 | High | Target mode AVDD=3.3V, 32 bit samples, low latency phase filter|
| MD2 | High | Target mode AVDD=3.3V, 32 bit samples, low latency phase filter |
| MD3 | Low | Target I2S mode disabled input cap quick charge, HPF -3dB cutoff of 0.000021*fs |
| MD4 | Low | Analog configuration of AC couple differential input and line level differential output |
| MD5 | Low | Analog configuration of AC couple differential input and line level differential output |