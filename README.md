# Preamp ESP32

ESP32 firmware for Bluetooth audio and codec I2S, with amplifier status
monitoring, a Wi-Fi dashboard, and an ILI9341 display on the ESP32-S3.
An S3 rotary encoder controls output volume and mute.

## PlatformIO environments

- `esp32-s3-main`: main preamp firmware for the ESP32-S3.
- `esp32-bt`: Bluetooth coprocessor firmware for the ESP32.

Build or upload an environment from the project directory:

```sh
pio run -e esp32-s3-main
pio run -e esp32-s3-main -t upload
pio device monitor -e esp32-s3-main
```

Replace `esp32-s3-main` with `esp32-bt` to build, upload, or monitor the
coprocessor environment.

## ESP32-S3 display and touch wiring

The display is a 320x240 ILI9341V SPI TFT. Its TFT_eSPI setup is in
[`include/tft_espi_setup.h`](include/tft_espi_setup.h), with TFT pin numbers
defined in [`include/pins.h`](include/pins.h).

The display shows left and right codec-output peak levels in dBFS. The
dashboard's **Display** slider controls backlight PWM from 0 to 255; the
selected level is saved in NVS and restored at startup.

The S3 encoder uses GPIO 1 for B, GPIO 2 for A, and GPIO 9 for its
active-low push switch. Rotate it to adjust digital output volume in 2%
steps; press it to toggle mute. The dashboard also provides volume and mute
controls and reports their current state. Volume defaults to 100% and
unmuted on startup.

The FT6336G reset and I2C interface are initialized, but touch events are not
read or used yet. FT6336G is an I2C capacitive-touch controller; TFT_eSPI's
built-in touch functions target SPI touch controllers and are not used here.

## USB audio input

The ESP32-S3 presents a USB Audio playback device over its native USB-OTG port.
It accepts stereo 24-bit audio at 96 kHz and mixes it with the Bluetooth and
codec inputs while the host is streaming. The dashboard includes a stereo USB
input level meter. USB-OTG/TinyUSB mode is enabled for this environment, with
USB CDC-on-boot disabled so the port can be used for audio.

## Wi-Fi dashboard

The firmware attempts to join saved Wi-Fi credentials. If none are available
or the connection fails, it starts the `Preamp-Setup` access point. The
access-point name, password, and dashboard URL are shown on the TFT. The
dashboard URL is also printed to the serial monitor. Use the dashboard to
configure Wi-Fi, view audio and amplifier status, and adjust display
brightness, output volume, and mute.
