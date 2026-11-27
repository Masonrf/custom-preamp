#include <Arduino.h>
#include "AudioTools.h"
#include "AudioTools/Communication/USB/USBAudioStream.h"
#include "amplifier_controller.h"
#include "audio_config.h"
#include "display_controller.h"
#include "pins.h"
#include "volume_controller.h"
#include "web_dashboard.h"

namespace {

constexpr size_t MIX_FRAME_COUNT = 128;
constexpr size_t MIX_SAMPLE_COUNT =
    MIX_FRAME_COUNT * audio_config::I2S_CHANNELS;
constexpr int MIX_INPUT_WEIGHT = 100;
constexpr int MIX_CONTAINER_BITS = sizeof(int32_t) * 8;
constexpr size_t BT_CONVERSION_BUFFER_SAMPLES = 64;
constexpr size_t USB_SAMPLE_BYTES = 3;
constexpr size_t USB_CONVERSION_BUFFER_BYTES =
    MIX_SAMPLE_COUNT * USB_SAMPLE_BYTES;

I2SStream bluetoothLinkI2S;
I2SStream codecI2S;
USBAudioStream usbAudio;
WebDashboard dashboard;
AmplifierController amplifierController;
DisplayController displayController;
VolumeController volumeController;

void serviceBackground() {
  amplifierController.loop();
  dashboard.loop();
  volumeController.loop();
  displayController.setAudioStatus(volumeController.volumePercent(),
                                   volumeController.muted());
  displayController.loop();
}

class BluetoothMixerInput : public AudioStream {
 public:
  explicit BluetoothMixerInput(I2SStream &input) : input(input) {}

  size_t readBytes(uint8_t *data, size_t length) override {
    if (length % sizeof(int32_t) != 0) {
      return 0;
    }

    int16_t input_samples[BT_CONVERSION_BUFFER_SAMPLES];
    int32_t *output_samples = reinterpret_cast<int32_t *>(data);
    const size_t requested_samples = length / sizeof(int32_t);
    size_t converted_samples = 0;

    while (converted_samples < requested_samples) {
      const size_t chunk_samples =
          min(BT_CONVERSION_BUFFER_SAMPLES,
              requested_samples - converted_samples);
      const size_t samples_read = audio_tools::readSamples<int16_t>(
          &input, input_samples, chunk_samples, 5);
      for (size_t sample = 0; sample < samples_read; ++sample) {
        output_samples[converted_samples + sample] =
            static_cast<int32_t>(input_samples[sample]) * 65536;
      }
      dashboard.recordBluetoothInput(output_samples + converted_samples,
                                     samples_read);
      converted_samples += samples_read;
      if (samples_read != chunk_samples) {
        break;
      }
    }
    return converted_samples * sizeof(int32_t);
  }

 private:
  I2SStream &input;
};

class MeteredCodecInput : public AudioStream {
 public:
  explicit MeteredCodecInput(I2SStream &input) : input(input) {}

  size_t readBytes(uint8_t *data, size_t length) override {
    const size_t bytes_read = input.readBytes(data, length);
    dashboard.recordCodecInput(reinterpret_cast<int32_t *>(data),
                               bytes_read / sizeof(int32_t));
    return bytes_read;
  }

 private:
  I2SStream &input;
};

class MeteredUsbInput : public AudioStream {
 public:
  explicit MeteredUsbInput(USBAudioStream &input) : input(input) {}

  size_t readBytes(uint8_t *data, size_t length) override {
    if (length % sizeof(int32_t) != 0 || !input.isStreamingActiveRx()) {
      return 0;
    }

    int32_t *output_samples = reinterpret_cast<int32_t *>(data);
    const size_t requested_samples =
        min(length / sizeof(int32_t), MIX_SAMPLE_COUNT);
    const size_t requested_bytes = requested_samples * USB_SAMPLE_BYTES;
    if (requested_samples % audio_config::I2S_CHANNELS != 0 ||
        input.available() < static_cast<int>(requested_bytes)) {
      return 0;
    }

    const size_t bytes_read = input.readBytes(usb_buffer, requested_bytes);
    const size_t samples_read = bytes_read / USB_SAMPLE_BYTES;
    for (size_t sample = 0; sample < samples_read; ++sample) {
      const uint8_t *packed_sample = usb_buffer + sample * USB_SAMPLE_BYTES;
      int32_t value = static_cast<int32_t>(packed_sample[0]) |
                      (static_cast<int32_t>(packed_sample[1]) << 8) |
                      (static_cast<int32_t>(packed_sample[2]) << 16);
      if ((value & 0x00800000) != 0) {
        value |= static_cast<int32_t>(0xFF000000);
      }
      output_samples[sample] =
          static_cast<int32_t>(static_cast<int64_t>(value) * 256);
    }
    dashboard.recordUsbInput(output_samples, samples_read);
    return samples_read * sizeof(int32_t);
  }

 private:
  USBAudioStream &input;
  uint8_t usb_buffer[USB_CONVERSION_BUFFER_BYTES];
};

BluetoothMixerInput bluetoothMixerInputStream(bluetoothLinkI2S);
MeteredCodecInput codecMixerInputStream(codecI2S);
MeteredUsbInput usbMixerInputStream(usbAudio);
InputMixer<int32_t, int64_t> inputMixer;
int bluetoothMixerInput = -1;
int codecMixerInput = -1;
int usbMixerInput = -1;

bool beginI2S(I2SStream &stream, int port, int bitsPerSample, int bclk,
              int wclk, int dout, int din, bool isMaster) {
  auto config = stream.defaultConfig(RXTX_MODE);
  config.sample_rate = audio_config::I2S_SAMPLE_RATE;
  config.bits_per_sample = bitsPerSample;
  config.channels = audio_config::I2S_CHANNELS;
  config.i2s_format = I2S_STD_FORMAT;
  config.buffer_count = 8;
  config.buffer_size = 256;
  config.port_no = port;
  config.is_master = isMaster;
  config.pin_bck = bclk;
  config.pin_ws = wclk;
  config.pin_data = dout;
  config.pin_data_rx = din;

  return stream.begin(config);
}

bool beginAudioInterfaces() {
  if (!beginI2S(bluetoothLinkI2S, 0, audio_config::BT_LINK_BITS_PER_SAMPLE,
                pins::S3_BT_I2S_BCLK,
                pins::S3_BT_I2S_WCLK, pins::S3_BT_I2S_DOUT,
                pins::S3_BT_I2S_DIN, true)) {
    return false;
  }
  if (!beginI2S(codecI2S, 1, audio_config::CODEC_BITS_PER_SAMPLE,
                pins::S3_CODEC_I2S_BCLK,
                pins::S3_CODEC_I2S_WCLK, pins::S3_CODEC_I2S_DOUT,
                pins::S3_CODEC_I2S_DIN, true)) {
    bluetoothLinkI2S.end();
    return false;
  }

  auto usb_config = usbAudio.defaultConfig(RX_MODE);
  usb_config.copyFrom(
      AudioInfo(audio_config::I2S_SAMPLE_RATE, audio_config::I2S_CHANNELS, 24));
  usb_config.begin_usb = true;
  usb_config.rx_start_fill_percent = 0;
  if (!usbAudio.begin(usb_config)) {
    codecI2S.end();
    bluetoothLinkI2S.end();
    return false;
  }

  if (!inputMixer.begin(
          AudioInfo(audio_config::I2S_SAMPLE_RATE, audio_config::I2S_CHANNELS,
                    MIX_CONTAINER_BITS))) {
    usbAudio.end();
    codecI2S.end();
    bluetoothLinkI2S.end();
    return false;
  }

  bluetoothMixerInput =
      inputMixer.add(bluetoothMixerInputStream, MIX_INPUT_WEIGHT);
  codecMixerInput =
      inputMixer.add(codecMixerInputStream, MIX_INPUT_WEIGHT);
  usbMixerInput = inputMixer.add(usbMixerInputStream, 0);
  if (bluetoothMixerInput < 0 || codecMixerInput < 0 || usbMixerInput < 0) {
    inputMixer.end();
    usbAudio.end();
    codecI2S.end();
    bluetoothLinkI2S.end();
    return false;
  }
  return true;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);
  pinMode(pins::S3_CODEC_JACK_DETECT, INPUT);
  amplifierController.begin();
  if (!displayController.begin()) {
    Serial.println("Failed to initialize TFT display controls");
  }

  if (!beginAudioInterfaces()) {
    Serial.println("Failed to initialize audio interfaces");
    while (true) {
      delay(1000);
    }
  }
  if (!volumeController.begin(
          codecI2S, AudioInfo(audio_config::I2S_SAMPLE_RATE,
                              audio_config::I2S_CHANNELS, MIX_CONTAINER_BITS))) {
    Serial.println("Failed to initialize audio volume stream");
    while (true) {
      delay(1000);
    }
  }
  dashboard.begin(amplifierController, displayController, volumeController);
}

void loop() {
  static int32_t mixed_samples[MIX_SAMPLE_COUNT];
  static int32_t discarded_codec_samples[MIX_SAMPLE_COUNT];
  const bool codec_input_connected =
      digitalRead(pins::S3_CODEC_JACK_DETECT) == HIGH;

  inputMixer.setWeight(codecMixerInput,
                       codec_input_connected ? MIX_INPUT_WEIGHT : 0);
  inputMixer.setWeight(
      usbMixerInput,
      usbAudio.isStreamingActiveRx() ? MIX_INPUT_WEIGHT : 0);
  const size_t mixed_bytes = inputMixer.readBytes(
      reinterpret_cast<uint8_t *>(mixed_samples), sizeof(mixed_samples));
  if (mixed_bytes != sizeof(mixed_samples)) {
    Serial.println("Incomplete I2S input block; skipping output");
    serviceBackground();
    return;
  }

  if (!codec_input_connected &&
      codecMixerInputStream.readBytes(
          reinterpret_cast<uint8_t *>(discarded_codec_samples),
          sizeof(discarded_codec_samples)) !=
          sizeof(discarded_codec_samples)) {
    Serial.println("Incomplete I2S input block; skipping mix");
    serviceBackground();
    return;
  }

  const size_t output_bytes =
      volumeController.write(
          reinterpret_cast<const uint8_t *>(mixed_samples),
          sizeof(mixed_samples));
  dashboard.recordCodecOutput(mixed_samples,
                              output_bytes / sizeof(mixed_samples[0]));
  displayController.recordCodecOutput(
      mixed_samples, output_bytes / sizeof(mixed_samples[0]));
  serviceBackground();
}
