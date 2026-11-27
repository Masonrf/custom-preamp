#include <Arduino.h>
#include "AudioTools.h"
#include "BluetoothA2DPSink.h"
#include "audio_config.h"
#include "pins.h"

namespace {

I2SStream bluetoothLinkI2S;
ResampleStream bluetoothResampler(bluetoothLinkI2S);
BluetoothA2DPSink a2dp_sink;

constexpr char BT_DEVICE_NAME[] = "Preamp";
int led_counter = 0;

bool beginI2S() {
  auto config = bluetoothLinkI2S.defaultConfig(RXTX_MODE);
  config.sample_rate = audio_config::I2S_SAMPLE_RATE;
  config.bits_per_sample = audio_config::BT_LINK_BITS_PER_SAMPLE;
  config.channels = audio_config::I2S_CHANNELS;
  config.i2s_format = I2S_STD_FORMAT;
  config.buffer_count = 8;
  config.buffer_size = 256;
  config.port_no = 0;
  config.is_master = false;
  config.pin_bck = pins::BT_I2S_BCLK;
  config.pin_ws = pins::BT_I2S_WCLK;
  config.pin_data = pins::BT_I2S_DOUT;
  config.pin_data_rx = pins::BT_I2S_DIN;

  if (!bluetoothLinkI2S.begin(config)) {
    return false;
  }

  return bluetoothResampler.begin(
      AudioInfo(a2dp_sink.sample_rate(), audio_config::I2S_CHANNELS,
                audio_config::A2DP_PCM_BITS_PER_SAMPLE),
      audio_config::I2S_SAMPLE_RATE);
}

void writeBluetoothAudioToI2S(const uint8_t *data, uint32_t length) {
  bluetoothResampler.write(data, length);
}

void updateBluetoothSampleRate(uint16_t sampleRate) {
  bluetoothResampler.setAudioInfo(
      AudioInfo(sampleRate, audio_config::I2S_CHANNELS,
                audio_config::A2DP_PCM_BITS_PER_SAMPLE));
}

}  // namespace

void setup() {
  Serial.begin(115200);
  AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

  pinMode(pins::BT_STATUS_LED, OUTPUT);
  digitalWrite(pins::BT_STATUS_LED, LOW);

  if (!beginI2S()) {
    Serial.println("Failed to initialize Bluetooth I2S");
    while (true) {
      delay(1000);
    }
  }

  a2dp_sink.set_stream_reader(writeBluetoothAudioToI2S, false);
  a2dp_sink.set_sample_rate_callback(updateBluetoothSampleRate);
  a2dp_sink.set_auto_reconnect(true, 3);
  a2dp_sink.start(BT_DEVICE_NAME);
}

void loop() {
  delay(10);
  if (led_counter >= 50) {
    digitalWrite(pins::BT_STATUS_LED, !digitalRead(pins::BT_STATUS_LED));
    led_counter = 0;
  } else {
    led_counter++;
  }
}
