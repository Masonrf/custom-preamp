#include <unity.h>
#include <Arduino.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <esp_heap_caps.h>

#include "config.h"

#if defined(CONFIG_IDF_TARGET_ESP32S3)
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <Wire.h>
#include <bb_captouch.h>
#include <driver/rtc_io.h>

#include "pins_host.h"
#include "telemetry.h"

#include "../../src/host/hw/settings_store.h"
#include "../../src/host/hw/settings_store.cpp"
#include "../../src/host/hw/board_hw.h"
#include "../../src/host/hw/board_hw.cpp"
#include "../../src/host/audio/fft_processor.h"
#include "../../src/host/audio/fft_processor.cpp"
#include "../../src/host/audio/spdif_input_esp32.h"
#include "../../src/host/audio/spdif_input_esp32.cpp"

namespace {

using namespace audio_tools;

BoardHw g_hw;

// ---------------------------------------------------------------------------
// 1. ESP32-S3 SoC, Flash, Internal SRAM, and PSRAM Hardware Integrity
// ---------------------------------------------------------------------------
void test_soc_flash_sram_and_psram_integrity() {
    TEST_ASSERT_EQUAL_UINT32(240u, ESP.getCpuFreqMHz());
    TEST_ASSERT_TRUE(ESP.getFlashChipSize() >= (8u * 1024u * 1024u));
    TEST_ASSERT_TRUE_MESSAGE(psramFound(), "PSRAM not detected on ESP32-S3 host!");
    TEST_ASSERT_TRUE_MESSAGE(ESP.getPsramSize() >= (2u * 1024u * 1024u), "PSRAM size < 2 MB");

    const size_t freeSram = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    TEST_ASSERT_TRUE_MESSAGE(freeSram > 120000u, "Boot free internal SRAM unexpectedly low");

    // Pattern write / readback test across 256 KB of external PSRAM
    constexpr size_t kTestWords = 65536u;  // 256 KB
    uint32_t* p = static_cast<uint32_t*>(
        heap_caps_malloc(kTestWords * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    TEST_ASSERT_NOT_NULL(p);
    TEST_ASSERT_TRUE(esp_ptr_external_ram(p));

    for (size_t i = 0; i < kTestWords; ++i) {
        p[i] = static_cast<uint32_t>(i * 2654435761u) ^ 0xA55A3C69u;
    }
    for (size_t i = 0; i < kTestWords; ++i) {
        const uint32_t want = static_cast<uint32_t>(i * 2654435761u) ^ 0xA55A3C69u;
        TEST_ASSERT_EQUAL_UINT32(want, p[i]);
    }
    heap_caps_free(p);
}

// ---------------------------------------------------------------------------
// 2. SettingsStore Clamping/Sanitization + Non-Destructive NVS Round-Trip
// ---------------------------------------------------------------------------
void test_settings_store_clamping_and_nvs_roundtrip() {
    TEST_ASSERT_EQUAL_UINT8(5u,   SettingsStore::clampBacklightPct(0u));
    TEST_ASSERT_EQUAL_UINT8(100u, SettingsStore::clampBacklightPct(200u));
    TEST_ASSERT_EQUAL_UINT8(50u,  SettingsStore::clampBacklightPct(50u));

    TEST_ASSERT_EQUAL_UINT16(0u,     SettingsStore::clampAmpOnDelayMs(0u));
    TEST_ASSERT_EQUAL_UINT16(10000u, SettingsStore::clampAmpOnDelayMs(60000u));
    TEST_ASSERT_EQUAL_UINT16(0u,     SettingsStore::clampAmpOffDelaySec(0u));     // Never
    TEST_ASSERT_EQUAL_UINT16(10u,    SettingsStore::clampAmpOffDelaySec(3u));
    TEST_ASSERT_EQUAL_UINT16(3600u,  SettingsStore::clampAmpOffDelaySec(9999u));

    TEST_ASSERT_FLOAT_WITHIN(0.01f, VOLUME_MIN_DB, SettingsStore::clampVolumeDb(-120.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, VOLUME_MAX_DB, SettingsStore::clampVolumeDb(12.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, VOLUME_MIN_DB, SettingsStore::clampVolumeDb(NAN));

    TEST_ASSERT_EQUAL_INT8(-100, SettingsStore::clampPanPct(-127));
    TEST_ASSERT_EQUAL_INT8(100,  SettingsStore::clampPanPct(127));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(FftSource::Output),
                            static_cast<uint8_t>(SettingsStore::clampFftSource(99u)));

    char cleanName[32]{};
    SettingsStore::sanitizeDeviceName("  --my_preamp!@# 2-- ", cleanName, sizeof(cleanName));
    TEST_ASSERT_EQUAL_STRING("my-preamp2", cleanName);
    SettingsStore::sanitizeDeviceName("!!!", cleanName, sizeof(cleanName));
    TEST_ASSERT_EQUAL_STRING(DEFAULT_DEVICE_NAME, cleanName);

    // Non-destructive read-only check on real production namespace ("preamp")
    Preferences prodPrefs;
    TEST_ASSERT_TRUE(prodPrefs.begin(NVS_NAMESPACE, true));
    prodPrefs.end();

    // Isolated write/read/erase round-trip on scratch namespace ("preamp_ut")
    Preferences utPrefs;
    TEST_ASSERT_TRUE(utPrefs.begin("preamp_ut", false));
    TEST_ASSERT_TRUE(utPrefs.putUInt("magic", 0xCAFE1234u) > 0u);
    TEST_ASSERT_TRUE(utPrefs.putString("label", "hw-test") > 0u);
    utPrefs.end();

    TEST_ASSERT_TRUE(utPrefs.begin("preamp_ut", false));
    TEST_ASSERT_EQUAL_UINT32(0xCAFE1234u, utPrefs.getUInt("magic", 0u));
    char readBuf[16]{};
    utPrefs.getString("label", readBuf, sizeof(readBuf));
    TEST_ASSERT_EQUAL_STRING("hw-test", readBuf);
    TEST_ASSERT_TRUE(utPrefs.clear());
    utPrefs.end();
}

// ---------------------------------------------------------------------------
// 3. BoardHw Safe Boot GPIOs, Amp Auto-Standby Clamping & Rotary Encoder PCNT
// ---------------------------------------------------------------------------
void test_board_hw_safe_boot_gpios_and_amp_fsm() {
    g_hw.initSafeBootGpios();

    // Safe boot guarantees: amp held in reset, unused BT DOUT LOW, backlight LOW
    TEST_ASSERT_EQUAL(LOW, digitalRead(PIN_AMP_RESET_N));
    TEST_ASSERT_EQUAL(LOW, digitalRead(PIN_BT_I2S_DOUT));
    TEST_ASSERT_EQUAL(LOW, digitalRead(PIN_LCD_BL));

    BoardStatus st = g_hw.status();
    TEST_ASSERT_TRUE(st.ampInReset);
    TEST_ASSERT_FALSE(st.ampFault);  // Masked while in reset

    // Verify timer clamping via BoardHw accessors
    g_hw.setAmpOnDelayMs(25000u);
    TEST_ASSERT_EQUAL_UINT16(AMP_ON_DELAY_MAX_MS, g_hw.ampOnDelayMs());
    g_hw.setAmpOffDelaySec(5u);
    TEST_ASSERT_EQUAL_UINT16(AMP_OFF_DELAY_MIN_SEC, g_hw.ampOffDelaySec());
    g_hw.setAmpOnDelayMs(AMP_ON_DELAY_DEFAULT_MS);
    g_hw.setAmpOffDelaySec(AMP_OFF_DELAY_DEFAULT_SEC);

    // Complete startup into StandbyReset (AMP OFF because ampOffDelaySec > 0)
    g_hw.completeStartupSequence();
    st = g_hw.status();
    TEST_ASSERT_TRUE(st.ampInReset);
    TEST_ASSERT_TRUE(st.ampStandby);
    TEST_ASSERT_FALSE(st.ampFault);
    TEST_ASSERT_EQUAL(LOW, digitalRead(PIN_AMP_RESET_N));
}

void test_rotary_encoder_pcnt_and_switch() {
    TEST_ASSERT_TRUE(g_hw.beginEncoder());
    g_hw.update();
    // No physical twist/press during automated test -> delta 0 and no spurious press
    TEST_ASSERT_EQUAL_INT32(0, g_hw.consumeEncoderDelta());
    TEST_ASSERT_FALSE(g_hw.consumeButtonPressed());
}

// ---------------------------------------------------------------------------
// 4. ILI9341V LCD (FSPI @ 20 MHz), PSRAM 320x240 Sprite & 32 kHz LEDC Backlight
// ---------------------------------------------------------------------------
void test_lcd_ili9341_psram_sprite_and_32khz_backlight() {
    TFT_eSPI tft;
    TFT_eSprite sprite(&tft);

    tft.init();
    tft.setRotation(LCD_ROTATION);
    tft.invertDisplay(true);
    tft.writecommand(TFT_MADCTL);
    tft.writedata(TFT_MAD_MV | TFT_MAD_BGR);

    sprite.setAttribute(PSRAM_ENABLE, true);
    sprite.setColorDepth(16);
    void* buf = sprite.createSprite(LCD_WIDTH, LCD_HEIGHT);
    TEST_ASSERT_NOT_NULL_MESSAGE(buf, "320x240 RGB565 TFT_eSprite allocation failed");
    TEST_ASSERT_TRUE_MESSAGE(esp_ptr_external_ram(buf), "TFT_eSprite should live in PSRAM");

    // Push a small test banner over 20 MHz FSPI and measure transfer latency
    sprite.fillSprite(TFT_BLACK);
    sprite.fillRect(0, 0, 120, 24, TFT_DARKGREEN);
    const uint32_t t0 = micros();
    sprite.pushSprite(0, 0, 0, 0, 120, 24);
    const uint32_t spiUs = micros() - t0;
    Serial.printf("[HW-UT] LCD 120x24 SPI push @ 20 MHz: %lu us\n", static_cast<unsigned long>(spiUs));
    TEST_ASSERT_LESS_THAN_UINT32(15000u, spiUs);

    sprite.deleteSprite();

    // 32 kHz 10-bit LEDC backlight PWM on GPIO 38
    TEST_ASSERT_TRUE(ledcAttach(PIN_LCD_BL, LCD_BL_PWM_FREQ_HZ, LCD_BL_PWM_RES_BITS));
    ledcWrite(PIN_LCD_BL, 512u);  // 50%
    delay(20);
    ledcWrite(PIN_LCD_BL, 0u);
    ledcDetach(PIN_LCD_BL);
    pinMode(PIN_LCD_BL, OUTPUT);
    digitalWrite(PIN_LCD_BL, LOW);
}

// ---------------------------------------------------------------------------
// 5. FT6336G Capacitive Touch Panel Live I2C Probe (SDA=48, SCL=47, 400 kHz)
// ---------------------------------------------------------------------------
void test_ft6336g_touch_controller_i2c_live() {
    BBCapTouch touch;
    const int rc = touch.init(PIN_CTP_SDA, PIN_CTP_SCL, PIN_CTP_RST, PIN_CTP_INT, CTP_I2C_FREQ_HZ);
    TEST_ASSERT_EQUAL_INT_MESSAGE(CT_SUCCESS, rc, "FT6336G bb_captouch init failed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(CT_TYPE_FT6X36, touch.sensorType(), "Unexpected touch sensor type");

    touch.setOrientation(CTP_ORIENTATION_DEG, CTP_NATIVE_WIDTH, CTP_NATIVE_HEIGHT);

    // Perform a live I2C read from the FT6336G and confirm ACK + valid chip/vendor register
    TOUCHINFO ti{};
    (void)touch.getSamples(&ti);

    Wire.beginTransmission(CTP_I2C_ADDR);
    Wire.write(0xA8);  // FT6336G FocalTech Vendor ID register (0x11)
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, Wire.endTransmission(false), "FT6336G I2C address 0x38 did not ACK");
    const uint8_t got = Wire.requestFrom(static_cast<uint8_t>(CTP_I2C_ADDR), static_cast<uint8_t>(1u));
    TEST_ASSERT_EQUAL_UINT8(1u, got);
    const uint8_t vendorId = Wire.read();
    Serial.printf("[HW-UT] FT6336G I2C 0x38 ACK OK, vendorId=0x%02X\n", vendorId);
    TEST_ASSERT_NOT_EQUAL_UINT8(0x00u, vendorId);
    TEST_ASSERT_NOT_EQUAL_UINT8(0xFFu, vendorId);
}

// ---------------------------------------------------------------------------
// 6. TI TAC5242 Codec I2S0 Full-Duplex Leader + Live Hardware Clock-Lock Check
// ---------------------------------------------------------------------------
void test_codec_i2s0_full_duplex_and_tac5242_clock_lock() {
    rtc_gpio_deinit(static_cast<gpio_num_t>(PIN_CODEC_I2S_DIN));

    I2SStream codecI2s;
    auto cfg = codecI2s.defaultConfig(RXTX_MODE);
    cfg.port_no         = 0;
    cfg.is_master       = true;
    cfg.i2s_format      = I2S_STD_FORMAT;
    cfg.sample_rate     = AUDIO_SAMPLE_RATE;
    cfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    cfg.channels        = AUDIO_CHANNELS;
    cfg.pin_bck         = PIN_CODEC_I2S_BCLK;
    cfg.pin_ws          = PIN_CODEC_I2S_WCLK;
    cfg.pin_data        = PIN_CODEC_I2S_DOUT;
    cfg.pin_data_rx     = PIN_CODEC_I2S_DIN;
    cfg.pin_mck         = -1;
    cfg.buffer_count    = 4;
    cfg.buffer_size     = 256;
    cfg.auto_clear      = true;
    cfg.use_apll        = false;
    TEST_ASSERT_TRUE_MESSAGE(codecI2s.begin(cfg), "I2S0 Codec RXTX init failed");

    constexpr size_t kBlockBytes = 256u * AUDIO_CHANNELS * sizeof(int32_t);
    static int32_t rxBuf[256u * AUDIO_CHANNELS];
    static int32_t txBuf[256u * AUDIO_CHANNELS]{};

    // Prime TX DMA and pump 16 blocks (~42.7 ms at 96 kHz)
    for (int i = 0; i < 4; ++i) {
        codecI2s.write(reinterpret_cast<const uint8_t*>(txBuf), kBlockBytes);
    }

    const uint32_t t0 = micros();
    constexpr int kBlocks = 16;
    for (int b = 0; b < kBlocks; ++b) {
        const size_t r = codecI2s.readBytes(reinterpret_cast<uint8_t*>(rxBuf), kBlockBytes);
        TEST_ASSERT_EQUAL_UINT32(kBlockBytes, r);
        const size_t w = codecI2s.write(reinterpret_cast<const uint8_t*>(txBuf), kBlockBytes);
        TEST_ASSERT_EQUAL_UINT32(kBlockBytes, w);
    }
    const uint32_t elapsedUs = micros() - t0;
    // 16 * 256 / 96000 = 42.67 ms (allow +/- 15 ms for initial DMA priming)
    Serial.printf("[HW-UT] Codec I2S0 16x256 frm @ 96 kHz elapsed=%lu us, CODEC_ERR=%d, JACK=%d\n",
                  static_cast<unsigned long>(elapsedUs),
                  digitalRead(PIN_CODEC_ERR),
                  digitalRead(PIN_ANALOG_JACK_DET));
    TEST_ASSERT_TRUE_MESSAGE(elapsedUs >= 25000u && elapsedUs <= 65000u, "I2S0 96 kHz DMA pacing out of range");
    TEST_ASSERT_EQUAL_MESSAGE(LOW, digitalRead(PIN_CODEC_ERR), "TAC5242 CODEC_ERR latch is HIGH!");

    codecI2s.end();
}

// ---------------------------------------------------------------------------
// 7. Bluetooth I2S1 Leader RX DMA Live Check
// ---------------------------------------------------------------------------
void test_bt_i2s1_leader_rx_dma() {
    I2SStream btI2s;
    auto cfg = btI2s.defaultConfig(RX_MODE);
    cfg.port_no         = 1;
    cfg.is_master       = true;
    cfg.i2s_format      = I2S_STD_FORMAT;
    cfg.sample_rate     = AUDIO_SAMPLE_RATE;
    cfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    cfg.channels        = AUDIO_CHANNELS;
    cfg.pin_bck         = PIN_BT_I2S_BCLK;
    cfg.pin_ws          = PIN_BT_I2S_WCLK;
    cfg.pin_data_rx     = PIN_BT_I2S_DIN;
    cfg.pin_data        = -1;
    cfg.pin_mck         = -1;
    cfg.buffer_count    = 4;
    cfg.buffer_size     = 256;
    cfg.auto_clear      = true;
    cfg.use_apll        = false;
    TEST_ASSERT_TRUE_MESSAGE(btI2s.begin(cfg), "I2S1 BT RX init failed");
    static_cast<I2SDriverESP32V1*>(btI2s.driver())->setWaitTimeReadMs(20);

    constexpr size_t kBlockBytes = 256u * AUDIO_CHANNELS * sizeof(int32_t);
    static int32_t rxBuf[256u * AUDIO_CHANNELS];
    for (int b = 0; b < 8; ++b) {
        const size_t r = btI2s.readBytes(reinterpret_cast<uint8_t*>(rxBuf), kBlockBytes);
        TEST_ASSERT_EQUAL_UINT32(kBlockBytes, r);
    }
    btI2s.end();
}

// ---------------------------------------------------------------------------
// 8. S/PDIF RMT RX DMA Peripheral Init & Clean Teardown (GPIO 3)
// ---------------------------------------------------------------------------
void test_spdif_rmt_rx_peripheral_lifecycle() {
    SPDIFInputESP32 spdif;
    auto cfg = spdif.defaultConfig();
    cfg.input_pin       = PIN_SPDIF_IN;
    cfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    cfg.core            = 0;

    TEST_ASSERT_TRUE_MESSAGE(spdif.begin(cfg), "SPDIFInputESP32 RMT RX DMA init failed");
    delay(50);
    // Should not crash or panic when idle; teardown must cleanly release RMT + task
    spdif.end();
    delay(20);
    TEST_ASSERT_FALSE(spdif.isLocked());
}

// ---------------------------------------------------------------------------
// 9. FftProcessor (4096-pt AudioRealFFT + Kaiser 13.5 + Core 0 Task) Live Test
// ---------------------------------------------------------------------------
void test_fft_processor_4096pt_kaiser_on_device() {
    static FftProcessor fft;
    TEST_ASSERT_TRUE_MESSAGE(fft.begin(), "FftProcessor::begin failed");
    TEST_ASSERT_TRUE_MESSAGE(fft.startTask(), "FftProcessor::startTask failed");

    // Switch to USB tap (0 dB meter offset) and let Core 0 task publish its source-switch silence frame first
    fft.setSource(FftSource::Usb);
    delay(40);
    const uint32_t startFrames = fft.frameCount();

    constexpr size_t kBlockFrames = 256u;
    static int32_t blk[kBlockFrames * AUDIO_CHANNELS];
    const double amp = pow(10.0, -6.0 / 20.0) * 2147483000.0;
    const double w4k = 2.0 * M_PI * 4000.0 / static_cast<double>(AUDIO_SAMPLE_RATE);

    uint64_t idx = 0ull;
    // Push 32 blocks (8192 frames @ 96 kHz = 1 full 4096-pt @ 48 kHz contiguous FFT window)
    for (int b = 0; b < 32; ++b) {
        for (size_t i = 0; i < kBlockFrames; ++i) {
            const int32_t v = static_cast<int32_t>(llround(amp * sin(w4k * static_cast<double>(idx++))));
            blk[i * 2u + 0u] = v;
            blk[i * 2u + 1u] = v;
        }
        fft.pushStereoBlock(blk, kBlockFrames);
    }

    const uint32_t t0 = millis();
    while (fft.frameCount() == startFrames && (millis() - t0) < 1000u) {
        delay(5);
    }
    TEST_ASSERT_GREATER_THAN_UINT32(startFrames, fft.frameCount());

    FftSnapshot snap{};
    fft.readSnapshot(snap);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(FftSource::Usb), static_cast<uint8_t>(snap.source));

    // Find peak bin for 4 kHz (expected log bin around 24..25 out of 0..31 for 20 Hz..20 kHz)
    int peakBin = 0;
    int8_t peakDb = -120;
    int8_t maxFarDb = -120;
    for (int i = 0; i < FFT_LOG_BINS; ++i) {
        if (snap.binsDb[i] > peakDb) {
            peakDb  = snap.binsDb[i];
            peakBin = i;
        }
    }
    for (int i = 0; i < FFT_LOG_BINS; ++i) {
        if (abs(i - peakBin) >= 3 && snap.binsDb[i] > maxFarDb) {
            maxFarDb = snap.binsDb[i];
        }
    }

    const uint32_t computeUs = fft.lastComputeUs();
    Serial.printf("[HW-UT] FftProcessor 4 kHz -6 dBFS: peakBin=%d (%d dBFS), farSidelobe=%d dBFS, compute=%lu us\n",
                  peakBin, static_cast<int>(peakDb), static_cast<int>(maxFarDb),
                  static_cast<unsigned long>(computeUs));
    // Bin 24 averages ~38 raw 11.72 Hz bins (~3.7-4.3 kHz), so a single -6 dBFS sine reads ~-21 dBFS
    TEST_ASSERT_TRUE_MESSAGE(peakBin >= 23 && peakBin <= 26, "4 kHz peak fell in unexpected log bin");
    TEST_ASSERT_TRUE_MESSAGE(peakDb >= -24 && peakDb <= -6, "4 kHz peak bin magnitude out of expected range");
    TEST_ASSERT_TRUE_MESSAGE(maxFarDb <= -85, "Kaiser(13.5) far sidelobes should be <= -85 dBFS");
    TEST_ASSERT_LESS_THAN_UINT32(45000u, computeUs);
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(400);
    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Error);

    UNITY_BEGIN();
    RUN_TEST(test_soc_flash_sram_and_psram_integrity);
    RUN_TEST(test_settings_store_clamping_and_nvs_roundtrip);
    RUN_TEST(test_board_hw_safe_boot_gpios_and_amp_fsm);
    RUN_TEST(test_rotary_encoder_pcnt_and_switch);
    RUN_TEST(test_lcd_ili9341_psram_sprite_and_32khz_backlight);
    RUN_TEST(test_ft6336g_touch_controller_i2c_live);
    RUN_TEST(test_codec_i2s0_full_duplex_and_tac5242_clock_lock);
    RUN_TEST(test_bt_i2s1_leader_rx_dma);
    RUN_TEST(test_spdif_rmt_rx_peripheral_lifecycle);
    RUN_TEST(test_fft_processor_4096pt_kaiser_on_device);
    UNITY_END();
}

void loop() {}

#else
// ---------------------------------------------------------------------------
// ESP32-BT Hardware Peripheral Sanity Tests (ESP32-WROOM-32UE-N16)
// ---------------------------------------------------------------------------
#include "pins_bt.h"

namespace {

void test_bt_soc_flash_and_gpios() {
    TEST_ASSERT_EQUAL_UINT32(240u, ESP.getCpuFreqMHz());
    TEST_ASSERT_TRUE(ESP.getFlashChipSize() >= (4u * 1024u * 1024u));
    TEST_ASSERT_TRUE(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) > 100000u);

    pinMode(PIN_BT_LED, OUTPUT);
    digitalWrite(PIN_BT_LED, HIGH);
    delay(10);
    digitalWrite(PIN_BT_LED, LOW);

    pinMode(PIN_BT_I2S_DIN, INPUT_PULLDOWN);
    delay(2);
    TEST_ASSERT_EQUAL(LOW, digitalRead(PIN_BT_I2S_DIN));
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(400);
    UNITY_BEGIN();
    RUN_TEST(test_bt_soc_flash_and_gpios);
    UNITY_END();
}

void loop() {}
#endif
