#pragma once

#include <stdint.h>

// Shared System & Subsystem Constants for Preamp ESP32
// Derived from README.md specifications.

// --- Device Identity ---
constexpr const char* DEFAULT_DEVICE_NAME    = "mason-preamp";

// --- Audio Domain (96 kHz / 32-bit Stereo Synchronous Domain) ---
constexpr uint32_t AUDIO_SAMPLE_RATE         = 96000;
constexpr uint8_t  AUDIO_BITS_PER_SAMPLE     = 32;
constexpr uint8_t  AUDIO_CHANNELS            = 2;

// --- Volume Control ---
constexpr float    VOLUME_MIN_DB             = -80.0f;  // <= -80 dB mutes to 0.0 linear gain
constexpr float    VOLUME_MAX_DB             = 0.0f;

// --- 10-Band Parametric EQ (Cytomic TPT SVF) ---
constexpr uint8_t  EQ_BAND_COUNT             = 10;
constexpr float    EQ_FREQ_MIN_HZ            = 20.0f;
constexpr float    EQ_FREQ_MAX_HZ            = 20000.0f;
constexpr float    EQ_GAIN_MIN_DB            = -18.0f;
constexpr float    EQ_GAIN_MAX_DB            = 18.0f;
constexpr float    EQ_Q_MIN                  = 0.1f;
constexpr float    EQ_Q_MAX                  = 10.0f;

// --- Monitoring: Meters & FFT ---
constexpr uint8_t  METER_CHANNEL_COUNT       = 10;      // 4 stereo inputs + 1 stereo output
constexpr uint32_t METER_PEAK_HOLD_MS        = 1000;
constexpr float    OUTPUT_METER_OFFSET_DB    = 12.0f;   // External +12 dB analog preamp stage after codec DAC
constexpr uint32_t FFT_SAMPLE_RATE           = 48000;   // Decimated 2:1 from 96 kHz mono
constexpr uint16_t FFT_SIZE                  = 4096;
constexpr uint8_t  FFT_LOG_BINS              = 32;
constexpr float    FFT_FLOOR_DB              = -100.0f; // FFT display & snapshot floor (dBFS)
constexpr uint32_t TELEMETRY_INTERVAL_MS     = 66;      // ~15 Hz WebSocket binary telemetry (5-15 Hz spec)

// --- Display (ILI9341V) & Backlight PWM ---
constexpr uint16_t LCD_WIDTH                 = 320;
constexpr uint16_t LCD_HEIGHT                = 240;
constexpr uint8_t  LCD_ROTATION              = 1;       // Landscape 320x240
constexpr uint32_t LCD_BL_PWM_FREQ_HZ        = 32000;   // > 25 kHz (above audible band)
constexpr uint8_t  LCD_BL_PWM_RES_BITS       = 10;
constexpr uint8_t  LCD_BL_DEFAULT_PCT        = 50;
constexpr uint16_t LCD_BL_FADE_MS            = 250;     // Smooth backlight fade on wake/standby
constexpr uint32_t LCD_BL_IDLE_TIMEOUT_MS    = 60000;   // 60 s UI inactivity timeout -> backlight 0%

// --- Capacitive Touch Panel (FT6336G) ---
constexpr uint32_t CTP_I2C_FREQ_HZ           = 400000;  // 400 kHz Fast Mode
constexpr uint8_t  CTP_I2C_ADDR              = 0x38;
constexpr uint16_t CTP_NATIVE_WIDTH          = 240;
constexpr uint16_t CTP_NATIVE_HEIGHT         = 320;
constexpr uint16_t CTP_ORIENTATION_DEG       = 90;      // Matches LCD rotation 1

// --- Rotary Encoder ---
constexpr uint16_t ENCODER_SW_DEBOUNCE_MS    = 10;

// --- Audio Input Detection & Auto-Standby / Wake ---
constexpr uint8_t  AUDIO_INPUT_COUNT               = 4;       // 0=BT, 1=Analog, 2=USB, 3=SPDIF
constexpr uint32_t AUDIO_DETECT_DIGITAL_MIN_ABS    = 1u;      // Digital sources: any non-zero sample
constexpr float    AUDIO_DETECT_ANALOG_THRESHOLD_DB = -80.0f; // Analog ADC threshold (dBFS)
constexpr uint32_t AUDIO_DETECT_HOLD_MS            = 250;     // Per-source debounce hold to bridge brief dips
constexpr uint16_t AMP_ON_DELAY_DEFAULT_MS         = 500;     // 0.5 s default audio-detected -> amp ON delay
constexpr uint16_t AMP_ON_DELAY_MIN_MS             = 0;       // 0.0 s minimum
constexpr uint16_t AMP_ON_DELAY_MAX_MS             = 10000;   // 10.0 s maximum
constexpr uint16_t AMP_OFF_DELAY_DEFAULT_SEC       = 300;     // 5 min default no-audio -> amp OFF standby
constexpr uint16_t AMP_OFF_DELAY_MIN_SEC           = 10;      // 10 s minimum (0 = Never / always on)
constexpr uint16_t AMP_OFF_DELAY_MAX_SEC           = 3600;    // 60 min maximum

// --- Amplifier Sequencing & Fault Auto-Reset Policy ---
constexpr uint32_t AMP_STARTUP_SETTLE_MS     = 75;      // 50-100 ms settling after I2S clocks start
constexpr uint32_t AMP_RESET_PULSE_MS        = 250;     // RESETn LOW pulse width
constexpr uint32_t AMP_RESET_RETRY_PERIOD_MS = 1000;    // 1 retry per second
constexpr uint8_t  AMP_RESET_MAX_RETRIES     = 3;
constexpr uint32_t AMP_FAULT_WINDOW_MS       = 30000;   // 30 s fault recurrence window
constexpr uint32_t AMP_RESET_COOLDOWN_MS     = 60000;   // 60 s lockout after repeated fault

// --- Wi-Fi, Webserver & NVS Persistence ---
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS   = 10000;   // 10 s STA timeout before open AP fallback
constexpr uint16_t HTTP_SERVER_PORT          = 80;
constexpr uint8_t  HTTP_MAX_OPEN_SOCKETS     = 5;       // Conservatively capped (4-6 sockets)
constexpr uint32_t NVS_SAVE_DEBOUNCE_MS      = 1500;    // 1-2 s write debounce
constexpr const char* NVS_NAMESPACE          = "preamp";

// --- ESP32-BT ---
constexpr uint32_t BT_HEARTBEAT_ON_MS        = 80;      // Pulse width for each beat
constexpr uint32_t BT_HEARTBEAT_GAP_MS       = 120;     // Short off-time between double pulses
constexpr uint32_t BT_HEARTBEAT_REST_MS      = 720;     // Off-time before next heartbeat (~1 s cycle)
