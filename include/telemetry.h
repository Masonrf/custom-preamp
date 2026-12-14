#pragma once

#include <stdint.h>

enum class FftSource : uint8_t {
    Bluetooth = 0,
    Analog    = 1,
    Usb       = 2,
    Spdif     = 3,
    Output    = 4,
};

enum class AudioInputSource : uint8_t {
    Bluetooth = 0,
    Analog    = 1,
    Usb       = 2,
    Spdif     = 3,
};

constexpr uint8_t AUDIO_SRC_BT_BIT            = (1u << 0);
constexpr uint8_t AUDIO_SRC_ANALOG_BIT        = (1u << 1);
constexpr uint8_t AUDIO_SRC_USB_BIT           = (1u << 2);
constexpr uint8_t AUDIO_SRC_SPDIF_BIT         = (1u << 3);

// TelemetryPacket::status_flags bit assignments
constexpr uint8_t STATUS_AMP_FAULT          = (1u << 0); // FAULTn asserted (LOW) while amp active
constexpr uint8_t STATUS_AMP_CLIP_OTW       = (1u << 1); // CLIP/OTWn asserted (LOW)
constexpr uint8_t STATUS_ANALOG_JACK        = (1u << 2); // Analog jack inserted (HIGH)
constexpr uint8_t STATUS_CODEC_ERROR        = (1u << 3); // Codec error latch asserted (HIGH)
constexpr uint8_t STATUS_EQ_BYPASS          = (1u << 4); // Global EQ bypass enabled
constexpr uint8_t STATUS_MASTER_MUTE        = (1u << 5); // Master output muted
constexpr uint8_t STATUS_AMP_RESET_COOLDOWN = (1u << 6); // 60 s auto-reset lockout active
constexpr uint8_t STATUS_AMP_IN_RESET       = (1u << 7); // RESETn held LOW (boot, standby OFF, or reset pulse)

// Meter channel order for meter_rms[10] and meter_peak[10]:
// 0: BT L, 1: BT R, 2: Analog L, 3: Analog R, 4: USB L, 5: USB R,
// 6: SPDIF L, 7: SPDIF R, 8: Output L, 9: Output R
//
// Shared binary WebSocket telemetry frame (HTTPD_WS_TYPE_BINARY, little-endian, 64 bytes).
// Keep browser JS DataView offsets strictly in sync with this struct.
struct __attribute__((packed)) TelemetryPacket {
    uint8_t  magic;           // Offset  0: 0x50 ('P')
    uint8_t  version;         // Offset  1: 1
    uint16_t state_rev;       // Offset  2: Increments when any config/EQ/volume changes
    uint8_t  status_flags;    // Offset  4: Bitmask (STATUS_*)
    uint8_t  fft_source;      // Offset  5: FftSource enum value
    uint8_t  cpu_core0_pct;   // Offset  6: Core 0 load (0..100 %)
    uint8_t  cpu_core1_pct;   // Offset  7: Core 1 load (0..100 %)
    uint32_t free_heap_bytes; // Offset  8: Free internal heap in bytes
    int8_t   meter_rms[10];   // Offset 12: Instantaneous level in dBFS (-120..0)
    int8_t   meter_peak[10];  // Offset 22: 1 s peak-hold level in dBFS (-120..0)
    int8_t   fft_bins[32];    // Offset 32: 32 precomputed log-spaced FFT bins in dBFS (-100..0)
};

constexpr uint8_t TELEMETRY_MAGIC   = 0x50; // 'P'
constexpr uint8_t TELEMETRY_VERSION = 1;

static_assert(sizeof(TelemetryPacket) == 64, "TelemetryPacket must be 64 bytes");
