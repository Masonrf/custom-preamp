#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "version.h"

// Shared Inter-Chip OTA & Maintenance Protocol (ESP32-Host <-> ESP32-BT)
//
// Physical wiring (reuses the 4 existing BT I2S GPIO-matrix lines with ZERO pin
// direction reversals between I2S audio mode and OTA UART mode):
//   Host GPIO  8 (OUT, PIN_BT_I2S_DOUT) -> BT GPIO 14 (IN,  PIN_BT_I2S_DIN)  : OTA Mode Trigger (LOW=Audio, HIGH=OTA)
//   Host GPIO 16 (OUT, PIN_BT_I2S_BCLK) -> BT GPIO 25 (IN,  PIN_BT_I2S_BCLK) : UART1 TX -> RX
//   Host GPIO 18 (IN,  PIN_BT_I2S_DIN)  <- BT GPIO 27 (OUT, PIN_BT_I2S_DOUT) : UART1 RX <- TX
//   Host GPIO 17 (OUT, PIN_BT_I2S_WCLK) -> BT GPIO 26 (IN,  PIN_BT_I2S_WCLK) : Idle LOW during OTA mode

namespace bt_ota {

constexpr uint32_t kUartBaud               = 921600u;
constexpr uint16_t kFrameMagic             = 0x4F50u;  // 'P','O' little-endian
constexpr size_t   kMaxChunkBytes          = 4096u;    // 1 SPI flash sector per DATA frame
constexpr size_t   kMaxPayloadBytes        = kMaxChunkBytes + 4u;  // offset(4) + data(4096)
constexpr size_t   kMaxBtNameLen           = 32u;
constexpr uint32_t kTriggerDebounceMs      = 80u;      // Sustained HIGH on GPIO 14 to reboot into OTA mode
constexpr uint32_t kBootSampleMs           = 25u;      // Early-boot debounce window on GPIO 14
constexpr uint32_t kOtaModeIdleTimeoutMs   = 60000u;   // Auto-exit OTA mode if Host disappears while idle
constexpr uint32_t kOtaActiveTimeoutMs     = 15000u;   // Faster auto-abort if Host dies mid-transfer
constexpr uint32_t kHelloTimeoutMs         = 4500u;    // Max wait for BT reboot + HELLO reply
constexpr uint32_t kBootProbeTimeoutMs     = 2500u;    // Shorter boot-time BT version/name probe timeout
constexpr uint32_t kPacketTimeoutMs        = 2500u;    // Covers 4 KB flash sector erase + write
constexpr uint32_t kEndTimeoutMs           = 6000u;    // Covers SHA-256 + esp_ota_end validation
constexpr uint8_t  kMaxPacketRetries       = 3u;

// Standard ESP-IDF esp_image_header_t constants (bytes 0..23 of firmware.bin)
constexpr uint8_t  kEspImageMagic          = 0xE9u;
constexpr uint16_t kChipIdEsp32            = 0x0000u;  // ESP32-BT (ESP32-WROOM-32UE-N16)
constexpr uint16_t kChipIdEsp32S3          = 0x0009u;  // ESP32-Host (ESP32-S3-WROOM-1U)
constexpr uint8_t  kFlashSize8MbNibble     = 0x3u;     // hdr[3] >> 4 for 8 MB flash (N8R2)
constexpr uint8_t  kFlashSize16MbNibble    = 0x4u;     // hdr[3] >> 4 for 16 MB flash (N16R8 / BT)

// Embedded firmware target tag for THIS build target only (avoids embedding
// sibling variant tags in .rodata so streaming target verification is exact).
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(ARDUINO_ESP32S3_DEV)
  #if defined(PREAMP_HOST_N8R2)
    constexpr const char* kThisTargetFwTag = "PREAMP_FW_TAG:HOST_N8R2";
    constexpr const char* kHostVariantName = "ESP32-S3 N8R2";
    constexpr uint8_t     kThisFlashNibble = kFlashSize8MbNibble;
  #else
    constexpr const char* kThisTargetFwTag = "PREAMP_FW_TAG:HOST_N16R8";
    constexpr const char* kHostVariantName = "ESP32-S3 N16R8";
    constexpr uint8_t     kThisFlashNibble = kFlashSize16MbNibble;
  #endif
#else
  constexpr const char* kThisTargetFwTag   = "PREAMP_FW_TAG:BT_ESP32";
  constexpr const char* kHostVariantName   = "ESP32-BT";
  constexpr uint8_t     kThisFlashNibble   = kFlashSize16MbNibble;
#endif

constexpr const char* kFwVersionStr        = PREAMP_FW_VERSION_STR;
constexpr const char* kThisFwVerMarker     = "PREAMP_FW_VER:" PREAMP_FW_VERSION_STR;

// Constructs the expected ESP32-BT target tag at runtime so ESP32-Host .rodata
// does not contain the literal "PREAMP_FW_TAG:BT_ESP32" string.
inline void formatBtTargetTag(char out[32]) {
    const char prefix[] = {'P','R','E','A','M','P','_','F','W','_','T','A','G',':','\0'};
    const char suffix[] = {'B','T','_','E','S','P','3','2','\0'};
    snprintf(out, 32u, "%s%s", prefix, suffix);
}

// Constructs the version marker prefix at runtime ("PREAMP_FW_VER:") without duplicating it.
inline void formatFwVerPrefix(char out[20]) {
    const char p1[] = {'P','R','E','A','M','P','_','F','W','_','\0'};
    const char p2[] = {'V','E','R',':','\0'};
    snprintf(out, 20u, "%s%s", p1, p2);
}

enum class Cmd : uint8_t {
    Hello    = 0x01u,
    OtaBegin = 0x02u,
    OtaData  = 0x03u,
    OtaEnd   = 0x04u,
    SetName  = 0x05u,  // Pseudo firmware update: persist Bluetooth A2DP name in BT NVS
    Reboot   = 0x06u,
    Abort    = 0x07u,
};

enum class Status : uint8_t {
    Ok              = 0x00u,
    ErrCrc          = 0x01u,
    ErrBadCmd       = 0x02u,
    ErrBadLen       = 0x03u,
    ErrBadOffset    = 0x04u,
    ErrTooLarge     = 0x05u,
    ErrNotStarted   = 0x06u,
    ErrFlashBegin   = 0x07u,
    ErrFlashWrite   = 0x08u,
    ErrFlashEnd     = 0x09u,
    ErrShaMismatch  = 0x0Au,
    ErrWrongTarget  = 0x0Bu,
    ErrSetBoot      = 0x0Cu,
    ErrNvs          = 0x0Du,
};

struct __attribute__((packed)) FrameHeader {
    uint16_t magic;
    uint8_t  cmd;
    uint8_t  status;  // 0 in requests; Status code in responses
    uint16_t seq;
    uint16_t len;     // Payload byte count following header (before 4-byte CRC32)
};

struct __attribute__((packed)) HelloResp {
    uint16_t chipId;
    uint16_t reserved;
    uint32_t maxOtaSize;
    char     fwVersion[16];
    char     btName[kMaxBtNameLen + 1u];
};

struct __attribute__((packed)) OtaBeginReq {
    uint32_t totalSize;
};

struct __attribute__((packed)) OtaEndReq {
    uint8_t sha256[32];
};

struct __attribute__((packed)) SetNameReq {
    char name[kMaxBtNameLen + 1u];
};

// Standard IEEE 802.3 CRC-32 (bitwise; zero lookup table SRAM overhead).
inline uint32_t crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
    crc = ~crc;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

inline uint32_t crc32Frame(const FrameHeader& hdr, const uint8_t* payload) {
    uint32_t crc = crc32Update(0u, reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr));
    if (payload != nullptr && hdr.len > 0u) {
        crc = crc32Update(crc, payload, hdr.len);
    }
    return crc;
}

// Compact, dependency-free FIPS 180-4 SHA-256 (immune to ESP-IDF / mbedTLS 4.x API churn).
class Sha256 {
public:
    Sha256() { reset(); }

    void reset() {
        h_[0] = 0x6a09e667u; h_[1] = 0xbb67ae85u; h_[2] = 0x3c6ef372u; h_[3] = 0xa54ff53au;
        h_[4] = 0x510e527fu; h_[5] = 0x9b05688cu; h_[6] = 0x1f83d9abu; h_[7] = 0x5be0cd19u;
        totalBits_ = 0u;
        bufLen_    = 0u;
    }

    void update(const uint8_t* data, size_t len) {
        if (data == nullptr || len == 0u) return;
        totalBits_ += static_cast<uint64_t>(len) * 8u;
        size_t pos = 0u;
        if (bufLen_ > 0u) {
            const size_t take = (64u - bufLen_ < len) ? (64u - bufLen_) : len;
            memcpy(buf_ + bufLen_, data, take);
            bufLen_ += take;
            pos     += take;
            if (bufLen_ == 64u) {
                compress(buf_);
                bufLen_ = 0u;
            }
        }
        while (pos + 64u <= len) {
            compress(data + pos);
            pos += 64u;
        }
        if (pos < len) {
            bufLen_ = len - pos;
            memcpy(buf_, data + pos, bufLen_);
        }
    }

    void finish(uint8_t out[32]) {
        buf_[bufLen_++] = 0x80u;
        if (bufLen_ > 56u) {
            memset(buf_ + bufLen_, 0, 64u - bufLen_);
            compress(buf_);
            bufLen_ = 0u;
        }
        memset(buf_ + bufLen_, 0, 56u - bufLen_);
        for (int i = 0; i < 8; ++i) {
            buf_[56 + i] = static_cast<uint8_t>((totalBits_ >> (56 - i * 8)) & 0xFFu);
        }
        compress(buf_);
        for (int i = 0; i < 8; ++i) {
            out[i * 4 + 0] = static_cast<uint8_t>((h_[i] >> 24) & 0xFFu);
            out[i * 4 + 1] = static_cast<uint8_t>((h_[i] >> 16) & 0xFFu);
            out[i * 4 + 2] = static_cast<uint8_t>((h_[i] >> 8) & 0xFFu);
            out[i * 4 + 3] = static_cast<uint8_t>(h_[i] & 0xFFu);
        }
    }

private:
    static inline uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

    void compress(const uint8_t block[64]) {
        static constexpr uint32_t K[64] = {
            0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
            0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
            0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
            0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
            0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
            0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
            0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
            0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
        };
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4 + 0]) << 24) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8)  |
                   static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3];
        uint32_t e = h_[4], f = h_[5], g = h_[6], h = h_[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t S1    = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const uint32_t ch    = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = h + S1 + ch + K[i] + w[i];
            const uint32_t S0    = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const uint32_t maj   = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = S0 + maj;
            h = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        h_[0] += a; h_[1] += b; h_[2] += c; h_[3] += d;
        h_[4] += e; h_[5] += f; h_[6] += g; h_[7] += h;
    }

    uint32_t h_[8]{};
    uint64_t totalBits_ = 0u;
    uint8_t  buf_[64]{};
    size_t   bufLen_    = 0u;
};

// Exact KMP streaming substring matcher (handles arbitrary repeated prefixes and chunk boundaries).
class StreamTagMatcher {
public:
    static constexpr size_t kMaxNeedle = 40u;

    explicit StreamTagMatcher(const char* needle) { setNeedle(needle); }

    void setNeedle(const char* needle) {
        needleLen_ = 0u;
        if (needle != nullptr) {
            const size_t n = strlen(needle);
            needleLen_ = (n < kMaxNeedle) ? n : kMaxNeedle;
            memcpy(needle_, needle, needleLen_);
        }
        // Build KMP prefix table
        lps_[0] = 0u;
        size_t len = 0u;
        for (size_t i = 1u; i < needleLen_; ++i) {
            while (len > 0u && needle_[i] != needle_[len]) {
                len = lps_[len - 1u];
            }
            if (needle_[i] == needle_[len]) {
                ++len;
            }
            lps_[i] = static_cast<uint8_t>(len);
        }
        reset();
    }

    void reset() {
        matched_ = 0u;
        found_   = (needleLen_ == 0u);
    }

    void feed(const uint8_t* data, size_t len) {
        if (found_ || data == nullptr || needleLen_ == 0u) return;
        for (size_t i = 0u; i < len; ++i) {
            const char c = static_cast<char>(data[i]);
            while (matched_ > 0u && c != needle_[matched_]) {
                matched_ = lps_[matched_ - 1u];
            }
            if (c == needle_[matched_]) {
                ++matched_;
                if (matched_ == needleLen_) {
                    found_ = true;
                    return;
                }
            }
        }
    }

    bool found() const { return found_; }

private:
    char    needle_[kMaxNeedle]{};
    uint8_t lps_[kMaxNeedle]{};
    size_t  needleLen_ = 0u;
    size_t  matched_   = 0u;
    bool    found_     = false;
};

// Streaming extractor for "PREAMP_FW_VER:vX.Y.Z\0" embedded in firmware images.
class StreamVersionExtractor {
public:
    StreamVersionExtractor() {
        formatFwVerPrefix(prefix_);
        prefixMatcher_.setNeedle(prefix_);
        reset();
    }

    void reset() {
        prefixMatcher_.reset();
        capturing_ = false;
        done_      = false;
        outLen_    = 0u;
        version_[0] = '\0';
    }

    void feed(const uint8_t* data, size_t len) {
        if (done_ || data == nullptr) return;
        for (size_t i = 0u; i < len; ++i) {
            if (!capturing_) {
                prefixMatcher_.feed(&data[i], 1u);
                if (prefixMatcher_.found()) {
                    capturing_ = true;
                    outLen_    = 0u;
                }
            } else {
                const char c = static_cast<char>(data[i]);
                if (c == '\0' || outLen_ + 1u >= sizeof(version_)) {
                    version_[outLen_] = '\0';
                    done_ = (outLen_ >= 6u && version_[0] == 'v');
                    if (!done_) {
                        capturing_ = false;
                        prefixMatcher_.reset();
                    }
                    if (done_) return;
                } else if ((c >= '0' && c <= '9') || c == '.' || c == 'v') {
                    version_[outLen_++] = c;
                } else {
                    capturing_ = false;
                    prefixMatcher_.reset();
                }
            }
        }
    }

    bool        found() const { return done_; }
    const char* version() const { return version_; }

private:
    char             prefix_[20]{};
    StreamTagMatcher prefixMatcher_{nullptr};
    bool             capturing_ = false;
    bool             done_      = false;
    size_t           outLen_    = 0u;
    char             version_[16]{};
};

// Validates the 24-byte ESP-IDF esp_image_header_t at byte 0 of firmware.bin.
inline bool validateEspImageHeader(const uint8_t* hdr,
                                   size_t len,
                                   uint16_t expectedChipId,
                                   uint8_t expectedFlashSizeNibble,
                                   const char** errOut) {
    if (hdr == nullptr || len < 24u) {
        if (errOut) *errOut = "Image too small (<24 bytes)";
        return false;
    }
    if (hdr[0] != kEspImageMagic) {
        if (errOut) *errOut = "Invalid ESP image magic (not a firmware .bin)";
        return false;
    }
    const uint16_t chipId = static_cast<uint16_t>(hdr[12] | (static_cast<uint16_t>(hdr[13]) << 8));
    if (chipId != expectedChipId) {
        if (errOut) {
            *errOut = (expectedChipId == kChipIdEsp32S3)
                          ? "Wrong chip binary (expected ESP32-S3 Host, got ESP32)"
                          : "Wrong chip binary (expected ESP32-BT, got ESP32-S3)";
        }
        return false;
    }
    const uint8_t flashNibble = static_cast<uint8_t>((hdr[3] >> 4) & 0x0Fu);
    if (expectedFlashSizeNibble != 0u && flashNibble != expectedFlashSizeNibble) {
        if (errOut) {
            *errOut = (expectedFlashSizeNibble == kFlashSize16MbNibble)
                          ? "Flash variant mismatch (expected 16 MB N16R8 image)"
                          : "Flash variant mismatch (expected 8 MB N8R2 image)";
        }
        return false;
    }
    if (hdr[23] != 1u) {
        if (errOut) *errOut = "Image missing appended SHA-256 hash";
        return false;
    }
    return true;
}

inline const char* statusToStr(Status st) {
    switch (st) {
        case Status::Ok:             return "OK";
        case Status::ErrCrc:         return "CRC mismatch";
        case Status::ErrBadCmd:      return "Unknown command";
        case Status::ErrBadLen:      return "Invalid payload length";
        case Status::ErrBadOffset:   return "Offset sequence mismatch";
        case Status::ErrTooLarge:    return "Image exceeds OTA partition";
        case Status::ErrNotStarted:  return "OTA not started";
        case Status::ErrFlashBegin:  return "esp_ota_begin failed";
        case Status::ErrFlashWrite:  return "esp_ota_write failed";
        case Status::ErrFlashEnd:    return "esp_ota_end failed (image hash invalid)";
        case Status::ErrShaMismatch: return "End-to-end SHA-256 mismatch";
        case Status::ErrWrongTarget: return "Wrong firmware target tag";
        case Status::ErrSetBoot:     return "esp_ota_set_boot_partition failed";
        case Status::ErrNvs:         return "NVS write failed";
        default:                     return "Unknown error";
    }
}

}  // namespace bt_ota
