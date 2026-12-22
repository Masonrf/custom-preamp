#include <Arduino.h>
#include <Preferences.h>
#include <driver/uart.h>
#include <esp_bt.h>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#if __has_include("esp32-hal-alloc-bt-classic-mem.h")
// Arduino-ESP32 4.x releases Classic BT controller memory during initArduino()
// unless a Classic BT library opts in via this header before app_main().
#include "esp32-hal-alloc-bt-classic-mem.h"
#endif
#include <atomic>
#include <cstring>

#include "AudioTools.h"
#include "AudioTools/Communication/A2DPStream.h"

#include "bt_ota_protocol.h"
#include "config.h"
#include "pins_bt.h"
#include "stereo_asrc.h"

namespace {

constexpr size_t      kA2dpBufferBytes = 8192;  // ~46 ms at 44.1 kHz / 16-bit stereo
constexpr size_t      kAsrcFrames      = 4096;  // 32 KB ring (~92.9 ms @ 44.1 kHz; +/-46 ms BT burst jitter margin)
constexpr size_t      kFeedChunkBytes  = 512;   // 128 stereo 16-bit frames
constexpr size_t      kOutBlockFrames  = 256;   // 256 stereo 32-bit frames (~2.67 ms at 96 kHz)
constexpr uint32_t    kDefaultBtRateHz = 44100;
constexpr const char* kBtNvsNamespace  = "bt_cfg";
constexpr const char* kBtNvsKeyName    = "bt_name";
constexpr uart_port_t kOtaUartPort     = UART_NUM_1;

// Retain exact target tag and version marker in .rodata so OTA verifies target & version.
__attribute__((used)) const char kEmbeddedFwTag[] = "PREAMP_FW_TAG:BT_ESP32";
__attribute__((used)) const char kEmbeddedFwVer[] = "PREAMP_FW_VER:" PREAMP_FW_VERSION_STR;

using namespace audio_tools;

A2DPStream g_a2dp;
StereoAsrc g_asrc;
I2SStream  g_i2sOut;

char g_btDeviceName[bt_ota::kMaxBtNameLen + 1u] = "mason-preamp";

// Cross-core coordination (Core 0 A2DP/feed <-> Core 1 ASRC/I2S)
std::atomic<uint32_t> g_pendingSampleRate{kDefaultBtRateHz};
std::atomic<bool>     g_reconfigRequested{false};
std::atomic<bool>     g_resetRequested{false};
std::atomic<bool>     g_feedPaused{false};
std::atomic<bool>     g_audioPlaying{false};
std::atomic<uint32_t> g_i2sBlocksSent{0};
std::atomic<uint32_t> g_asrcBytesOut{0};

void sanitizeBtName(const char* raw, char* out, size_t outSize) {
    if (out == nullptr || outSize == 0u) return;
    size_t w = 0u;
    if (raw != nullptr) {
        for (size_t i = 0u; raw[i] != '\0' && w + 1u < outSize; ++i) {
            const unsigned char c = static_cast<unsigned char>(raw[i]);
            if (c >= 0x20u && c <= 0x7Eu) {
                out[w++] = static_cast<char>(c);
            }
        }
    }
    while (w > 0u && out[w - 1u] == ' ') {
        --w;
    }
    out[w] = '\0';
    if (out[0] == '\0') {
        std::strncpy(out, DEFAULT_DEVICE_NAME, outSize - 1u);
        out[outSize - 1u] = '\0';
    }
}

void loadBtNameFromNvs() {
    Preferences prefs;
    char buf[bt_ota::kMaxBtNameLen + 1u]{};
    if (prefs.begin(kBtNvsNamespace, true)) {
        const String s = prefs.getString(kBtNvsKeyName, DEFAULT_DEVICE_NAME);
        prefs.end();
        std::strncpy(buf, s.c_str(), sizeof(buf) - 1u);
    } else {
        std::strncpy(buf, DEFAULT_DEVICE_NAME, sizeof(buf) - 1u);
    }
    sanitizeBtName(buf, g_btDeviceName, sizeof(g_btDeviceName));
}

bool saveBtNameToNvs(const char* rawName, char* savedOut, size_t savedOutSize) {
    char clean[bt_ota::kMaxBtNameLen + 1u]{};
    sanitizeBtName(rawName, clean, sizeof(clean));

    Preferences prefs;
    if (!prefs.begin(kBtNvsNamespace, false)) {
        return false;
    }
    const size_t written = prefs.putString(kBtNvsKeyName, clean);
    const String verify  = prefs.getString(kBtNvsKeyName, "");
    prefs.end();

    if (written == 0u && std::strcmp(verify.c_str(), clean) != 0) {
        return false;
    }
    std::strncpy(g_btDeviceName, clean, sizeof(g_btDeviceName) - 1u);
    g_btDeviceName[sizeof(g_btDeviceName) - 1u] = '\0';
    if (savedOut != nullptr && savedOutSize > 0u) {
        std::strncpy(savedOut, clean, savedOutSize - 1u);
        savedOut[savedOutSize - 1u] = '\0';
    }
    return true;
}

// ---------------------------------------------------------------------------
// Inter-Chip UART1 Firmware Update & Maintenance Service Mode (Early Boot)
//
// Entered immediately in setup() when Host holds GPIO 8 (BT GPIO 14) HIGH,
// BEFORE Bluedroid / A2DP / I2S are initialized. Uses the remaining BT I2S pins:
//   BT GPIO 25 (PIN_BT_I2S_BCLK, IN)  <- Host GPIO 16 (UART1 TX)
//   BT GPIO 27 (PIN_BT_I2S_DOUT, OUT) -> Host GPIO 18 (UART1 RX)
//   BT GPIO 26 (PIN_BT_I2S_WCLK, IN)  <- Host GPIO 17 (idle LOW)
// ---------------------------------------------------------------------------
bool uartReadExact(uint8_t* dst, size_t len, uint32_t timeoutMs) {
    size_t got = 0u;
    const uint32_t startMs = millis();
    while (got < len) {
        const uint32_t elapsed = millis() - startMs;
        if (elapsed >= timeoutMs) {
            return false;
        }
        const uint32_t remMs = timeoutMs - elapsed;
        const int r = uart_read_bytes(
            kOtaUartPort,
            dst + got,
            len - got,
            pdMS_TO_TICKS(remMs > 20u ? 20u : remMs));
        if (r > 0) {
            got += static_cast<size_t>(r);
        }
    }
    return true;
}

void uartSendResponse(bt_ota::Cmd cmd, uint16_t seq, bt_ota::Status status, const void* payload, uint16_t len) {
    bt_ota::FrameHeader hdr{};
    hdr.magic  = bt_ota::kFrameMagic;
    hdr.cmd    = static_cast<uint8_t>(cmd);
    hdr.status = static_cast<uint8_t>(status);
    hdr.seq    = seq;
    hdr.len    = len;
    const uint32_t crc = bt_ota::crc32Frame(hdr, static_cast<const uint8_t*>(payload));
    uart_write_bytes(kOtaUartPort, reinterpret_cast<const char*>(&hdr), sizeof(hdr));
    if (payload != nullptr && len > 0u) {
        uart_write_bytes(kOtaUartPort, static_cast<const char*>(payload), len);
    }
    uart_write_bytes(kOtaUartPort, reinterpret_cast<const char*>(&crc), sizeof(crc));
    uart_wait_tx_done(kOtaUartPort, pdMS_TO_TICKS(100));
}

bool readNextFrame(bt_ota::FrameHeader& hdr, uint8_t* payloadBuf, size_t maxPayload, bool& crcOk) {
    crcOk = false;
    uint8_t b0 = 0u;
    int r = uart_read_bytes(kOtaUartPort, &b0, 1, pdMS_TO_TICKS(25));
    if (r <= 0) {
        return false;
    }
    // Synchronize on 2-byte frame magic 0x50, 0x4F (0x4F50 LE)
    while (true) {
        if (b0 == static_cast<uint8_t>(bt_ota::kFrameMagic & 0xFFu)) {
            uint8_t b1 = 0u;
            if (!uartReadExact(&b1, 1, 50u)) {
                return false;
            }
            if (b1 == static_cast<uint8_t>((bt_ota::kFrameMagic >> 8) & 0xFFu)) {
                break;
            }
            b0 = b1;
            continue;
        }
        r = uart_read_bytes(kOtaUartPort, &b0, 1, pdMS_TO_TICKS(5));
        if (r <= 0) {
            return false;
        }
    }

    uint8_t rest[sizeof(bt_ota::FrameHeader) - 2u];
    if (!uartReadExact(rest, sizeof(rest), 100u)) {
        return false;
    }
    hdr.magic = bt_ota::kFrameMagic;
    std::memcpy(reinterpret_cast<uint8_t*>(&hdr) + 2u, rest, sizeof(rest));

    if (hdr.len > maxPayload) {
        uart_flush_input(kOtaUartPort);
        return false;
    }
    if (hdr.len > 0u && !uartReadExact(payloadBuf, hdr.len, 500u)) {
        return false;
    }
    uint32_t rxCrc = 0u;
    if (!uartReadExact(reinterpret_cast<uint8_t*>(&rxCrc), sizeof(rxCrc), 100u)) {
        return false;
    }
    const uint32_t calcCrc = bt_ota::crc32Frame(hdr, payloadBuf);
    crcOk = (rxCrc == calcCrc);
    return true;
}

[[noreturn]] void runBtOtaServiceMode() {
    loadBtNameFromNvs();

    Serial.printf("[BT-OTA] Entered Firmware Update Mode (GPIO %d HIGH, ver=%s, btName='%s', Free SRAM: %zu B)\n",
                  PIN_BT_I2S_DIN,
                  bt_ota::kFwVersionStr,
                  g_btDeviceName,
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // Keep unused WCLK input quiet; map UART1 onto BT I2S RX/TX pins (zero direction reversals)
    pinMode(PIN_BT_I2S_WCLK, INPUT);

    uart_config_t ucfg{};
    ucfg.baud_rate           = static_cast<int>(bt_ota::kUartBaud);
    ucfg.data_bits           = UART_DATA_8_BITS;
    ucfg.parity              = UART_PARITY_DISABLE;
    ucfg.stop_bits           = UART_STOP_BITS_1;
    ucfg.flow_ctrl           = UART_HW_FLOWCTRL_DISABLE;
    ucfg.rx_flow_ctrl_thresh = 0;
    ucfg.source_clk          = UART_SCLK_DEFAULT;

    uart_driver_install(kOtaUartPort, 10240, 2048, 0, nullptr, 0);
    uart_param_config(kOtaUartPort, &ucfg);
    uart_set_pin(kOtaUartPort, PIN_BT_I2S_DOUT, PIN_BT_I2S_BCLK, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_flush_input(kOtaUartPort);

    static uint8_t payloadBuf[bt_ota::kMaxPayloadBytes];
    const esp_partition_t* updatePart = esp_ota_get_next_update_partition(nullptr);
    esp_ota_handle_t       otaHandle  = 0u;
    bool                   otaActive  = false;
    uint32_t               otaTotal   = 0u;
    uint32_t               otaWritten = 0u;
    uint32_t               lastChunkOff = 0xFFFFFFFFu;
    bt_ota::Sha256         sha256;
    bt_ota::StreamTagMatcher tagMatcher(bt_ota::kThisTargetFwTag);

    uint32_t lastActivityMs = millis();
    uint32_t lowSinceMs     = 0u;
    uint32_t lastBlinkMs    = millis();
    bool     ledOn          = true;
    digitalWrite(PIN_BT_LED, HIGH);

    for (;;) {
        const uint32_t nowMs = millis();
        if (nowMs - lastBlinkMs >= 100u) {
            lastBlinkMs = nowMs;
            ledOn = !ledOn;
            digitalWrite(PIN_BT_LED, ledOn ? HIGH : LOW);
        }

        // Auto-exit OTA mode if Host drops trigger LOW (while idle) or times out
        if (digitalRead(PIN_BT_I2S_DIN) == LOW) {
            if (lowSinceMs == 0u) {
                lowSinceMs = nowMs;
            } else if (!otaActive && (nowMs - lowSinceMs >= 250u)) {
                Serial.println("[BT-OTA] Trigger GPIO 14 released LOW — rebooting to normal A2DP mode");
                break;
            }
        } else {
            lowSinceMs = 0u;
        }

        const uint32_t idleLimitMs = otaActive ? bt_ota::kOtaActiveTimeoutMs : bt_ota::kOtaModeIdleTimeoutMs;
        if (nowMs - lastActivityMs >= idleLimitMs) {
            Serial.printf("[BT-OTA] %s timeout — aborting and rebooting to normal A2DP mode\n",
                          otaActive ? "Active transfer" : "Idle");
            break;
        }

        bt_ota::FrameHeader hdr{};
        bool crcOk = false;
        if (!readNextFrame(hdr, payloadBuf, sizeof(payloadBuf), crcOk)) {
            continue;
        }
        lastActivityMs = millis();

        const auto cmd = static_cast<bt_ota::Cmd>(hdr.cmd);
        if (!crcOk) {
            Serial.printf("[BT-OTA] CRC error on cmd=0x%02X seq=%u len=%u\n", hdr.cmd, hdr.seq, hdr.len);
            uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrCrc, nullptr, 0u);
            continue;
        }

        switch (cmd) {
            case bt_ota::Cmd::Hello: {
                bt_ota::HelloResp resp{};
                resp.chipId     = bt_ota::kChipIdEsp32;
                resp.maxOtaSize = (updatePart != nullptr) ? static_cast<uint32_t>(updatePart->size) : 0u;
                std::strncpy(resp.fwVersion, bt_ota::kFwVersionStr, sizeof(resp.fwVersion) - 1u);
                std::strncpy(resp.btName, g_btDeviceName, sizeof(resp.btName) - 1u);
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, &resp, sizeof(resp));
                Serial.printf("[BT-OTA] HELLO acked (maxOta=%lu B, btName='%s')\n",
                              static_cast<unsigned long>(resp.maxOtaSize),
                              resp.btName);
                break;
            }

            case bt_ota::Cmd::OtaBegin: {
                if (hdr.len != sizeof(bt_ota::OtaBeginReq)) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrBadLen, nullptr, 0u);
                    break;
                }
                if (otaActive) {
                    esp_ota_abort(otaHandle);
                    otaActive = false;
                }
                bt_ota::OtaBeginReq req{};
                std::memcpy(&req, payloadBuf, sizeof(req));
                if (updatePart == nullptr || req.totalSize < 32u || req.totalSize > updatePart->size) {
                    Serial.printf("[BT-OTA] OtaBegin rejected: size=%lu (part=%lu)\n",
                                  static_cast<unsigned long>(req.totalSize),
                                  static_cast<unsigned long>(updatePart ? updatePart->size : 0u));
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrTooLarge, nullptr, 0u);
                    break;
                }
                // Use OTA_WITH_SEQUENTIAL_WRITES so flash sectors erase incrementally per 4 KB chunk
                // instead of blocking for seconds up front (avoids WDT and OtaBegin timeout on large images).
                const esp_err_t rc = esp_ota_begin(updatePart, OTA_WITH_SEQUENTIAL_WRITES, &otaHandle);
                if (rc != ESP_OK) {
                    Serial.printf("[BT-OTA] esp_ota_begin failed: err=%d\n", static_cast<int>(rc));
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrFlashBegin, nullptr, 0u);
                    break;
                }
                otaActive    = true;
                otaTotal     = req.totalSize;
                otaWritten   = 0u;
                lastChunkOff = 0xFFFFFFFFu;
                sha256.reset();
                tagMatcher.reset();
                Serial.printf("[BT-OTA] Begin OTA write to '%s' (%lu bytes)\n",
                              updatePart->label,
                              static_cast<unsigned long>(otaTotal));
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, nullptr, 0u);
                break;
            }

            case bt_ota::Cmd::OtaData: {
                if (!otaActive) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrNotStarted, nullptr, 0u);
                    break;
                }
                if (hdr.len <= 4u) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrBadLen, nullptr, 0u);
                    break;
                }
                uint32_t offset = 0u;
                std::memcpy(&offset, payloadBuf, sizeof(offset));
                const uint8_t* data    = payloadBuf + 4u;
                const size_t   dataLen = hdr.len - 4u;

                // Idempotent retry handling if Host missed our previous ACK
                if (offset == lastChunkOff && offset + dataLen == otaWritten) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, nullptr, 0u);
                    break;
                }
                if (offset != otaWritten || otaWritten + dataLen > otaTotal) {
                    Serial.printf("[BT-OTA] Offset mismatch: got=%lu exp=%lu len=%zu\n",
                                  static_cast<unsigned long>(offset),
                                  static_cast<unsigned long>(otaWritten),
                                  dataLen);
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrBadOffset, nullptr, 0u);
                    break;
                }
                // Pre-erase / first-chunk header sanity guardrail
                if (offset == 0u) {
                    const char* hdrErr = nullptr;
                    if (!bt_ota::validateEspImageHeader(
                            data, dataLen, bt_ota::kChipIdEsp32, bt_ota::kFlashSize16MbNibble, &hdrErr)) {
                        Serial.printf("[BT-OTA] Header rejected: %s\n", hdrErr ? hdrErr : "invalid");
                        esp_ota_abort(otaHandle);
                        otaActive = false;
                        uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrWrongTarget, nullptr, 0u);
                        break;
                    }
                }
                const esp_err_t rc = esp_ota_write(otaHandle, data, dataLen);
                if (rc != ESP_OK) {
                    Serial.printf("[BT-OTA] esp_ota_write failed at %lu: err=%d\n",
                                  static_cast<unsigned long>(offset),
                                  static_cast<int>(rc));
                    esp_ota_abort(otaHandle);
                    otaActive = false;
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrFlashWrite, nullptr, 0u);
                    break;
                }
                sha256.update(data, dataLen);
                tagMatcher.feed(data, dataLen);
                lastChunkOff = offset;
                otaWritten  += static_cast<uint32_t>(dataLen);
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, nullptr, 0u);
                break;
            }

            case bt_ota::Cmd::OtaEnd: {
                if (!otaActive) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrNotStarted, nullptr, 0u);
                    break;
                }
                if (hdr.len != sizeof(bt_ota::OtaEndReq)) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrBadLen, nullptr, 0u);
                    break;
                }
                bt_ota::OtaEndReq req{};
                std::memcpy(&req, payloadBuf, sizeof(req));

                uint8_t calcSha[32];
                sha256.finish(calcSha);
                if (otaWritten != otaTotal || std::memcmp(calcSha, req.sha256, 32u) != 0) {
                    Serial.println("[BT-OTA] SHA-256 verification failed!");
                    esp_ota_abort(otaHandle);
                    otaActive = false;
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrShaMismatch, nullptr, 0u);
                    break;
                }
                if (!tagMatcher.found()) {
                    Serial.println("[BT-OTA] Rejected: firmware missing PREAMP_FW_TAG:BT_ESP32");
                    esp_ota_abort(otaHandle);
                    otaActive = false;
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrWrongTarget, nullptr, 0u);
                    break;
                }
                const esp_err_t endRc = esp_ota_end(otaHandle);
                otaActive = false;
                if (endRc != ESP_OK) {
                    Serial.printf("[BT-OTA] esp_ota_end failed: err=%d\n", static_cast<int>(endRc));
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrFlashEnd, nullptr, 0u);
                    break;
                }
                const esp_err_t bootRc = esp_ota_set_boot_partition(updatePart);
                if (bootRc != ESP_OK) {
                    Serial.printf("[BT-OTA] esp_ota_set_boot_partition failed: err=%d\n", static_cast<int>(bootRc));
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrSetBoot, nullptr, 0u);
                    break;
                }
                Serial.printf("[BT-OTA] OTA verified & committed (%lu bytes -> '%s')\n",
                              static_cast<unsigned long>(otaWritten),
                              updatePart->label);
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, nullptr, 0u);
                break;
            }

            case bt_ota::Cmd::SetName: {
                if (hdr.len != sizeof(bt_ota::SetNameReq)) {
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrBadLen, nullptr, 0u);
                    break;
                }
                bt_ota::SetNameReq req{};
                std::memcpy(&req, payloadBuf, sizeof(req));
                req.name[bt_ota::kMaxBtNameLen] = '\0';
                char saved[bt_ota::kMaxBtNameLen + 1u]{};
                if (!saveBtNameToNvs(req.name, saved, sizeof(saved))) {
                    Serial.println("[BT-OTA] Failed to persist BT name to NVS");
                    uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrNvs, nullptr, 0u);
                    break;
                }
                Serial.printf("[BT-OTA] Pseudo-OTA BT name updated in NVS: '%s'\n", saved);
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, saved, static_cast<uint16_t>(sizeof(saved)));
                break;
            }

            case bt_ota::Cmd::Abort: {
                if (otaActive) {
                    esp_ota_abort(otaHandle);
                    otaActive = false;
                }
                Serial.println("[BT-OTA] OTA aborted by Host");
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, nullptr, 0u);
                break;
            }

            case bt_ota::Cmd::Reboot: {
                if (otaActive) {
                    esp_ota_abort(otaHandle);
                    otaActive = false;
                }
                Serial.println("[BT-OTA] Reboot requested by Host");
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::Ok, nullptr, 0u);
                delay(40);
                // Wait briefly for Host to drop GPIO 14 LOW before restarting into normal mode
                const uint32_t waitStart = millis();
                while (digitalRead(PIN_BT_I2S_DIN) == HIGH && (millis() - waitStart) < 400u) {
                    delay(10);
                }
                uart_driver_delete(kOtaUartPort);
                esp_restart();
            }

            default:
                uartSendResponse(cmd, hdr.seq, bt_ota::Status::ErrBadCmd, nullptr, 0u);
                break;
        }
    }

    if (otaActive) {
        esp_ota_abort(otaHandle);
    }
    uart_driver_delete(kOtaUartPort);
    esp_restart();
}

// ---------------------------------------------------------------------------
// Normal Bluetooth A2DP -> Cubic Hermite ASRC -> I2S Follower Pipeline
// ---------------------------------------------------------------------------
class BtRateObserver : public AudioInfoSupport {
public:
    void setAudioInfo(AudioInfo info) override {
        if (info.sample_rate > 0) {
            g_pendingSampleRate.store(static_cast<uint32_t>(info.sample_rate), std::memory_order_release);
            g_reconfigRequested.store(true, std::memory_order_release);
        }
    }
    AudioInfo audioInfo() override {
        return AudioInfo(g_pendingSampleRate.load(std::memory_order_acquire), 2, 16);
    }
};

BtRateObserver g_rateObserver;

void onA2dpAudioStateChanged(esp_a2d_audio_state_t state, void* /*ctx*/) {
    Serial.printf("[BT] Audio state: %s\n", g_a2dp.sink().to_str(state));
    if (state == ESP_A2D_AUDIO_STATE_STARTED) {
        g_audioPlaying.store(true, std::memory_order_release);
    } else {
        g_audioPlaying.store(false, std::memory_order_release);
        g_resetRequested.store(true, std::memory_order_release);
    }
}

// Checks Host GPIO 8 -> BT GPIO 14 OTA trigger in 20 ms slices while delaying
void delayWithOtaTriggerPoll(uint32_t totalMs, uint32_t& highAccumMs) {
    uint32_t remaining = totalMs;
    while (remaining > 0u) {
        const uint32_t step = (remaining > 20u) ? 20u : remaining;
        vTaskDelay(pdMS_TO_TICKS(step));
        remaining -= step;
        if (digitalRead(PIN_BT_I2S_DIN) == HIGH) {
            highAccumMs += step;
            if (highAccumMs >= bt_ota::kTriggerDebounceMs) {
                Serial.printf("[BT-OTA] Trigger HIGH detected on GPIO %d — rebooting into firmware update mode\n",
                              PIN_BT_I2S_DIN);
                Serial.flush();
                delay(20);
                esp_restart();
            }
        } else {
            highAccumMs = 0u;
        }
    }
}

// Core 0: Double-pulse heartbeat LED (~1 s cycle) + GPIO 14 OTA trigger monitor
void btHeartbeatTask(void* /*param*/) {
    uint32_t highAccumMs = 0u;
    for (;;) {
        digitalWrite(PIN_BT_LED, HIGH);
        delayWithOtaTriggerPoll(BT_HEARTBEAT_ON_MS, highAccumMs);
        digitalWrite(PIN_BT_LED, LOW);
        delayWithOtaTriggerPoll(BT_HEARTBEAT_GAP_MS, highAccumMs);
        digitalWrite(PIN_BT_LED, HIGH);
        delayWithOtaTriggerPoll(BT_HEARTBEAT_ON_MS, highAccumMs);
        digitalWrite(PIN_BT_LED, LOW);
        delayWithOtaTriggerPoll(BT_HEARTBEAT_REST_MS, highAccumMs);
    }
}

// Core 0: Drains A2DPStream (16-bit stereo) into StereoAsrc
void btFeedTask(void* /*param*/) {
    static uint8_t feedBuf[kFeedChunkBytes];
    bool wasConnected = false;

    for (;;) {
        const bool connected = g_a2dp.isConnected();
        if (connected != wasConnected) {
            wasConnected = connected;
            Serial.printf("[BT] Connection state: %s\n", connected ? "CONNECTED" : "DISCONNECTED");
            if (!connected) {
                g_audioPlaying.store(false, std::memory_order_release);
                g_resetRequested.store(true, std::memory_order_release);
            }
        }

        // Quiesce writer while Core 1 resets/reconfigures the ASRC pipeline
        if (g_reconfigRequested.load(std::memory_order_acquire) ||
            g_resetRequested.load(std::memory_order_acquire)) {
            g_feedPaused.store(true, std::memory_order_release);
            // Drain any stale bytes sitting in A2DPStream's internal buffer on reset
            if (!g_audioPlaying.load(std::memory_order_acquire) && g_a2dp.available() > 0) {
                size_t toDrop = static_cast<size_t>(g_a2dp.available());
                if (toDrop > sizeof(feedBuf)) toDrop = sizeof(feedBuf);
                g_a2dp.readBytes(feedBuf, toDrop);
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        g_feedPaused.store(false, std::memory_order_release);

        int avail = g_a2dp.available();
        if (avail <= 0) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        size_t toRead = static_cast<size_t>(avail);
        if (toRead > sizeof(feedBuf)) toRead = sizeof(feedBuf);
        toRead &= ~static_cast<size_t>(3);  // Keep 4-byte stereo int16 frame alignment
        if (toRead == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        size_t got = g_a2dp.readBytes(feedBuf, toRead);
        if (got >= 4u) {
            // Lock-free write into Cubic Hermite StereoAsrc (16->32-bit shift); drops excess if Host I2S is paused
            g_asrc.writeStereo16(reinterpret_cast<const int16_t*>(feedBuf), got / 4u);
        }
    }
}

// Core 1: Real-time Cubic Hermite ASRC (44.1/48 kHz -> 96 kHz / 32-bit) -> I2S follower TX
void btAudioTask(void* /*param*/) {
    static int32_t outBuf[kOutBlockFrames * AUDIO_CHANNELS];
    uint32_t activeRate = kDefaultBtRateHz;

    for (;;) {
        // Handle sample rate changes or playback stop resets once Core 0 writer is quiescent
        if ((g_reconfigRequested.load(std::memory_order_acquire) ||
             g_resetRequested.load(std::memory_order_acquire)) &&
            g_feedPaused.load(std::memory_order_acquire)) {
            const bool isReconfig = g_reconfigRequested.exchange(false, std::memory_order_acq_rel);
            g_resetRequested.store(false, std::memory_order_release);

            const uint32_t newRate = g_pendingSampleRate.load(std::memory_order_acquire);
            if (isReconfig && newRate > 0u && newRate != activeRate) {
                activeRate = newRate;
                Serial.printf("[BT] StereoAsrc reconfigured: %lu Hz/16-bit -> %lu Hz/%u-bit (Cubic Hermite)\n",
                              static_cast<unsigned long>(activeRate),
                              static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                              AUDIO_BITS_PER_SAMPLE);
            }
            g_asrc.reset(activeRate, AUDIO_SAMPLE_RATE);
        }

        const bool active = g_asrc.readStereo(outBuf, kOutBlockFrames);
        const size_t written = g_i2sOut.write(reinterpret_cast<const uint8_t*>(outBuf), sizeof(outBuf));
        if (written > 0u) {
            if (active) {
                g_asrcBytesOut.fetch_add(static_cast<uint32_t>(written), std::memory_order_relaxed);
            }
            g_i2sBlocksSent.fetch_add(1u, std::memory_order_relaxed);
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

}  // namespace

void setup() {
    pinMode(PIN_BT_LED, OUTPUT);
    digitalWrite(PIN_BT_LED, LOW);

    // Host GPIO 8 -> BT GPIO 14: LOW = normal A2DP mode, HIGH = Firmware Update Mode.
    // Internal pull-down guarantees LOW while Host is resetting or powered off.
    pinMode(PIN_BT_I2S_DIN, INPUT_PULLDOWN);

    Serial.begin(115200);
    delay(30);

    // Early-boot OTA trigger check (BEFORE Bluedroid / A2DP / I2S init for maximum RAM & recovery safety)
    bool otaTrigger = true;
    for (int i = 0; i < 5; ++i) {
        if (digitalRead(PIN_BT_I2S_DIN) != HIGH) {
            otaTrigger = false;
            break;
        }
        delay(bt_ota::kBootSampleMs / 5u);
    }
    if (otaTrigger) {
        runBtOtaServiceMode();
    }

    delay(70);
    loadBtNameFromNvs();

    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

    Serial.printf("[BOOT] %s ESP32-BT (%s, %lu MHz, %s, tag=%s, marker=%s)\n",
                  g_btDeviceName,
                  ESP.getChipModel(),
                  static_cast<unsigned long>(ESP.getCpuFreqMHz()),
                  bt_ota::kFwVersionStr,
                  kEmbeddedFwTag,
                  kEmbeddedFwVer);
    Serial.printf("[BOOT] Flash: %lu bytes, Internal SRAM: %zu bytes free\n",
                  static_cast<unsigned long>(ESP.getFlashChipSize()),
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // Start Core 0 heartbeat LED + GPIO 14 OTA trigger monitor immediately
    xTaskCreatePinnedToCore(btHeartbeatTask, "bt_hb", 2560, nullptr, 1, nullptr, 0);

    // 1. Initialize I2S follower TX to ESP32-Host (96 kHz / 32-bit stereo)
    auto i2sCfg = g_i2sOut.defaultConfig(TX_MODE);
    i2sCfg.port_no         = 0;
    i2sCfg.is_master       = false;
    i2sCfg.i2s_format      = I2S_STD_FORMAT;
    i2sCfg.sample_rate     = AUDIO_SAMPLE_RATE;
    i2sCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    i2sCfg.channels        = AUDIO_CHANNELS;
    i2sCfg.pin_bck         = PIN_BT_I2S_BCLK;
    i2sCfg.pin_ws          = PIN_BT_I2S_WCLK;
    i2sCfg.pin_data        = PIN_BT_I2S_DOUT;
    i2sCfg.pin_mck         = -1;
    i2sCfg.buffer_count    = 6;
    i2sCfg.buffer_size     = 256;
    i2sCfg.auto_clear      = true;
    i2sCfg.use_apll        = false;

    const bool i2sOk = g_i2sOut.begin(i2sCfg);
    static_cast<I2SDriverESP32V1*>(g_i2sOut.driver())->setWaitTimeWriteMs(50);
    Serial.printf("[BT] I2S follower TX init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DOUT=%d)\n",
                  i2sOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_BT_I2S_BCLK,
                  PIN_BT_I2S_WCLK,
                  PIN_BT_I2S_DOUT);

    // 2. Initialize lock-free Cubic Hermite StereoAsrc (44.1/48 kHz -> 96 kHz / 32-bit in one pass)
    const bool asrcOk = g_asrc.begin(kAsrcFrames, kDefaultBtRateHz, AUDIO_SAMPLE_RATE, false);
    Serial.printf("[BT] Cubic-Hermite StereoAsrc init: %s (ring=%zu frm / %zu B)\n",
                  asrcOk ? "OK" : "FAILED",
                  kAsrcFrames,
                  kAsrcFrames * sizeof(StereoAsrc::Frame));

    // 3. Initialize Bluetooth Classic A2DP sink (persisted NVS name, default "mason-preamp") on Core 0
    g_a2dp.addNotifyAudioChange(g_rateObserver);
    g_a2dp.setVolume(1.0f);
    g_a2dp.sink().set_task_core(0);
    g_a2dp.sink().set_on_audio_state_changed(onA2dpAudioStateChanged, nullptr);

    auto a2dpCfg = g_a2dp.defaultConfig(RX_MODE);
    a2dpCfg.name                = g_btDeviceName;
    a2dpCfg.auto_reconnect      = false;
    a2dpCfg.wait_for_connection = false;
    a2dpCfg.buffer_size         = static_cast<int>(kA2dpBufferBytes);

    const bool a2dpBeginOk = g_a2dp.begin(a2dpCfg);
    const esp_bt_controller_status_t ctrlStatus = esp_bt_controller_get_status();
    const esp_bluedroid_status_t bdStatus       = esp_bluedroid_get_status();
    const bool a2dpOk = a2dpBeginOk &&
                        (ctrlStatus == ESP_BT_CONTROLLER_STATUS_ENABLED) &&
                        (bdStatus == ESP_BLUEDROID_STATUS_ENABLED);

    const uint8_t* bda = esp_bt_dev_get_address();
    char bdaStr[18] = "00:00:00:00:00:00";
    if (bda != nullptr) {
        snprintf(bdaStr, sizeof(bdaStr), "%02X:%02X:%02X:%02X:%02X:%02X",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    }
    Serial.printf("[BT] A2DP sink '%s' init: %s (ctrl=%d, bluedroid=%d, addr=%s, Free SRAM: %zu bytes)\n",
                  g_btDeviceName,
                  a2dpOk ? "OK" : "FAILED",
                  static_cast<int>(ctrlStatus),
                  static_cast<int>(bdStatus),
                  bdaStr,
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    if (i2sOk && asrcOk && a2dpOk) {
        esp_ota_mark_app_valid_cancel_rollback();
    }

    // 4. Launch Core 0 A2DP feed task and Core 1 real-time ASRC/I2S TX task
    xTaskCreatePinnedToCore(btFeedTask,  "bt_feed",  3584, nullptr, 4, nullptr, 0);
    xTaskCreatePinnedToCore(btAudioTask, "bt_audio", 3584, nullptr, 5, nullptr, 1);

    Serial.println("[BT] Tasks started (Core 0: A2DP+feed+heartbeat/OTA-trig, Core 1: Cubic-Hermite ASRC+I2S TX)");
}

void loop() {
    static bool reportedClockLock = false;
    vTaskDelay(pdMS_TO_TICKS(2000));

    if (!reportedClockLock && g_i2sBlocksSent.load(std::memory_order_relaxed) > 20) {
        reportedClockLock = true;
        Serial.printf("[BT] Host I2S follower clock locked (%lu TX blocks sent, Free SRAM: %zu bytes)\n",
                      static_cast<unsigned long>(g_i2sBlocksSent.load(std::memory_order_relaxed)),
                      heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
}
