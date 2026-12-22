#include "ota_manager.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_heap_caps.h>
#include <esp_http_server.h>
#include <esp_ota_ops.h>
#include <cstdio>
#include <cstring>

#include "../audio/audio_engine.h"
#include "board_hw.h"
#include "config.h"
#include "pins_host.h"

namespace {

constexpr uart_port_t kBtOtaUartPort = UART_NUM_1;
constexpr size_t      kHttpChunkSize = bt_ota::kMaxChunkBytes;

void copyStr(char* dst, size_t dstSize, const char* src) {
    if (dst == nullptr || dstSize == 0u) return;
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    std::strncpy(dst, src, dstSize - 1u);
    dst[dstSize - 1u] = '\0';
}

bool readHttpExact(httpd_req_t* req, uint8_t* dst, size_t want, size_t& gotOut) {
    gotOut = 0u;
    while (gotOut < want) {
        const int r = httpd_req_recv(
            req,
            reinterpret_cast<char*>(dst + gotOut),
            want - gotOut);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            return false;
        }
        gotOut += static_cast<size_t>(r);
    }
    return true;
}

bool uartReadExactHost(uint8_t* dst, size_t len, uint32_t timeoutMs) {
    size_t got = 0u;
    const uint32_t startMs = millis();
    while (got < len) {
        const uint32_t elapsed = millis() - startMs;
        if (elapsed >= timeoutMs) {
            return false;
        }
        const uint32_t remMs = timeoutMs - elapsed;
        const int r = uart_read_bytes(
            kBtOtaUartPort,
            dst + got,
            len - got,
            pdMS_TO_TICKS(remMs > 20u ? 20u : remMs));
        if (r > 0) {
            got += static_cast<size_t>(r);
        }
    }
    return true;
}

}  // namespace

OtaManager::OtaManager() {
    opMutex_     = xSemaphoreCreateMutexStatic(&opMutexBuf_);
    statusMutex_ = xSemaphoreCreateMutexStatic(&statusMutexBuf_);

    snap_.state         = OtaState::Idle;
    snap_.target        = OtaTarget::None;
    snap_.progressPct   = 0u;
    snap_.bytesDone     = 0u;
    snap_.bytesTotal    = 0u;
    snap_.seq           = 1u;
    snap_.btSynced      = false;
    snap_.rebootPending = false;
    copyStr(snap_.hostVariant, sizeof(snap_.hostVariant), bt_ota::kHostVariantName);
    copyStr(snap_.hostVersion, sizeof(snap_.hostVersion), bt_ota::kFwVersionStr);
    copyStr(snap_.btVersion, sizeof(snap_.btVersion), "--");
    copyStr(snap_.btName, sizeof(snap_.btName), DEFAULT_DEVICE_NAME);
    copyStr(snap_.message, sizeof(snap_.message), "Ready");
}

void OtaManager::begin(BoardHw& hw, AudioEngine& audio) {
    hw_    = &hw;
    audio_ = &audio;
    // Keep GPIO 8 driven LOW (normal BT A2DP mode)
    pinMode(PIN_BT_I2S_DOUT, OUTPUT);
    digitalWrite(PIN_BT_I2S_DOUT, LOW);
}

OtaStatusSnapshot OtaManager::status() const {
    OtaStatusSnapshot out{};
    if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
    out = snap_;
    if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);
    return out;
}

void OtaManager::setStatus(OtaState state,
                           OtaTarget target,
                           uint8_t progressPct,
                           uint32_t bytesDone,
                           uint32_t bytesTotal,
                           const char* msg) {
    if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
    snap_.state         = state;
    snap_.target        = target;
    snap_.progressPct   = progressPct;
    snap_.bytesDone     = bytesDone;
    snap_.bytesTotal    = bytesTotal;
    snap_.rebootPending = rebootPending_.load(std::memory_order_acquire);
    copyStr(snap_.message, sizeof(snap_.message), msg);
    snap_.seq = statusSeq_.fetch_add(1u, std::memory_order_acq_rel) + 1u;
    if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);
}

void OtaManager::pollPendingReboot() {
    if (!rebootPending_.load(std::memory_order_acquire)) {
        return;
    }
    const uint32_t targetMs = rebootAtMs_.load(std::memory_order_acquire);
    if (static_cast<int32_t>(millis() - targetMs) >= 0) {
        Serial.println("[OTA] Rebooting ESP32-Host...");
        Serial.flush();
        delay(50);
        esp_restart();
    }
}

bool OtaManager::uartExchange(bt_ota::Cmd cmd,
                              uint16_t seq,
                              const void* reqPayload,
                              uint16_t reqLen,
                              bt_ota::Status& respStatus,
                              void* respPayload,
                              size_t respMaxLen,
                              uint16_t& respLenOut,
                              uint32_t timeoutMs) {
    respStatus = bt_ota::Status::ErrCrc;
    respLenOut = 0u;

    bt_ota::FrameHeader txHdr{};
    txHdr.magic  = bt_ota::kFrameMagic;
    txHdr.cmd    = static_cast<uint8_t>(cmd);
    txHdr.status = 0u;
    txHdr.seq    = seq;
    txHdr.len    = reqLen;
    const uint32_t txCrc = bt_ota::crc32Frame(txHdr, static_cast<const uint8_t*>(reqPayload));

    uart_flush_input(kBtOtaUartPort);
    uart_write_bytes(kBtOtaUartPort, reinterpret_cast<const char*>(&txHdr), sizeof(txHdr));
    if (reqPayload != nullptr && reqLen > 0u) {
        uart_write_bytes(kBtOtaUartPort, static_cast<const char*>(reqPayload), reqLen);
    }
    uart_write_bytes(kBtOtaUartPort, reinterpret_cast<const char*>(&txCrc), sizeof(txCrc));
    uart_wait_tx_done(kBtOtaUartPort, pdMS_TO_TICKS(200));

    // Synchronize on response frame magic 0x4F50 LE within timeoutMs
    const uint32_t startMs = millis();
    uint8_t b0 = 0u;
    bool foundMagic = false;
    while (!foundMagic) {
        const uint32_t elapsed = millis() - startMs;
        if (elapsed >= timeoutMs) {
            return false;
        }
        const uint32_t rem = timeoutMs - elapsed;
        const int r = uart_read_bytes(kBtOtaUartPort, &b0, 1, pdMS_TO_TICKS(rem > 20u ? 20u : rem));
        if (r <= 0) continue;
        while (b0 == static_cast<uint8_t>(bt_ota::kFrameMagic & 0xFFu)) {
            uint8_t b1 = 0u;
            const uint32_t el2 = millis() - startMs;
            if (el2 >= timeoutMs || !uartReadExactHost(&b1, 1, timeoutMs - el2)) {
                return false;
            }
            if (b1 == static_cast<uint8_t>((bt_ota::kFrameMagic >> 8) & 0xFFu)) {
                foundMagic = true;
                break;
            }
            b0 = b1;
        }
    }

    const uint32_t elapsed1 = millis() - startMs;
    if (elapsed1 >= timeoutMs) return false;

    bt_ota::FrameHeader rxHdr{};
    rxHdr.magic = bt_ota::kFrameMagic;
    if (!uartReadExactHost(reinterpret_cast<uint8_t*>(&rxHdr) + 2u,
                           sizeof(rxHdr) - 2u,
                           timeoutMs - elapsed1)) {
        return false;
    }
    if (rxHdr.len > respMaxLen) {
        uart_flush_input(kBtOtaUartPort);
        return false;
    }

    const uint32_t elapsed2 = millis() - startMs;
    if (rxHdr.len > 0u) {
        if (elapsed2 >= timeoutMs ||
            !uartReadExactHost(static_cast<uint8_t*>(respPayload), rxHdr.len, timeoutMs - elapsed2)) {
            return false;
        }
    }

    const uint32_t elapsed3 = millis() - startMs;
    uint32_t rxCrc = 0u;
    if (elapsed3 >= timeoutMs ||
        !uartReadExactHost(reinterpret_cast<uint8_t*>(&rxCrc), sizeof(rxCrc), timeoutMs - elapsed3)) {
        return false;
    }

    const uint32_t calcCrc = bt_ota::crc32Frame(
        rxHdr,
        (rxHdr.len > 0u) ? static_cast<const uint8_t*>(respPayload) : nullptr);
    if (rxCrc != calcCrc || rxHdr.cmd != static_cast<uint8_t>(cmd) || rxHdr.seq != seq) {
        return false;
    }

    respStatus = static_cast<bt_ota::Status>(rxHdr.status);
    respLenOut = rxHdr.len;
    return true;
}

bool OtaManager::enterBtOtaBus(bt_ota::HelloResp& helloOut,
                               uint32_t helloTimeoutMs,
                               char* errOut,
                               size_t errOutSize) {
    std::memset(&helloOut, 0, sizeof(helloOut));

    // 1. Cleanly pause & release Host BT I2S_NUM_1 so GPIO 16/17/18 are free
    if (!audio_->suspendBtI2s()) {
        copyStr(errOut, errOutSize, "Failed to suspend Host BT I2S1");
        return false;
    }

    // 2. Keep unused WCLK output driven LOW; install UART1 on Host GPIO 16 (TX) & GPIO 18 (RX)
    pinMode(PIN_BT_I2S_WCLK, OUTPUT);
    digitalWrite(PIN_BT_I2S_WCLK, LOW);

    uart_config_t ucfg{};
    ucfg.baud_rate           = static_cast<int>(bt_ota::kUartBaud);
    ucfg.data_bits           = UART_DATA_8_BITS;
    ucfg.parity              = UART_PARITY_DISABLE;
    ucfg.stop_bits           = UART_STOP_BITS_1;
    ucfg.flow_ctrl           = UART_HW_FLOWCTRL_DISABLE;
    ucfg.rx_flow_ctrl_thresh = 0;
    ucfg.source_clk          = UART_SCLK_DEFAULT;

    const esp_err_t drvRc = uart_driver_install(kBtOtaUartPort, 2048, 8192, 0, nullptr, 0);
    if (drvRc != ESP_OK) {
        audio_->resumeBtI2s();
        copyStr(errOut, errOutSize, "Failed to install Host UART1 for BT OTA");
        return false;
    }
    uart_param_config(kBtOtaUartPort, &ucfg);
    uart_set_pin(kBtOtaUartPort, PIN_BT_I2S_BCLK, PIN_BT_I2S_DIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_flush_input(kBtOtaUartPort);

    // 3. Assert Host GPIO 8 HIGH -> triggers ESP32-BT (GPIO 14) to reboot into Firmware Update Mode
    pinMode(PIN_BT_I2S_DOUT, OUTPUT);
    digitalWrite(PIN_BT_I2S_DOUT, HIGH);
    Serial.printf("[OTA] Asserted GPIO %d HIGH — waiting for ESP32-BT firmware update mode...\n",
                  PIN_BT_I2S_DOUT);

    // 4. Poll CMD_HELLO until ESP32-BT finishes rebooting into early-boot OTA mode
    const uint32_t startMs = millis();
    bool connected = false;
    while ((millis() - startMs) < helloTimeoutMs) {
        bt_ota::Status st = bt_ota::Status::ErrCrc;
        uint16_t respLen  = 0u;
        const uint16_t seq = nextSeq_++;
        if (uartExchange(bt_ota::Cmd::Hello,
                         seq,
                         nullptr,
                         0u,
                         st,
                         &helloOut,
                         sizeof(helloOut),
                         respLen,
                         200u) &&
            st == bt_ota::Status::Ok &&
            respLen == sizeof(helloOut) &&
            helloOut.chipId == bt_ota::kChipIdEsp32) {
            connected = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    if (!connected) {
        Serial.println("[OTA] Timed out waiting for ESP32-BT OTA handshake");
        exitBtOtaBus(false);
        copyStr(errOut, errOutSize, "ESP32-BT did not enter firmware update mode (timeout)");
        return false;
    }

    helloOut.fwVersion[sizeof(helloOut.fwVersion) - 1u] = '\0';
    helloOut.btName[sizeof(helloOut.btName) - 1u]       = '\0';
    if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
    copyStr(snap_.btVersion, sizeof(snap_.btVersion), helloOut.fwVersion);
    copyStr(snap_.btName, sizeof(snap_.btName), helloOut.btName);
    snap_.seq = statusSeq_.fetch_add(1u, std::memory_order_acq_rel) + 1u;
    if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);

    Serial.printf("[OTA] ESP32-BT handshake OK (%s, maxOta=%lu B, btName='%s')\n",
                  helloOut.fwVersion,
                  static_cast<unsigned long>(helloOut.maxOtaSize),
                  helloOut.btName);
    return true;
}

void OtaManager::exitBtOtaBus(bool requestReboot) {
    // Release trigger GPIO 8 LOW first so BT boots into normal A2DP mode upon restart
    digitalWrite(PIN_BT_I2S_DOUT, LOW);

    if (requestReboot) {
        bt_ota::Status st = bt_ota::Status::ErrCrc;
        uint16_t respLen  = 0u;
        uartExchange(bt_ota::Cmd::Reboot, nextSeq_++, nullptr, 0u, st, nullptr, 0u, respLen, 400u);
    }

    uart_driver_delete(kBtOtaUartPort);
    // Detach residual UART1/GPIO mux routes cleanly before I2S1 reclaims GPIO 16/17/18.
    // Wait ~450 ms when BT is rebooting so ESP32-BT exits ROM boot and drives GPIO 27 cleanly
    // before Host I2S1 resumes (prevents floating-line samples from falsely waking the amp).
    gpio_reset_pin(static_cast<gpio_num_t>(PIN_BT_I2S_BCLK));
    gpio_reset_pin(static_cast<gpio_num_t>(PIN_BT_I2S_WCLK));
    gpio_reset_pin(static_cast<gpio_num_t>(PIN_BT_I2S_DIN));
    vTaskDelay(pdMS_TO_TICKS(requestReboot ? 450u : 80u));
    audio_->resumeBtI2s();
}

bool OtaManager::probeAndSyncBtOnBoot(const char* desiredName) {
    if (hw_ == nullptr || audio_ == nullptr || rebootPending_.load(std::memory_order_acquire)) {
        return false;
    }
    if (opMutex_ == nullptr || xSemaphoreTake(opMutex_, 0) != pdTRUE) {
        return false;
    }

    busy_.store(true, std::memory_order_release);
    bt_ota::HelloResp hello{};
    char errBuf[96]{};
    const bool ok = enterBtOtaBus(hello, bt_ota::kBootProbeTimeoutMs, errBuf, sizeof(errBuf));
    if (ok) {
        bool nameMatches = true;
        if (desiredName != nullptr && desiredName[0] != '\0' &&
            std::strcmp(hello.btName, desiredName) != 0) {
            nameMatches = false;
            bt_ota::SetNameReq req{};
            copyStr(req.name, sizeof(req.name), desiredName);
            char confirmed[bt_ota::kMaxBtNameLen + 1u]{};
            bt_ota::Status st = bt_ota::Status::ErrCrc;
            uint16_t respLen  = 0u;
            if (uartExchange(bt_ota::Cmd::SetName, nextSeq_++,
                             &req, sizeof(req), st,
                             confirmed, sizeof(confirmed), respLen, 1500u) &&
                st == bt_ota::Status::Ok) {
                confirmed[bt_ota::kMaxBtNameLen] = '\0';
                nameMatches = true;
                if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
                copyStr(snap_.btName, sizeof(snap_.btName), confirmed[0] != '\0' ? confirmed : req.name);
                if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);
                Serial.printf("[OTA] Boot sync updated ESP32-BT name to '%s'\n", req.name);
            }
        }
        if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
        snap_.btSynced = nameMatches;
        snap_.seq = statusSeq_.fetch_add(1u, std::memory_order_acq_rel) + 1u;
        if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);
        exitBtOtaBus(true);
    }

    busy_.store(false, std::memory_order_release);
    xSemaphoreGive(opMutex_);
    return ok;
}

bool OtaManager::flashHostFromHttp(httpd_req_t* req, char* errOut, size_t errOutSize) {
    if (req == nullptr || hw_ == nullptr || audio_ == nullptr) {
        copyStr(errOut, errOutSize, "OTA manager not initialized");
        return false;
    }
    if (rebootPending_.load(std::memory_order_acquire)) {
        copyStr(errOut, errOutSize, "ESP32-Host is already rebooting");
        return false;
    }
    if (opMutex_ == nullptr || xSemaphoreTake(opMutex_, 0) != pdTRUE) {
        copyStr(errOut, errOutSize, "Another firmware update is already in progress");
        return false;
    }

    const size_t totalLen = req->content_len;
    const esp_partition_t* updatePart = esp_ota_get_next_update_partition(nullptr);
    if (updatePart == nullptr) {
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, "No inactive Host OTA partition available");
        setStatus(OtaState::Error, OtaTarget::Host, 0u, 0u, 0u, errOut);
        return false;
    }
    if (totalLen < 32u || totalLen > updatePart->size) {
        char msg[96];
        snprintf(msg, sizeof(msg), "Invalid Host image size (%zu B; max %lu B)",
                 totalLen, static_cast<unsigned long>(updatePart->size));
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, msg);
        setStatus(OtaState::Error, OtaTarget::Host, 0u, 0u, static_cast<uint32_t>(totalLen), msg);
        return false;
    }

    // Allocate 4 KB streaming buffer in internal SRAM (never PSRAM during flash writes)
    uint8_t* chunkBuf = static_cast<uint8_t*>(
        heap_caps_malloc(kHttpChunkSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (chunkBuf == nullptr) {
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, "Out of internal SRAM for OTA buffer");
        setStatus(OtaState::Error, OtaTarget::Host, 0u, 0u, static_cast<uint32_t>(totalLen), errOut);
        return false;
    }

    busy_.store(true, std::memory_order_release);
    setStatus(OtaState::Busy, OtaTarget::Host, 0u, 0u, static_cast<uint32_t>(totalLen),
              "Validating Host firmware header...");

    // Read first chunk and verify ESP32-S3 + flash variant header BEFORE touching amp/flash
    const size_t firstWant = (totalLen < kHttpChunkSize) ? totalLen : kHttpChunkSize;
    size_t firstGot = 0u;
    if (!readHttpExact(req, chunkBuf, firstWant, firstGot)) {
        heap_caps_free(chunkBuf);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, "HTTP stream aborted while reading header");
        setStatus(OtaState::Error, OtaTarget::Host, 0u, 0u, static_cast<uint32_t>(totalLen), errOut);
        return false;
    }

    const char* hdrErr = nullptr;
    if (!bt_ota::validateEspImageHeader(
            chunkBuf, firstGot, bt_ota::kChipIdEsp32S3, bt_ota::kThisFlashNibble, &hdrErr)) {
        heap_caps_free(chunkBuf);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, hdrErr ? hdrErr : "Invalid Host firmware header");
        setStatus(OtaState::Error, OtaTarget::Host, 0u, 0u, static_cast<uint32_t>(totalLen), errOut);
        return false;
    }

    // Safety guardrails: hold amplifier in RESETn standby and pause Core 1 audio before SPI flash writes
    hw_->setOtaAmpHold(true);
    audio_->suspendAudioForHostOta(true);

    // Use OTA_WITH_SEQUENTIAL_WRITES so flash sectors erase incrementally per 4 KB chunk
    // instead of blocking for seconds up front (smooth browser progress & zero WDT risk).
    esp_ota_handle_t otaHandle = 0u;
    const esp_err_t beginRc = esp_ota_begin(updatePart, OTA_WITH_SEQUENTIAL_WRITES, &otaHandle);
    if (beginRc != ESP_OK) {
        audio_->suspendAudioForHostOta(false);
        hw_->setOtaAmpHold(false);
        heap_caps_free(chunkBuf);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        char msg[80];
        snprintf(msg, sizeof(msg), "Host esp_ota_begin failed (err=%d)", static_cast<int>(beginRc));
        copyStr(errOut, errOutSize, msg);
        setStatus(OtaState::Error, OtaTarget::Host, 0u, 0u, static_cast<uint32_t>(totalLen), msg);
        return false;
    }

    Serial.printf("[OTA] Flashing ESP32-Host (%s, %zu B -> '%s', amp held in standby)\n",
                  bt_ota::kHostVariantName,
                  totalLen,
                  updatePart->label);

    bt_ota::StreamTagMatcher tagMatcher(bt_ota::kThisTargetFwTag);
    size_t written   = 0u;
    uint32_t chunks  = 0u;
    uint8_t lastPct  = 255u;
    bool writeOk     = true;
    char failMsg[96] = {};

    // Write already-read first chunk
    if (esp_ota_write(otaHandle, chunkBuf, firstGot) != ESP_OK) {
        writeOk = false;
        copyStr(failMsg, sizeof(failMsg), "Host flash write failed on chunk 0");
    } else {
        tagMatcher.feed(chunkBuf, firstGot);
        written = firstGot;
    }

    while (writeOk && written < totalLen) {
        const size_t rem  = totalLen - written;
        const size_t want = (rem < kHttpChunkSize) ? rem : kHttpChunkSize;
        size_t got = 0u;
        if (!readHttpExact(req, chunkBuf, want, got)) {
            writeOk = false;
            copyStr(failMsg, sizeof(failMsg), "Connection interrupted during Host upload");
            break;
        }
        const esp_err_t wRc = esp_ota_write(otaHandle, chunkBuf, got);
        if (wRc != ESP_OK) {
            writeOk = false;
            snprintf(failMsg, sizeof(failMsg), "Host flash write failed at %zu B (err=%d)",
                     written, static_cast<int>(wRc));
            break;
        }
        tagMatcher.feed(chunkBuf, got);
        written += got;
        // Yield 1 tick periodically so IDLE0 always feeds Core 0's Task WDT during sustained SPI-flash streaming
        if ((++chunks & 3u) == 0u) {
            vTaskDelay(1);
        }

        const uint8_t pct = static_cast<uint8_t>((static_cast<uint64_t>(written) * 100u) / totalLen);
        if (pct != lastPct && (pct == 100u || pct >= lastPct + 2u || lastPct == 255u)) {
            lastPct = pct;
            char msg[80];
            snprintf(msg, sizeof(msg), "Flashing ESP32-Host: %u%% (%zu / %zu KB)",
                     static_cast<unsigned>(pct), written / 1024u, totalLen / 1024u);
            setStatus(OtaState::Busy, OtaTarget::Host, pct,
                      static_cast<uint32_t>(written), static_cast<uint32_t>(totalLen), msg);
        }
    }

    heap_caps_free(chunkBuf);

    if (writeOk && !tagMatcher.found()) {
        writeOk = false;
        snprintf(failMsg, sizeof(failMsg), "Rejected: binary missing %s tag", bt_ota::kThisTargetFwTag);
    }

    if (writeOk) {
        setStatus(OtaState::Busy, OtaTarget::Host, 100u,
                  static_cast<uint32_t>(written), static_cast<uint32_t>(totalLen),
                  "Verifying Host image hash...");
        const esp_err_t endRc = esp_ota_end(otaHandle);
        if (endRc != ESP_OK) {
            writeOk = false;
            snprintf(failMsg, sizeof(failMsg), "Host image verification failed (err=%d)", static_cast<int>(endRc));
        } else {
            const esp_err_t bootRc = esp_ota_set_boot_partition(updatePart);
            if (bootRc != ESP_OK) {
                writeOk = false;
                snprintf(failMsg, sizeof(failMsg), "Failed to set Host boot partition (err=%d)", static_cast<int>(bootRc));
            }
        }
    } else {
        esp_ota_abort(otaHandle);
    }

    if (!writeOk) {
        Serial.printf("[OTA] Host OTA failed: %s\n", failMsg);
        audio_->suspendAudioForHostOta(false);
        hw_->setOtaAmpHold(false);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, failMsg);
        setStatus(OtaState::Error, OtaTarget::Host, 0u,
                  static_cast<uint32_t>(written), static_cast<uint32_t>(totalLen), failMsg);
        return false;
    }

    Serial.printf("[OTA] Host OTA succeeded (%zu bytes -> '%s'); scheduling reboot\n",
                  written, updatePart->label);
    rebootAtMs_.store(millis() + 900u, std::memory_order_release);
    rebootPending_.store(true, std::memory_order_release);
    // Clear busy_ so WebManager can broadcast the final Success state to all WS clients
    // during the 900 ms grace window while rebootPending_ prevents any new OTA from starting.
    busy_.store(false, std::memory_order_release);
    setStatus(OtaState::Success, OtaTarget::Host, 100u,
              static_cast<uint32_t>(written), static_cast<uint32_t>(totalLen),
              "Host firmware updated! Rebooting ESP32-Host...");
    xSemaphoreGive(opMutex_);
    return true;
}

bool OtaManager::flashBtFromHttp(httpd_req_t* req, char* errOut, size_t errOutSize) {
    if (req == nullptr || hw_ == nullptr || audio_ == nullptr) {
        copyStr(errOut, errOutSize, "OTA manager not initialized");
        return false;
    }
    if (rebootPending_.load(std::memory_order_acquire)) {
        copyStr(errOut, errOutSize, "ESP32-Host is already rebooting");
        return false;
    }
    if (opMutex_ == nullptr || xSemaphoreTake(opMutex_, 0) != pdTRUE) {
        copyStr(errOut, errOutSize, "Another firmware update is already in progress");
        return false;
    }

    const size_t totalLen = req->content_len;
    constexpr size_t kMaxBtPartitionSize = 6400u * 1024u;
    if (totalLen < 32u || totalLen > kMaxBtPartitionSize) {
        char msg[96];
        snprintf(msg, sizeof(msg), "Invalid BT image size (%zu B; max %zu KB)",
                 totalLen, kMaxBtPartitionSize / 1024u);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, msg);
        setStatus(OtaState::Error, OtaTarget::Bt, 0u, 0u, static_cast<uint32_t>(totalLen), msg);
        return false;
    }

    // Allocate packet buffer (4-byte offset + 4096-byte chunk) in internal SRAM
    uint8_t* pktBuf = static_cast<uint8_t*>(
        heap_caps_malloc(bt_ota::kMaxPayloadBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (pktBuf == nullptr) {
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, "Out of internal SRAM for BT OTA buffer");
        setStatus(OtaState::Error, OtaTarget::Bt, 0u, 0u, static_cast<uint32_t>(totalLen), errOut);
        return false;
    }

    busy_.store(true, std::memory_order_release);
    setStatus(OtaState::Busy, OtaTarget::Bt, 0u, 0u, static_cast<uint32_t>(totalLen),
              "Validating ESP32-BT firmware header...");

    // Read first chunk & validate ESP32-BT image header BEFORE rebooting ESP32-BT
    uint8_t* dataPtr = pktBuf + 4u;
    const size_t firstWant = (totalLen < kHttpChunkSize) ? totalLen : kHttpChunkSize;
    size_t firstGot = 0u;
    if (!readHttpExact(req, dataPtr, firstWant, firstGot)) {
        heap_caps_free(pktBuf);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, "HTTP stream aborted while reading BT header");
        setStatus(OtaState::Error, OtaTarget::Bt, 0u, 0u, static_cast<uint32_t>(totalLen), errOut);
        return false;
    }

    const char* hdrErr = nullptr;
    if (!bt_ota::validateEspImageHeader(
            dataPtr, firstGot, bt_ota::kChipIdEsp32, bt_ota::kFlashSize16MbNibble, &hdrErr)) {
        heap_caps_free(pktBuf);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, hdrErr ? hdrErr : "Invalid BT firmware header");
        setStatus(OtaState::Error, OtaTarget::Bt, 0u, 0u, static_cast<uint32_t>(totalLen), errOut);
        return false;
    }

    setStatus(OtaState::Busy, OtaTarget::Bt, 1u, 0u, static_cast<uint32_t>(totalLen),
              "Rebooting ESP32-BT into firmware update mode...");

    bt_ota::HelloResp hello{};
    char failMsg[96] = {};
    if (!enterBtOtaBus(hello, bt_ota::kHelloTimeoutMs, failMsg, sizeof(failMsg))) {
        heap_caps_free(pktBuf);
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, failMsg);
        setStatus(OtaState::Error, OtaTarget::Bt, 0u, 0u, static_cast<uint32_t>(totalLen), failMsg);
        return false;
    }

    bool ok = true;
    if (hello.maxOtaSize > 0u && totalLen > hello.maxOtaSize) {
        snprintf(failMsg, sizeof(failMsg), "BT image (%zu B) exceeds BT OTA slot (%lu B)",
                 totalLen, static_cast<unsigned long>(hello.maxOtaSize));
        ok = false;
    }

    // 1. Send CMD_OTA_BEGIN
    if (ok) {
        bt_ota::OtaBeginReq beginReq{};
        beginReq.totalSize = static_cast<uint32_t>(totalLen);
        bt_ota::Status st  = bt_ota::Status::ErrCrc;
        uint16_t respLen   = 0u;
        bool acked = false;
        for (uint8_t tries = 0u; tries < bt_ota::kMaxPacketRetries && !acked; ++tries) {
            acked = uartExchange(bt_ota::Cmd::OtaBegin, nextSeq_++,
                                 &beginReq, sizeof(beginReq), st, nullptr, 0u, respLen,
                                 bt_ota::kEndTimeoutMs);
        }
        if (!acked || st != bt_ota::Status::Ok) {
            snprintf(failMsg, sizeof(failMsg), "BT OTA begin failed: %s",
                     acked ? bt_ota::statusToStr(st) : "UART timeout");
            ok = false;
        }
    }

    // 2. Stream 4 KB chunks over UART1 with CRC32 + retry + SHA-256 + BT target tag + version extraction
    char expectedBtTag[32]{};
    bt_ota::formatBtTargetTag(expectedBtTag);
    bt_ota::Sha256 sha256;
    bt_ota::StreamTagMatcher tagMatcher(expectedBtTag);
    bt_ota::StreamVersionExtractor verExtractor;
    size_t sent      = 0u;
    uint32_t chunks  = 0u;
    uint8_t lastPct  = 255u;

    auto sendChunk = [&](uint32_t offset, size_t chunkLen) -> bool {
        std::memcpy(pktBuf, &offset, sizeof(offset));
        bt_ota::Status st = bt_ota::Status::ErrCrc;
        uint16_t respLen  = 0u;
        for (uint8_t tries = 0u; tries < bt_ota::kMaxPacketRetries; ++tries) {
            const bool rxOk = uartExchange(bt_ota::Cmd::OtaData,
                                           nextSeq_++,
                                           pktBuf,
                                           static_cast<uint16_t>(4u + chunkLen),
                                           st,
                                           nullptr,
                                           0u,
                                           respLen,
                                           bt_ota::kPacketTimeoutMs);
            if (rxOk && st == bt_ota::Status::Ok) {
                return true;
            }
            if (rxOk && st != bt_ota::Status::ErrCrc) {
                snprintf(failMsg, sizeof(failMsg), "BT rejected data @%lu: %s",
                         static_cast<unsigned long>(offset), bt_ota::statusToStr(st));
                return false;
            }
        }
        snprintf(failMsg, sizeof(failMsg), "BT UART timeout/CRC error @%lu", static_cast<unsigned long>(offset));
        return false;
    };

    if (ok) {
        if (!sendChunk(0u, firstGot)) {
            ok = false;
        } else {
            sha256.update(dataPtr, firstGot);
            tagMatcher.feed(dataPtr, firstGot);
            verExtractor.feed(dataPtr, firstGot);
            sent = firstGot;
        }
    }

    while (ok && sent < totalLen) {
        const size_t rem  = totalLen - sent;
        const size_t want = (rem < kHttpChunkSize) ? rem : kHttpChunkSize;
        size_t got = 0u;
        if (!readHttpExact(req, dataPtr, want, got)) {
            copyStr(failMsg, sizeof(failMsg), "HTTP upload interrupted during BT transfer");
            ok = false;
            break;
        }
        if (!sendChunk(static_cast<uint32_t>(sent), got)) {
            ok = false;
            break;
        }
        sha256.update(dataPtr, got);
        tagMatcher.feed(dataPtr, got);
        verExtractor.feed(dataPtr, got);
        sent += got;
        if ((++chunks & 3u) == 0u) {
            vTaskDelay(1);
        }

        const uint8_t pct = static_cast<uint8_t>((static_cast<uint64_t>(sent) * 100u) / totalLen);
        if (pct != lastPct && (pct == 100u || pct >= lastPct + 2u || lastPct == 255u)) {
            lastPct = pct;
            char msg[80];
            snprintf(msg, sizeof(msg), "Flashing ESP32-BT: %u%% (%zu / %zu KB)",
                     static_cast<unsigned>(pct), sent / 1024u, totalLen / 1024u);
            setStatus(OtaState::Busy, OtaTarget::Bt, pct,
                      static_cast<uint32_t>(sent), static_cast<uint32_t>(totalLen), msg);
        }
    }

    if (ok && !tagMatcher.found()) {
        snprintf(failMsg, sizeof(failMsg), "Rejected: binary missing %s tag", expectedBtTag);
        ok = false;
    }

    // 3. Finalize & commit SHA-256 on ESP32-BT
    if (ok) {
        setStatus(OtaState::Busy, OtaTarget::Bt, 100u,
                  static_cast<uint32_t>(sent), static_cast<uint32_t>(totalLen),
                  "Verifying ESP32-BT SHA-256 & committing...");
        bt_ota::OtaEndReq endReq{};
        sha256.finish(endReq.sha256);
        bt_ota::Status st = bt_ota::Status::ErrCrc;
        uint16_t respLen  = 0u;
        const bool rxOk = uartExchange(bt_ota::Cmd::OtaEnd, nextSeq_++,
                                       &endReq, sizeof(endReq), st, nullptr, 0u, respLen,
                                       bt_ota::kEndTimeoutMs);
        if (!rxOk || st != bt_ota::Status::Ok) {
            snprintf(failMsg, sizeof(failMsg), "BT OTA finalize failed: %s",
                     rxOk ? bt_ota::statusToStr(st) : "UART timeout");
            ok = false;
        }
    } else {
        bt_ota::Status st = bt_ota::Status::ErrCrc;
        uint16_t respLen  = 0u;
        uartExchange(bt_ota::Cmd::Abort, nextSeq_++, nullptr, 0u, st, nullptr, 0u, respLen, 400u);
    }

    // 4. Release GPIO 8 LOW, reboot ESP32-BT into new firmware (or back to normal mode), and resume I2S1
    exitBtOtaBus(true);
    heap_caps_free(pktBuf);
    busy_.store(false, std::memory_order_release);
    xSemaphoreGive(opMutex_);

    if (!ok) {
        Serial.printf("[OTA] BT OTA failed: %s\n", failMsg);
        copyStr(errOut, errOutSize, failMsg);
        setStatus(OtaState::Error, OtaTarget::Bt, 0u,
                  static_cast<uint32_t>(sent), static_cast<uint32_t>(totalLen), failMsg);
        return false;
    }

    if (verExtractor.found()) {
        if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
        copyStr(snap_.btVersion, sizeof(snap_.btVersion), verExtractor.version());
        if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);
    }

    Serial.printf("[OTA] ESP32-BT OTA succeeded (%zu bytes, %s); BT rebooted into new firmware\n",
                  sent, verExtractor.found() ? verExtractor.version() : "unknown ver");
    setStatus(OtaState::Success, OtaTarget::Bt, 100u,
              static_cast<uint32_t>(sent), static_cast<uint32_t>(totalLen),
              "ESP32-BT firmware updated & rebooted!");
    return true;
}

bool OtaManager::applyDeviceName(const char* name,
                                 bool scheduleHostReboot,
                                 char* errOut,
                                 size_t errOutSize) {
    if (hw_ == nullptr || audio_ == nullptr || name == nullptr || name[0] == '\0') {
        copyStr(errOut, errOutSize, "Invalid device name");
        return false;
    }
    if (rebootPending_.load(std::memory_order_acquire)) {
        copyStr(errOut, errOutSize, "ESP32-Host is already rebooting");
        return false;
    }
    if (opMutex_ == nullptr || xSemaphoreTake(opMutex_, pdMS_TO_TICKS(500)) != pdTRUE) {
        copyStr(errOut, errOutSize, "Firmware update in progress");
        return false;
    }

    busy_.store(true, std::memory_order_release);
    char startMsg[96];
    snprintf(startMsg, sizeof(startMsg), "Updating device name to '%s'...", name);
    setStatus(OtaState::Busy, OtaTarget::DeviceName, 20u, 0u, 0u, startMsg);

    bt_ota::HelloResp hello{};
    char failMsg[96] = {};
    if (!enterBtOtaBus(hello, bt_ota::kHelloTimeoutMs, failMsg, sizeof(failMsg))) {
        busy_.store(false, std::memory_order_release);
        xSemaphoreGive(opMutex_);
        copyStr(errOut, errOutSize, failMsg);
        setStatus(OtaState::Error, OtaTarget::DeviceName, 0u, 0u, 0u, failMsg);
        return false;
    }

    setStatus(OtaState::Busy, OtaTarget::DeviceName, 65u, 0u, 0u, "Applying device name to ESP32-BT...");

    bt_ota::SetNameReq req{};
    copyStr(req.name, sizeof(req.name), name);
    char confirmedName[bt_ota::kMaxBtNameLen + 1u]{};
    bt_ota::Status st = bt_ota::Status::ErrCrc;
    uint16_t respLen  = 0u;
    bool ok = false;
    for (uint8_t tries = 0u; tries < bt_ota::kMaxPacketRetries && !ok; ++tries) {
        const bool rxOk = uartExchange(bt_ota::Cmd::SetName, nextSeq_++,
                                       &req, sizeof(req), st,
                                       confirmedName, sizeof(confirmedName), respLen,
                                       1500u);
        if (rxOk && st == bt_ota::Status::Ok) {
            ok = true;
        }
    }

    exitBtOtaBus(true);
    busy_.store(false, std::memory_order_release);

    if (!ok) {
        xSemaphoreGive(opMutex_);
        snprintf(failMsg, sizeof(failMsg), "Failed to update device name on ESP32-BT (%s)", bt_ota::statusToStr(st));
        Serial.printf("[OTA] %s\n", failMsg);
        copyStr(errOut, errOutSize, failMsg);
        setStatus(OtaState::Error, OtaTarget::DeviceName, 0u, 0u, 0u, failMsg);
        return false;
    }

    confirmedName[bt_ota::kMaxBtNameLen] = '\0';
    const char* finalName = (confirmedName[0] != '\0') ? confirmedName : req.name;
    if (statusMutex_ != nullptr) xSemaphoreTake(statusMutex_, portMAX_DELAY);
    copyStr(snap_.btName, sizeof(snap_.btName), finalName);
    snap_.btSynced = true;
    if (statusMutex_ != nullptr) xSemaphoreGive(statusMutex_);

    char doneMsg[96];
    if (scheduleHostReboot) {
        hw_->setOtaAmpHold(true);
        rebootAtMs_.store(millis() + 900u, std::memory_order_release);
        rebootPending_.store(true, std::memory_order_release);
        snprintf(doneMsg, sizeof(doneMsg), "Device name changed to '%s' — rebooting to apply USB name...", finalName);
    } else {
        snprintf(doneMsg, sizeof(doneMsg), "Device name changed to '%s'", finalName);
    }
    Serial.printf("[OTA] %s\n", doneMsg);
    setStatus(OtaState::Success, OtaTarget::DeviceName, 100u, 0u, 0u, doneMsg);
    xSemaphoreGive(opMutex_);
    return true;
}
