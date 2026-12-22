#include "web_manager.h"

#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <cJSON.h>
#include <cstring>
#include <errno.h>
#include <esp_heap_caps.h>
#include <esp_http_server.h>
#include <fcntl.h>
#include <lwip/sockets.h>

#include "../audio/audio_engine.h"
#include "../hw/board_hw.h"
#include "../hw/ota_manager.h"
#include "../hw/settings_store.h"
#include "../ui/ui_manager.h"
#include "config.h"
#include "telemetry.h"
#include "web_assets.h"

namespace {

constexpr size_t   kStateJsonBufSize   = 4096u;
constexpr size_t   kWifiScanBufSize    = 2048u;
constexpr size_t   kMaxWsRxBytes       = 1024u;
constexpr size_t   kMaxPostBodyBytes   = 512u;
constexpr uint16_t kDnsPort            = 53u;
constexpr uint32_t kStaDropGraceMs     = 15000u;

// Static httpd server state & zero-fragmentation WebSocket broadcast buffers (Core 0 only).
// Large JSON serialization buffers are allocated in Octal PSRAM during WebManager::begin()
// to keep internal SRAM free for DMA, Wi-Fi/LwIP, and Core 1 real-time audio.
httpd_handle_t        g_httpd              = nullptr;
WebManager*           g_instance           = nullptr;
TelemetryPacket       g_wsTelemFrame{};
std::atomic<bool>     g_wsTelemPending{false};
char*                 g_wsStateBuf         = nullptr;
char*                 g_wifiScanBuf        = nullptr;
size_t                g_wsStateLen         = 0;
std::atomic<bool>     g_wsStatePending{false};

char* allocPsramCharBuf(size_t bytes) {
    char* p = static_cast<char*>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (p == nullptr) {
        p = static_cast<char*>(heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    return p;
}

inline uint32_t elapsedSince(uint32_t nowMs, uint32_t sinceMs) {
    const int32_t diff = static_cast<int32_t>(nowMs - sinceMs);
    return (diff > 0) ? static_cast<uint32_t>(diff) : 0u;
}

// Counts active WebSocket clients so telemetry/state work is skipped when no browser is open.
size_t countActiveWsClients(httpd_handle_t hd) {
    if (hd == nullptr) return 0u;
    size_t fds = HTTP_MAX_OPEN_SOCKETS;
    int clientFds[HTTP_MAX_OPEN_SOCKETS];
    if (httpd_get_client_list(hd, &fds, clientFds) != ESP_OK) {
        return 0u;
    }
    size_t count = 0u;
    for (size_t i = 0u; i < fds; ++i) {
        if (httpd_ws_get_fd_info(hd, clientFds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            ++count;
        }
    }
    return count;
}

void wsBroadcastFrameToAll(httpd_handle_t hd, httpd_ws_frame_t& pkt) {
    if (hd == nullptr) return;
    size_t fds = HTTP_MAX_OPEN_SOCKETS;
    int clientFds[HTTP_MAX_OPEN_SOCKETS];
    if (httpd_get_client_list(hd, &fds, clientFds) != ESP_OK) {
        return;
    }
    for (size_t i = 0u; i < fds; ++i) {
        if (httpd_ws_get_fd_info(hd, clientFds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            httpd_ws_send_frame_async(hd, clientFds[i], &pkt);
        }
    }
}

void wsBroadcastTelemetryWork(void* /*arg*/) {
    if (g_httpd != nullptr) {
        httpd_ws_frame_t pkt{};
        pkt.final      = true;
        pkt.fragmented = false;
        pkt.type       = HTTPD_WS_TYPE_BINARY;
        pkt.payload    = reinterpret_cast<uint8_t*>(&g_wsTelemFrame);
        pkt.len        = sizeof(g_wsTelemFrame);
        wsBroadcastFrameToAll(g_httpd, pkt);
    }
    g_wsTelemPending.store(false, std::memory_order_release);
}

void wsBroadcastStateWork(void* /*arg*/) {
    if (g_httpd != nullptr && g_wsStateBuf != nullptr && g_wsStateLen > 0u) {
        httpd_ws_frame_t pkt{};
        pkt.final      = true;
        pkt.fragmented = false;
        pkt.type       = HTTPD_WS_TYPE_TEXT;
        pkt.payload    = reinterpret_cast<uint8_t*>(g_wsStateBuf);
        pkt.len        = g_wsStateLen;
        wsBroadcastFrameToAll(g_httpd, pkt);
    }
    g_wsStatePending.store(false, std::memory_order_release);
}

// ---------------------------------------------------------------------------
// ESP-IDF esp_http_server URI & Error Handlers (Core 0 httpd task)
// ---------------------------------------------------------------------------
esp_err_t handleHttpRoot(httpd_req_t* req) {
    const bool apMode = (g_instance != nullptr) && g_instance->isApMode();
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", apMode ? "no-store" : "no-cache");
    const char* html = apMode ? web_assets::kWifiSetupHtml : web_assets::kWebAppHtml;
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

esp_err_t handleHttpWifiPage(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, web_assets::kWifiSetupHtml, HTTPD_RESP_USE_STRLEN);
}

esp_err_t handleHttpWifiScan(httpd_req_t* req) {
    auto* settings = static_cast<SettingsStore*>(req->user_ctx);
    const UserSettings cfg = settings->get();

    const int n = (g_instance != nullptr && g_instance->isReconnectPending())
                      ? 0
                      : WiFi.scanNetworks(false, false, false, 150);

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr) {
        if (n > 0) WiFi.scanDelete();
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    cJSON_AddStringToObject(root, "deviceName", cfg.deviceName);
    cJSON_AddStringToObject(root, "mode", (g_instance != nullptr && g_instance->isApMode()) ? "ap" : "sta");
    cJSON* nets = cJSON_AddArrayToObject(root, "networks");

    // Deduplicate SSIDs (keep strongest RSSI) and cap at 20 entries (PSRAM-backed, single-threaded httpd)
    struct NetEntry {
        char    ssid[33];
        int32_t rssi;
        bool    open;
    };
    NetEntry* entries = static_cast<NetEntry*>(
        heap_caps_malloc(sizeof(NetEntry) * 20u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (entries == nullptr) {
        entries = static_cast<NetEntry*>(
            heap_caps_malloc(sizeof(NetEntry) * 20u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    int entryCount = 0;

    if (entries != nullptr) {
        for (int i = 0; i < n; ++i) {
            const String s = WiFi.SSID(i);
            if (s.length() == 0) continue;
            const int32_t rssi = WiFi.RSSI(i);
            const bool isOpen  = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);

            int existing = -1;
            for (int j = 0; j < entryCount; ++j) {
                if (std::strcmp(entries[j].ssid, s.c_str()) == 0) {
                    existing = j;
                    break;
                }
            }
            if (existing >= 0) {
                if (rssi > entries[existing].rssi) {
                    entries[existing].rssi = rssi;
                    entries[existing].open = isOpen;
                }
            } else if (entryCount < 20) {
                std::strncpy(entries[entryCount].ssid, s.c_str(), sizeof(entries[entryCount].ssid) - 1u);
                entries[entryCount].ssid[sizeof(entries[entryCount].ssid) - 1u] = '\0';
                entries[entryCount].rssi = rssi;
                entries[entryCount].open = isOpen;
                ++entryCount;
            }
        }
    }
    if (n >= 0) {
        WiFi.scanDelete();
    }

    // Sort strongest signal first
    for (int i = 0; i < entryCount; ++i) {
        for (int j = i + 1; j < entryCount; ++j) {
            if (entries[j].rssi > entries[i].rssi) {
                const NetEntry tmp = entries[i];
                entries[i] = entries[j];
                entries[j] = tmp;
            }
        }
    }

    for (int i = 0; i < entryCount; ++i) {
        cJSON* item = cJSON_CreateObject();
        if (item == nullptr) break;
        cJSON_AddStringToObject(item, "ssid", entries[i].ssid);
        cJSON_AddNumberToObject(item, "rssi", entries[i].rssi);
        cJSON_AddBoolToObject(item, "open", entries[i].open);
        cJSON_AddItemToArray(nets, item);
    }
    if (entries != nullptr) {
        heap_caps_free(entries);
    }

    const bool printed = (g_wifiScanBuf != nullptr) &&
                         cJSON_PrintPreallocated(root, g_wifiScanBuf, static_cast<int>(kWifiScanBufSize), false);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (!printed) {
        return httpd_resp_send(req, "{\"networks\":[]}", HTTPD_RESP_USE_STRLEN);
    }
    return httpd_resp_send(req, g_wifiScanBuf, HTTPD_RESP_USE_STRLEN);
}

esp_err_t handleHttpNotFound(httpd_req_t* req, httpd_err_code_t /*err*/) {
    if (g_instance != nullptr && g_instance->isApMode()) {
        char ipBuf[20]{};
        g_instance->copyIpString(ipBuf, sizeof(ipBuf));
        char loc[48];
        snprintf(loc, sizeof(loc), "http://%s/", ipBuf[0] != '\0' ? ipBuf : "192.168.4.1");
        httpd_resp_set_status(req, "302 Found");
        httpd_resp_set_hdr(req, "Location", loc);
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        httpd_resp_set_type(req, "text/html");
        return httpd_resp_send(req, "Redirecting to Wi-Fi setup...", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not Found");
    return ESP_OK;
}

const char* otaStateStr(OtaState s) {
    switch (s) {
        case OtaState::Idle:    return "idle";
        case OtaState::Busy:    return "busy";
        case OtaState::Success: return "success";
        case OtaState::Error:   return "error";
        default:                return "idle";
    }
}

const char* otaTargetStr(OtaTarget t) {
    switch (t) {
        case OtaTarget::Host:       return "host";
        case OtaTarget::Bt:         return "bt";
        case OtaTarget::DeviceName: return "device_name";
        case OtaTarget::None:
        default:                    return "none";
    }
}

cJSON* buildOtaStatusJsonObj(const OtaStatusSnapshot& s) {
    cJSON* o = cJSON_CreateObject();
    if (o == nullptr) return nullptr;
    cJSON_AddStringToObject(o, "state", otaStateStr(s.state));
    cJSON_AddStringToObject(o, "target", otaTargetStr(s.target));
    cJSON_AddNumberToObject(o, "progress", static_cast<double>(s.progressPct));
    cJSON_AddNumberToObject(o, "bytesDone", static_cast<double>(s.bytesDone));
    cJSON_AddNumberToObject(o, "bytesTotal", static_cast<double>(s.bytesTotal));
    cJSON_AddStringToObject(o, "message", s.message);
    cJSON_AddStringToObject(o, "hostVariant", s.hostVariant);
    cJSON_AddStringToObject(o, "hostVersion", s.hostVersion);
    cJSON_AddStringToObject(o, "btVersion", s.btVersion);
    cJSON_AddStringToObject(o, "btName", s.btName);
    cJSON_AddBoolToObject(o, "btSynced", s.btSynced);
    cJSON_AddBoolToObject(o, "reboot", s.rebootPending);
    return o;
}

}  // namespace

// ---------------------------------------------------------------------------
// WebManager implementation
// ---------------------------------------------------------------------------
WebManager::WebManager() {
    strMutex_ = xSemaphoreCreateMutexStatic(&strMutexBuf_);
}

bool WebManager::begin(BoardHw& hw, AudioEngine& audio, SettingsStore& settings, UiManager& ui, OtaManager& ota) {
    hw_        = &hw;
    audio_     = &audio;
    settings_  = &settings;
    ui_        = &ui;
    ota_       = &ota;
    g_instance = this;
    if (g_wsStateBuf == nullptr) {
        g_wsStateBuf = allocPsramCharBuf(kStateJsonBufSize);
    }
    if (g_wifiScanBuf == nullptr) {
        g_wifiScanBuf = allocPsramCharBuf(kWifiScanBufSize);
    }
    setStatusStrings("IP: WiFi Init", "");
    return true;
}

void WebManager::requestDeviceNameApply(const char* name, bool rebootHostForUsb) {
    if (name == nullptr || name[0] == '\0') return;
    if (strMutex_ != nullptr) xSemaphoreTake(strMutex_, portMAX_DELAY);
    std::strncpy(pendingBtName_, name, sizeof(pendingBtName_) - 1u);
    pendingBtName_[sizeof(pendingBtName_) - 1u] = '\0';
    if (strMutex_ != nullptr) xSemaphoreGive(strMutex_);
    btNameRebootHost_.store(rebootHostForUsb, std::memory_order_release);
    btNameSyncReq_.store(true, std::memory_order_release);
}

bool WebManager::startTask() {
    if (hw_ == nullptr || audio_ == nullptr || settings_ == nullptr || ui_ == nullptr || ota_ == nullptr) {
        return false;
    }
    BaseType_t ok = xTaskCreatePinnedToCore(
        webTaskTrampoline,
        "web_core0",
        5120,
        this,
        2,
        nullptr,
        0);
    Serial.printf("[WEB] Core 0 Wi-Fi/HTTP/WS manager task: %s\n", ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

bool WebManager::isApMode() const {
    return static_cast<NetState>(netState_.load(std::memory_order_acquire)) == NetState::ApPortal;
}

bool WebManager::isStaConnected() const {
    return static_cast<NetState>(netState_.load(std::memory_order_acquire)) == NetState::ConnectedSta;
}

void WebManager::setStatusStrings(const char* statusLine, const char* ipStr) {
    if (strMutex_ != nullptr) xSemaphoreTake(strMutex_, portMAX_DELAY);
    std::strncpy(statusLine_, statusLine != nullptr ? statusLine : "", sizeof(statusLine_) - 1u);
    statusLine_[sizeof(statusLine_) - 1u] = '\0';
    std::strncpy(ipStr_, ipStr != nullptr ? ipStr : "", sizeof(ipStr_) - 1u);
    ipStr_[sizeof(ipStr_) - 1u] = '\0';
    if (strMutex_ != nullptr) xSemaphoreGive(strMutex_);
}

void WebManager::copyStatusLine(char* buf, size_t len) const {
    if (buf == nullptr || len == 0u) return;
    if (strMutex_ != nullptr) xSemaphoreTake(strMutex_, portMAX_DELAY);
    std::strncpy(buf, statusLine_, len - 1u);
    buf[len - 1u] = '\0';
    if (strMutex_ != nullptr) xSemaphoreGive(strMutex_);
}

void WebManager::copyIpString(char* buf, size_t len) const {
    if (buf == nullptr || len == 0u) return;
    if (strMutex_ != nullptr) xSemaphoreTake(strMutex_, portMAX_DELAY);
    std::strncpy(buf, ipStr_, len - 1u);
    buf[len - 1u] = '\0';
    if (strMutex_ != nullptr) xSemaphoreGive(strMutex_);
}

void WebManager::scheduleStateBroadcast() {
    forceStatePush_.store(true, std::memory_order_release);
}

size_t WebManager::serializeStateJson(char* outBuf, size_t outSize) {
    if (outBuf == nullptr || outSize < 64u) return 0u;

    const UserSettings cfg = settings_->get();
    const BoardStatus  st  = hw_->status();
    EqStageCoeffs stages[EQ_BAND_COUNT];
    bool  eqBypassed  = cfg.eq.bypassed;
    float eqPreGainDb = 0.0f;
    audio_->copyEqStages(stages, eqBypassed, eqPreGainDb);

    char ipBuf[20]{};
    copyIpString(ipBuf, sizeof(ipBuf));

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr) return 0u;

    cJSON_AddStringToObject(root, "type", "state");
    cJSON_AddNumberToObject(root, "rev", static_cast<double>(settings_->stateRev()));
    cJSON_AddStringToObject(root, "deviceName", cfg.deviceName);
    cJSON_AddStringToObject(root, "ip", ipBuf);
    cJSON_AddStringToObject(root, "mode", isApMode() ? "ap" : "sta");
    cJSON_AddNumberToObject(root, "sampleRate", static_cast<double>(AUDIO_SAMPLE_RATE));
    cJSON_AddNumberToObject(root, "totalSram", static_cast<double>(heap_caps_get_total_size(MALLOC_CAP_INTERNAL)));
    cJSON_AddNumberToObject(root, "totalPsram", static_cast<double>(ESP.getPsramSize()));
    cJSON_AddNumberToObject(root, "freePsram", static_cast<double>(ESP.getFreePsram()));
    cJSON_AddNumberToObject(root, "uptimeSec", static_cast<double>(millis() / 1000u));
    cJSON_AddBoolToObject(root, "audioDetected", st.audioDetected);
    cJSON_AddNumberToObject(root, "audioSrcMask", static_cast<double>(st.audioSourceMask));
    cJSON_AddBoolToObject(root, "usbMounted", audio_->isUsbMounted());
    cJSON_AddBoolToObject(root, "usbStreaming", audio_->isUsbStreaming());
    cJSON_AddNumberToObject(root, "usbRate", static_cast<double>(audio_->usbSampleRateHz()));
    cJSON_AddBoolToObject(root, "spdifLocked", audio_->isSpdifLocked());
    cJSON_AddNumberToObject(root, "spdifRate", static_cast<double>(audio_->spdifSampleRateHz()));

    cJSON* master = cJSON_AddObjectToObject(root, "master");
    cJSON_AddNumberToObject(master, "vol", static_cast<double>(cfg.masterVolDb));
    cJSON_AddNumberToObject(master, "pan", static_cast<double>(cfg.masterPan));
    cJSON_AddBoolToObject(master, "mute", cfg.masterMuted);

    cJSON* inputs = cJSON_AddArrayToObject(root, "inputs");
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        cJSON* ch = cJSON_CreateObject();
        cJSON_AddNumberToObject(ch, "vol", static_cast<double>(cfg.inputVolDb[i]));
        cJSON_AddNumberToObject(ch, "pan", static_cast<double>(cfg.inputPan[i]));
        cJSON_AddBoolToObject(ch, "mute", cfg.inputMuted[i]);
        cJSON_AddItemToArray(inputs, ch);
    }

    cJSON_AddNumberToObject(root, "fftSource", static_cast<double>(static_cast<uint8_t>(cfg.fftSource)));
    cJSON_AddBoolToObject(root, "eqFftOverlay", cfg.eqFftOverlay);
    cJSON_AddNumberToObject(root, "backlight", static_cast<double>(cfg.backlightPct));
    cJSON_AddNumberToObject(root, "ampOnDelayMs", static_cast<double>(cfg.ampOnDelayMs));
    cJSON_AddNumberToObject(root, "ampOffDelaySec", static_cast<double>(cfg.ampOffDelaySec));

    if (ota_ != nullptr) {
        cJSON* otaObj = buildOtaStatusJsonObj(ota_->status());
        if (otaObj != nullptr) {
            cJSON_AddItemToObject(root, "ota", otaObj);
        }
    }

    cJSON* eq = cJSON_AddObjectToObject(root, "eq");
    cJSON_AddBoolToObject(eq, "bypass", cfg.eq.bypassed);
    cJSON_AddNumberToObject(eq, "preGainDb", static_cast<double>(eqPreGainDb));
    cJSON* bands = cJSON_AddArrayToObject(eq, "bands");
    for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
        const EqBandConfig&  b = cfg.eq.bands[i];
        const EqStageCoeffs& s = stages[i];
        cJSON* item = cJSON_CreateObject();
        cJSON_AddBoolToObject(item, "en", b.enabled);
        cJSON_AddNumberToObject(item, "t", static_cast<double>(static_cast<uint8_t>(b.type)));
        cJSON_AddNumberToObject(item, "f", static_cast<double>(b.freqHz));
        cJSON_AddNumberToObject(item, "g", static_cast<double>(b.gainDb));
        cJSON_AddNumberToObject(item, "q", static_cast<double>(b.q));

        // Exact Cytomic TPT SVF stage coefficients [active, g, k, m0, m1, m2] shared with Core 1 DSP & LCD
        const double coeffArr[6] = {
            s.active ? 1.0 : 0.0,
            static_cast<double>(s.g),
            static_cast<double>(s.k),
            static_cast<double>(s.m0),
            static_cast<double>(s.m1),
            static_cast<double>(s.m2)
        };
        cJSON* coeffs = cJSON_CreateDoubleArray(coeffArr, 6);
        cJSON_AddItemToObject(item, "c", coeffs);
        cJSON_AddItemToArray(bands, item);
    }

    const bool ok = cJSON_PrintPreallocated(root, outBuf, static_cast<int>(outSize), false);
    cJSON_Delete(root);
    if (!ok) {
        Serial.println("[WEB] State JSON exceeded static buffer size");
        return 0u;
    }
    return std::strlen(outBuf);
}

void WebManager::handleWsCommandText(const char* jsonText, bool& sendStateToCaller) {
    sendStateToCaller = false;
    if (jsonText == nullptr || jsonText[0] == '\0') return;

    cJSON* root = cJSON_Parse(jsonText);
    if (root == nullptr) return;

    const cJSON* cmdItem = cJSON_GetObjectItemCaseSensitive(root, "cmd");
    if (!cJSON_IsString(cmdItem) || cmdItem->valuestring == nullptr) {
        cJSON_Delete(root);
        return;
    }
    const char* cmd = cmdItem->valuestring;

    if (std::strcmp(cmd, "get_state") == 0) {
        sendStateToCaller = true;
    } else if (std::strcmp(cmd, "master") == 0) {
        const UserSettings cur = settings_->get();
        float  vol  = cur.masterVolDb;
        int8_t pan  = cur.masterPan;
        bool   mute = cur.masterMuted;

        const cJSON* jVol  = cJSON_GetObjectItemCaseSensitive(root, "vol");
        const cJSON* jPan  = cJSON_GetObjectItemCaseSensitive(root, "pan");
        const cJSON* jMute = cJSON_GetObjectItemCaseSensitive(root, "mute");
        if (cJSON_IsNumber(jVol))  vol  = SettingsStore::clampVolumeDb(static_cast<float>(jVol->valuedouble));
        if (cJSON_IsNumber(jPan))  pan  = SettingsStore::clampPanPct(static_cast<int8_t>(lround(jPan->valuedouble)));
        if (cJSON_IsBool(jMute))   mute = cJSON_IsTrue(jMute);

        audio_->setMasterVolume(vol, pan, mute);
        settings_->setMasterVolume(vol, pan, mute);
    } else if (std::strcmp(cmd, "input") == 0) {
        const cJSON* jIdx = cJSON_GetObjectItemCaseSensitive(root, "idx");
        if (cJSON_IsNumber(jIdx)) {
            const int idx = jIdx->valueint;
            if (idx >= 0 && idx < static_cast<int>(AUDIO_INPUT_COUNT)) {
                const uint8_t ch = static_cast<uint8_t>(idx);
                const UserSettings cur = settings_->get();
                float  vol  = cur.inputVolDb[ch];
                int8_t pan  = cur.inputPan[ch];
                bool   mute = cur.inputMuted[ch];

                const cJSON* jVol  = cJSON_GetObjectItemCaseSensitive(root, "vol");
                const cJSON* jPan  = cJSON_GetObjectItemCaseSensitive(root, "pan");
                const cJSON* jMute = cJSON_GetObjectItemCaseSensitive(root, "mute");
                if (cJSON_IsNumber(jVol))  vol  = SettingsStore::clampVolumeDb(static_cast<float>(jVol->valuedouble));
                if (cJSON_IsNumber(jPan))  pan  = SettingsStore::clampPanPct(static_cast<int8_t>(lround(jPan->valuedouble)));
                if (cJSON_IsBool(jMute))   mute = cJSON_IsTrue(jMute);

                audio_->setInputMix(ch, vol, pan, mute);
                settings_->setInputMix(ch, vol, pan, mute);
            }
        }
    } else if (std::strcmp(cmd, "eq_bypass") == 0) {
        const cJSON* jByp = cJSON_GetObjectItemCaseSensitive(root, "bypass");
        if (cJSON_IsBool(jByp)) {
            EqConfig eq = settings_->get().eq;
            eq.bypassed = cJSON_IsTrue(jByp);
            audio_->setEqConfig(eq);
            settings_->setEqBypassed(eq.bypassed);
        }
    } else if (std::strcmp(cmd, "eq_band") == 0) {
        const cJSON* jIdx = cJSON_GetObjectItemCaseSensitive(root, "idx");
        if (cJSON_IsNumber(jIdx)) {
            const int idx = jIdx->valueint;
            if (idx >= 0 && idx < static_cast<int>(EQ_BAND_COUNT)) {
                const uint8_t b = static_cast<uint8_t>(idx);
                EqConfig eq = settings_->get().eq;
                EqBandConfig& band = eq.bands[b];

                const cJSON* jEn = cJSON_GetObjectItemCaseSensitive(root, "en");
                const cJSON* jT  = cJSON_GetObjectItemCaseSensitive(root, "t");
                const cJSON* jF  = cJSON_GetObjectItemCaseSensitive(root, "f");
                const cJSON* jG  = cJSON_GetObjectItemCaseSensitive(root, "g");
                const cJSON* jQ  = cJSON_GetObjectItemCaseSensitive(root, "q");

                if (cJSON_IsBool(jEn))   band.enabled = cJSON_IsTrue(jEn);
                if (cJSON_IsNumber(jT))  band.type    = eq_math::clampFilterType(static_cast<uint8_t>(jT->valueint));
                if (cJSON_IsNumber(jF))  band.freqHz  = eq_math::clampFreqHz(static_cast<float>(jF->valuedouble));
                if (cJSON_IsNumber(jG))  band.gainDb  = eq_math::clampGainDb(static_cast<float>(jG->valuedouble));
                if (cJSON_IsNumber(jQ))  band.q       = eq_math::clampQ(static_cast<float>(jQ->valuedouble));

                audio_->setEqConfig(eq);
                settings_->setEqBand(b, band);
            }
        }
    } else if (std::strcmp(cmd, "eq_reset") == 0) {
        const cJSON* jIdx = cJSON_GetObjectItemCaseSensitive(root, "idx");
        const int idx = cJSON_IsNumber(jIdx) ? jIdx->valueint : -1;
        const EqConfig def = EqConfig::defaultFlat();
        if (idx < 0) {
            audio_->setEqConfig(def);
            settings_->setEqConfig(def);
        } else if (idx < static_cast<int>(EQ_BAND_COUNT)) {
            const uint8_t b = static_cast<uint8_t>(idx);
            EqConfig eq = settings_->get().eq;
            eq.bands[b] = def.bands[b];
            audio_->setEqConfig(eq);
            settings_->setEqBand(b, eq.bands[b]);
        }
        scheduleStateBroadcast();
    } else if (std::strcmp(cmd, "fft_source") == 0) {
        const cJSON* jSrc = cJSON_GetObjectItemCaseSensitive(root, "source");
        if (cJSON_IsNumber(jSrc) && jSrc->valueint >= 0) {
            const FftSource src = SettingsStore::clampFftSource(static_cast<uint8_t>(jSrc->valueint));
            audio_->setFftSource(src);
            settings_->setFftSource(src);
        }
    } else if (std::strcmp(cmd, "eq_fft_overlay") == 0) {
        const cJSON* jEn = cJSON_GetObjectItemCaseSensitive(root, "enabled");
        if (cJSON_IsBool(jEn)) {
            settings_->setEqFftOverlay(cJSON_IsTrue(jEn));
        }
    } else if (std::strcmp(cmd, "backlight") == 0) {
        const cJSON* jPct = cJSON_GetObjectItemCaseSensitive(root, "pct");
        if (cJSON_IsNumber(jPct)) {
            int p = jPct->valueint;
            if (p < 5) p = 5;
            if (p > 100) p = 100;
            settings_->setBacklightPct(static_cast<uint8_t>(p));
        }
    } else if (std::strcmp(cmd, "amp_delays") == 0) {
        const cJSON* jOn  = cJSON_GetObjectItemCaseSensitive(root, "onMs");
        const cJSON* jOff = cJSON_GetObjectItemCaseSensitive(root, "offSec");
        if (cJSON_IsNumber(jOn)) {
            int v = jOn->valueint;
            if (v < 0) v = 0;
            if (v > static_cast<int>(AMP_ON_DELAY_MAX_MS)) v = static_cast<int>(AMP_ON_DELAY_MAX_MS);
            const uint16_t clamped = SettingsStore::clampAmpOnDelayMs(static_cast<uint16_t>(v));
            hw_->setAmpOnDelayMs(clamped);
            settings_->setAmpOnDelayMs(clamped);
        }
        if (cJSON_IsNumber(jOff)) {
            int v = jOff->valueint;
            if (v < 0) v = 0;
            if (v > static_cast<int>(AMP_OFF_DELAY_MAX_SEC)) v = static_cast<int>(AMP_OFF_DELAY_MAX_SEC);
            const uint16_t clamped = SettingsStore::clampAmpOffDelaySec(static_cast<uint16_t>(v));
            hw_->setAmpOffDelaySec(clamped);
            settings_->setAmpOffDelaySec(clamped);
        }
    } else if (std::strcmp(cmd, "amp_reset") == 0) {
        hw_->triggerManualAmpReset();
    } else if (std::strcmp(cmd, "device_name") == 0) {
        const cJSON* jName = cJSON_GetObjectItemCaseSensitive(root, "name");
        if (cJSON_IsString(jName) && jName->valuestring != nullptr) {
            settings_->setDeviceName(jName->valuestring);
            const UserSettings updated = settings_->get();
            WiFi.setHostname(updated.deviceName);
            if (isStaConnected()) {
                MDNS.end();
                const bool mdnsOk = MDNS.begin(updated.deviceName);
                if (mdnsOk) {
                    MDNS.addService("http", "tcp", HTTP_SERVER_PORT);
                }
                Serial.printf("[WEB] Device name updated to '%s' (mDNS=%s, http://%s.local)\n",
                              updated.deviceName,
                              mdnsOk ? "OK" : "FAIL",
                              updated.deviceName);
            }
            requestDeviceNameApply(updated.deviceName, true);
            scheduleStateBroadcast();
        }
    } else if (std::strcmp(cmd, "reset_all") == 0) {
        settings_->resetUserSettingsToDefaults();
        const UserSettings def = settings_->get();
        audio_->setMasterVolume(def.masterVolDb, def.masterPan, def.masterMuted);
        for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
            audio_->setInputMix(i, def.inputVolDb[i], def.inputPan[i], def.inputMuted[i]);
        }
        audio_->setEqConfig(def.eq);
        audio_->setFftSource(def.fftSource);
        hw_->setAmpOnDelayMs(def.ampOnDelayMs);
        hw_->setAmpOffDelaySec(def.ampOffDelaySec);
        scheduleStateBroadcast();
        Serial.println("[WEB] Reset all user settings to factory defaults");
    }

    cJSON_Delete(root);
}

bool WebManager::startHttpServer() {
    if (g_httpd != nullptr) return true;

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port         = HTTP_SERVER_PORT;
    cfg.max_open_sockets    = HTTP_MAX_OPEN_SOCKETS;
    cfg.max_uri_handlers    = 12;
    cfg.stack_size          = 6144;  // Internal SRAM stack (safe for esp_ota_* flash writes)
    cfg.core_id             = 0;     // Core 0 httpd task (keeps Core 1 100% real-time audio)
    cfg.lru_purge_enable    = true;
    cfg.keep_alive_enable   = true;
    cfg.keep_alive_idle     = 10;
    cfg.keep_alive_interval = 5;
    cfg.keep_alive_count    = 3;
    cfg.recv_wait_timeout   = 15;
    cfg.send_wait_timeout   = 15;

    const esp_err_t rc = httpd_start(&g_httpd, &cfg);
    if (rc != ESP_OK || g_httpd == nullptr) {
        Serial.printf("[WEB] esp_http_server start failed: err=%d\n", static_cast<int>(rc));
        g_httpd = nullptr;
        return false;
    }

    const httpd_uri_t uriRoot = {
        .uri          = "/",
        .method       = HTTP_GET,
        .handler      = handleHttpRoot,
        .user_ctx     = this,
        .is_websocket = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };
    const httpd_uri_t uriWifiPage = {
        .uri          = "/wifi",
        .method       = HTTP_GET,
        .handler      = handleHttpWifiPage,
        .user_ctx     = this,
        .is_websocket = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };
    const httpd_uri_t uriWifiScan = {
        .uri          = "/api/wifi/scan",
        .method       = HTTP_GET,
        .handler      = handleHttpWifiScan,
        .user_ctx     = settings_,
        .is_websocket = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };

    const httpd_uri_t uriWifiSave = {
        .uri    = "/api/wifi",
        .method = HTTP_POST,
        .handler = [](httpd_req_t* req) -> esp_err_t {
            auto* self = static_cast<WebManager*>(req->user_ctx);
            if (req->content_len == 0 || req->content_len > kMaxPostBodyBytes) {
                httpd_resp_set_type(req, "application/json");
                httpd_resp_set_status(req, "400 Bad Request");
                return httpd_resp_send(req, "{\"ok\":false,\"error\":\"Invalid body size\"}", HTTPD_RESP_USE_STRLEN);
            }

            char body[kMaxPostBodyBytes + 1u];
            size_t received = 0u;
            while (received < req->content_len) {
                const int r = httpd_req_recv(req, body + received, req->content_len - received);
                if (r <= 0) {
                    if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
                    return ESP_FAIL;
                }
                received += static_cast<size_t>(r);
            }
            body[received] = '\0';

            cJSON* root = cJSON_Parse(body);
            if (root == nullptr) {
                httpd_resp_set_type(req, "application/json");
                httpd_resp_set_status(req, "400 Bad Request");
                return httpd_resp_send(req, "{\"ok\":false,\"error\":\"Malformed JSON\"}", HTTPD_RESP_USE_STRLEN);
            }

            const cJSON* jSsid = cJSON_GetObjectItemCaseSensitive(root, "ssid");
            const cJSON* jPass = cJSON_GetObjectItemCaseSensitive(root, "password");
            const cJSON* jName = cJSON_GetObjectItemCaseSensitive(root, "deviceName");

            const char* ssid = (cJSON_IsString(jSsid) && jSsid->valuestring != nullptr) ? jSsid->valuestring : "";
            const char* pass = (cJSON_IsString(jPass) && jPass->valuestring != nullptr) ? jPass->valuestring : "";
            const char* name = (cJSON_IsString(jName) && jName->valuestring != nullptr) ? jName->valuestring : nullptr;

            if (ssid[0] == '\0') {
                cJSON_Delete(root);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_set_status(req, "400 Bad Request");
                return httpd_resp_send(req, "{\"ok\":false,\"error\":\"SSID is required\"}", HTTPD_RESP_USE_STRLEN);
            }

            const UserSettings prev = self->settings_->get();
            self->settings_->setWifiCredentials(ssid, pass, name);
            const UserSettings updated = self->settings_->get();
            cJSON_Delete(root);
            if (std::strcmp(prev.deviceName, updated.deviceName) != 0) {
                self->requestDeviceNameApply(updated.deviceName, true);
            }

            cJSON* resp = cJSON_CreateObject();
            cJSON_AddBoolToObject(resp, "ok", true);
            cJSON_AddStringToObject(resp, "ssid", updated.wifiSsid);
            cJSON_AddStringToObject(resp, "deviceName", updated.deviceName);
            char respBuf[256];
            const bool okPrint = cJSON_PrintPreallocated(resp, respBuf, sizeof(respBuf), false);
            cJSON_Delete(resp);

            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            const esp_err_t sendRc = httpd_resp_send(
                req,
                okPrint ? respBuf : "{\"ok\":true}",
                HTTPD_RESP_USE_STRLEN);

            // Defer reconnect slightly so the HTTP 200 JSON flushes cleanly to the browser
            self->wifiReconnectAtMs_.store(millis() + 600u, std::memory_order_release);
            self->wifiReconnectReq_.store(true, std::memory_order_release);
            return sendRc;
        },
        .user_ctx     = this,
        .is_websocket = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };

    const httpd_uri_t uriWs = {
        .uri    = "/ws",
        .method = HTTP_GET,
        .handler = [](httpd_req_t* req) -> esp_err_t {
            auto* self = static_cast<WebManager*>(req->user_ctx);
            if (req->method == HTTP_GET) {
                // WebSocket upgrade handshake completed; push full state on next web_core0 tick
                self->scheduleStateBroadcast();
                return ESP_OK;
            }

            httpd_ws_frame_t wsPkt{};
            esp_err_t ret = httpd_ws_recv_frame(req, &wsPkt, 0);
            if (ret != ESP_OK) {
                return ret;
            }
            if (wsPkt.len == 0u) {
                return ESP_OK;
            }
            if (wsPkt.len > kMaxWsRxBytes) {
                return ESP_ERR_INVALID_SIZE;
            }

            uint8_t rxBuf[kMaxWsRxBytes + 1u];
            wsPkt.payload = rxBuf;
            ret = httpd_ws_recv_frame(req, &wsPkt, wsPkt.len);
            if (ret != ESP_OK) {
                return ret;
            }
            rxBuf[wsPkt.len] = '\0';

            if (wsPkt.type == HTTPD_WS_TYPE_TEXT) {
                bool requestState = false;
                self->handleWsCommandText(reinterpret_cast<const char*>(rxBuf), requestState);
                if (requestState) {
                    // Reuse single static broadcast buffer via web_core0 + httpd_queue_work (saves 4 KB SRAM)
                    self->scheduleStateBroadcast();
                }
            }
            return ESP_OK;
        },
        .user_ctx                 = this,
        .is_websocket             = true,
        .handle_ws_control_frames = false,  // Let esp_http_server auto-handle PING/PONG & CLOSE socket teardown
        .supported_subprotocol    = nullptr,
    };

    const httpd_uri_t uriOtaStatus = {
        .uri    = "/api/ota/status",
        .method = HTTP_GET,
        .handler = [](httpd_req_t* req) -> esp_err_t {
            auto* self = static_cast<WebManager*>(req->user_ctx);
            cJSON* obj = buildOtaStatusJsonObj(self->ota_->status());
            char buf[512];
            const bool ok = (obj != nullptr) && cJSON_PrintPreallocated(obj, buf, sizeof(buf), false);
            if (obj != nullptr) cJSON_Delete(obj);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            return httpd_resp_send(req, ok ? buf : "{\"state\":\"idle\"}", HTTPD_RESP_USE_STRLEN);
        },
        .user_ctx                 = this,
        .is_websocket             = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };

    const httpd_uri_t uriOtaHost = {
        .uri    = "/api/ota/host",
        .method = HTTP_POST,
        .handler = [](httpd_req_t* req) -> esp_err_t {
            auto* self = static_cast<WebManager*>(req->user_ctx);
            char errBuf[128]{};
            const bool ok = self->ota_->flashHostFromHttp(req, errBuf, sizeof(errBuf));
            const OtaStatusSnapshot snap = self->ota_->status();

            cJSON* root = cJSON_CreateObject();
            cJSON_AddBoolToObject(root, "ok", ok);
            cJSON_AddStringToObject(root, "message", ok ? snap.message : errBuf);
            cJSON_AddBoolToObject(root, "reboot", snap.rebootPending);
            cJSON* stObj = buildOtaStatusJsonObj(snap);
            if (stObj != nullptr) cJSON_AddItemToObject(root, "ota", stObj);
            char respBuf[640];
            const bool printed = cJSON_PrintPreallocated(root, respBuf, sizeof(respBuf), false);
            cJSON_Delete(root);

            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            if (!ok) {
                httpd_resp_set_status(req, "400 Bad Request");
                httpd_resp_set_hdr(req, "Connection", "close");
            }
            self->scheduleStateBroadcast();
            const esp_err_t sendRc = httpd_resp_send(
                req,
                printed ? respBuf : (ok ? "{\"ok\":true}" : "{\"ok\":false}"),
                HTTPD_RESP_USE_STRLEN);
            if (!ok) {
                // Close socket immediately so httpd does not spin draining unread MBs of rejected POST body
                httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
            }
            return sendRc;
        },
        .user_ctx                 = this,
        .is_websocket             = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };

    const httpd_uri_t uriOtaBt = {
        .uri    = "/api/ota/bt",
        .method = HTTP_POST,
        .handler = [](httpd_req_t* req) -> esp_err_t {
            auto* self = static_cast<WebManager*>(req->user_ctx);
            char errBuf[128]{};
            const bool ok = self->ota_->flashBtFromHttp(req, errBuf, sizeof(errBuf));
            const OtaStatusSnapshot snap = self->ota_->status();

            cJSON* root = cJSON_CreateObject();
            cJSON_AddBoolToObject(root, "ok", ok);
            cJSON_AddStringToObject(root, "message", ok ? snap.message : errBuf);
            cJSON_AddBoolToObject(root, "reboot", false);
            cJSON* stObj = buildOtaStatusJsonObj(snap);
            if (stObj != nullptr) cJSON_AddItemToObject(root, "ota", stObj);
            char respBuf[640];
            const bool printed = cJSON_PrintPreallocated(root, respBuf, sizeof(respBuf), false);
            cJSON_Delete(root);

            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            if (!ok) {
                httpd_resp_set_status(req, "400 Bad Request");
                httpd_resp_set_hdr(req, "Connection", "close");
            }
            self->scheduleStateBroadcast();
            const esp_err_t sendRc = httpd_resp_send(
                req,
                printed ? respBuf : (ok ? "{\"ok\":true}" : "{\"ok\":false}"),
                HTTPD_RESP_USE_STRLEN);
            if (!ok) {
                httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
            }
            return sendRc;
        },
        .user_ctx                 = this,
        .is_websocket             = false,
        .handle_ws_control_frames = false,
        .supported_subprotocol    = nullptr,
    };

    httpd_register_uri_handler(g_httpd, &uriRoot);
    httpd_register_uri_handler(g_httpd, &uriWifiPage);
    httpd_register_uri_handler(g_httpd, &uriWifiScan);
    httpd_register_uri_handler(g_httpd, &uriWifiSave);
    httpd_register_uri_handler(g_httpd, &uriOtaStatus);
    httpd_register_uri_handler(g_httpd, &uriOtaHost);
    httpd_register_uri_handler(g_httpd, &uriOtaBt);
    httpd_register_uri_handler(g_httpd, &uriWs);
    httpd_register_err_handler(g_httpd, HTTPD_404_NOT_FOUND, handleHttpNotFound);

    Serial.printf("[WEB] esp_http_server started on port %u (Core 0, max_sockets=%u, WS=ON)\n",
                  static_cast<unsigned>(HTTP_SERVER_PORT),
                  static_cast<unsigned>(HTTP_MAX_OPEN_SOCKETS));
    return true;
}

void WebManager::stopHttpServer() {
    if (g_httpd != nullptr) {
        httpd_stop(g_httpd);
        g_httpd = nullptr;
        g_wsTelemPending.store(false, std::memory_order_release);
        g_wsStatePending.store(false, std::memory_order_release);
    }
}

void WebManager::startCaptiveDns() {
    stopCaptiveDns();
    const int fd = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        Serial.println("[WEB] Captive DNS socket create failed");
        return;
    }

    int reuse = 1;
    lwip_setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int flags = lwip_fcntl(fd, F_GETFL, 0);
    lwip_fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(kDnsPort);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (lwip_bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        Serial.println("[WEB] Captive DNS bind port 53 failed");
        lwip_close(fd);
        return;
    }
    dnsSock_ = fd;
}

void WebManager::stopCaptiveDns() {
    if (dnsSock_ >= 0) {
        lwip_close(dnsSock_);
        dnsSock_ = -1;
    }
}

void WebManager::pollCaptiveDns() {
    if (dnsSock_ < 0) return;

    uint8_t req[256];
    uint8_t resp[288];
    const IPAddress apIp = WiFi.softAPIP();
    if (apIp[0] == 0u) return;

    for (int iter = 0; iter < 8; ++iter) {
        sockaddr_in client{};
        socklen_t clientLen = sizeof(client);
        const int len = lwip_recvfrom(
            dnsSock_, req, sizeof(req), 0,
            reinterpret_cast<sockaddr*>(&client), &clientLen);
        if (len < 12) {
            break;
        }

        // Only respond to standard DNS queries (QR == 0) with >= 1 question
        if ((req[2] & 0x80u) != 0u) continue;
        const uint16_t qdCount = static_cast<uint16_t>((req[4] << 8) | req[5]);
        if (qdCount == 0u) continue;

        // Walk QNAME safely to find end of first question (QNAME + QTYPE + QCLASS)
        int pos = 12;
        bool validName = false;
        while (pos < len) {
            const uint8_t labelLen = req[pos];
            if (labelLen == 0u) {
                ++pos;
                validName = true;
                break;
            }
            if ((labelLen & 0xC0u) != 0u) {
                // Compressed name pointer
                pos += 2;
                validName = (pos <= len);
                break;
            }
            pos += 1 + static_cast<int>(labelLen);
        }
        if (!validName || pos + 4 > len) continue;

        const uint16_t qType = static_cast<uint16_t>((req[pos] << 8) | req[pos + 1]);
        const int qEnd = pos + 4;
        if (qEnd + 16 > static_cast<int>(sizeof(resp))) continue;

        std::memcpy(resp, req, static_cast<size_t>(qEnd));
        resp[2] = static_cast<uint8_t>(0x84u | (req[2] & 0x01u));  // QR=1, AA=1, preserve RD
        resp[3] = 0x00u;                                            // NoError
        resp[4] = 0x00u; resp[5] = 0x01u;                           // QDCOUNT = 1
        resp[8] = 0x00u; resp[9] = 0x00u;                           // NSCOUNT = 0
        resp[10] = 0x00u; resp[11] = 0x00u;                         // ARCOUNT = 0

        int outLen = qEnd;
        if (qType == 1u || qType == 255u) {  // A or ANY -> resolve to AP IPv4
            resp[6] = 0x00u; resp[7] = 0x01u;  // ANCOUNT = 1
            resp[outLen++] = 0xC0u; resp[outLen++] = 0x0Cu;  // Pointer to QNAME at offset 12
            resp[outLen++] = 0x00u; resp[outLen++] = 0x01u;  // TYPE A
            resp[outLen++] = 0x00u; resp[outLen++] = 0x01u;  // CLASS IN
            resp[outLen++] = 0x00u; resp[outLen++] = 0x00u;
            resp[outLen++] = 0x00u; resp[outLen++] = 0x3Cu;  // TTL = 60 s
            resp[outLen++] = 0x00u; resp[outLen++] = 0x04u;  // RDLENGTH = 4
            resp[outLen++] = apIp[0];
            resp[outLen++] = apIp[1];
            resp[outLen++] = apIp[2];
            resp[outLen++] = apIp[3];
        } else {
            // AAAA / other query types: empty NoError so clients fall back to IPv4 A lookup
            resp[6] = 0x00u; resp[7] = 0x00u;  // ANCOUNT = 0
        }

        lwip_sendto(dnsSock_, resp, static_cast<size_t>(outLen), 0,
                    reinterpret_cast<const sockaddr*>(&client), clientLen);
    }
}

void WebManager::startStaConnect(uint32_t nowMs) {
    const UserSettings cfg = settings_->get();
    stopCaptiveDns();
    MDNS.end();

    if (cfg.wifiSsid[0] == '\0') {
        enterApPortal(nowMs);
        return;
    }

    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(cfg.deviceName);
    WiFi.begin(cfg.wifiSsid, cfg.wifiPass);

    netState_.store(static_cast<uint8_t>(NetState::ConnectingSta), std::memory_order_release);
    stateStartMs_   = nowMs;
    staLostSinceMs_ = 0u;
    setStatusStrings("WiFi: Connecting", "");
    Serial.printf("[WEB] Connecting to Wi-Fi SSID '%s' (timeout %lu s)...\n",
                  cfg.wifiSsid,
                  static_cast<unsigned long>(WIFI_CONNECT_TIMEOUT_MS / 1000u));
}

void WebManager::enterStaConnected(uint32_t nowMs) {
    const UserSettings cfg = settings_->get();
    stopCaptiveDns();
    WiFi.softAPdisconnect(true);

    MDNS.end();
    const bool mdnsOk = MDNS.begin(cfg.deviceName);
    if (mdnsOk) {
        MDNS.addService("http", "tcp", HTTP_SERVER_PORT);
    }

    const IPAddress ip = WiFi.localIP();
    char ipStr[20];
    snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    char statusStr[32];
    snprintf(statusStr, sizeof(statusStr), "IP: %s", ipStr);
    setStatusStrings(statusStr, ipStr);

    netState_.store(static_cast<uint8_t>(NetState::ConnectedSta), std::memory_order_release);
    stateStartMs_   = nowMs;
    staLostSinceMs_ = 0u;

    startHttpServer();
    scheduleStateBroadcast();

    Serial.printf("[WEB] Wi-Fi STA connected: IP=%s, mDNS=%s (http://%s.local)\n",
                  ipStr,
                  mdnsOk ? "OK" : "FAILED",
                  cfg.deviceName);
}

void WebManager::enterApPortal(uint32_t nowMs) {
    const UserSettings cfg = settings_->get();
    MDNS.end();
    WiFi.disconnect(false, false);
    // WIFI_AP_STA with STA idle allows /api/wifi/scan to work while broadcasting the open AP
    WiFi.mode(WIFI_AP_STA);
    const bool apOk = WiFi.softAP(cfg.deviceName);  // Open AP (no password)

    // Wait briefly for AP netif IP assignment so softAPIP() is never 0.0.0.0
    IPAddress ip = WiFi.softAPIP();
    for (int wait = 0; wait < 15 && ip[0] == 0u; ++wait) {
        vTaskDelay(pdMS_TO_TICKS(20));
        ip = WiFi.softAPIP();
    }
    if (ip[0] == 0u) {
        ip = IPAddress(192, 168, 4, 1);
    }
    char ipStr[20];
    snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    char statusStr[32];
    snprintf(statusStr, sizeof(statusStr), "AP: %s", ipStr);
    setStatusStrings(statusStr, ipStr);

    netState_.store(static_cast<uint8_t>(NetState::ApPortal), std::memory_order_release);
    stateStartMs_   = nowMs;
    staLostSinceMs_ = 0u;

    startCaptiveDns();
    startHttpServer();

    Serial.printf("[WEB] Open AP '%s' %s: IP=%s (captive portal DNS active)\n",
                  cfg.deviceName,
                  apOk ? "active" : "FAILED",
                  ipStr);
}

void WebManager::updateWifiFsm(uint32_t nowMs) {
    if (wifiReconnectReq_.load(std::memory_order_acquire)) {
        const uint32_t targetMs = wifiReconnectAtMs_.load(std::memory_order_acquire);
        if (static_cast<int32_t>(nowMs - targetMs) >= 0) {
            wifiReconnectReq_.store(false, std::memory_order_release);
            startStaConnect(nowMs);
            return;
        }
    }

    const NetState st = static_cast<NetState>(netState_.load(std::memory_order_acquire));
    switch (st) {
        case NetState::Idle:
            startStaConnect(nowMs);
            break;

        case NetState::ConnectingSta:
            if (WiFi.status() == WL_CONNECTED) {
                enterStaConnected(nowMs);
            } else if (elapsedSince(nowMs, stateStartMs_) >= WIFI_CONNECT_TIMEOUT_MS) {
                Serial.printf("[WEB] Wi-Fi STA connection timed out (%lu ms); falling back to open AP\n",
                              static_cast<unsigned long>(WIFI_CONNECT_TIMEOUT_MS));
                enterApPortal(nowMs);
            }
            break;

        case NetState::ConnectedSta:
            if (WiFi.status() != WL_CONNECTED) {
                if (staLostSinceMs_ == 0u) {
                    staLostSinceMs_ = nowMs;
                    setStatusStrings("WiFi: Reconnecting", "");
                    WiFi.reconnect();
                } else if (elapsedSince(nowMs, staLostSinceMs_) >= kStaDropGraceMs) {
                    Serial.println("[WEB] Wi-Fi STA link lost; retrying connect / AP fallback");
                    startStaConnect(nowMs);
                }
            } else if (staLostSinceMs_ != 0u) {
                staLostSinceMs_ = 0u;
                enterStaConnected(nowMs);
            }
            break;

        case NetState::ApPortal:
            pollCaptiveDns();
            break;
    }
}

void WebManager::maybeBroadcastState() {
    if (g_httpd == nullptr) return;
    if (ota_ != nullptr && ota_->isBusy()) return;

    const uint16_t rev     = settings_->stateRev();
    const uint32_t otaSeq  = (ota_ != nullptr) ? ota_->statusSeq() : 0u;
    const BoardStatus hwSt = hw_->status();
    const uint8_t metaKey = static_cast<uint8_t>(
        (audio_->isUsbMounted() ? 1u : 0u) |
        (audio_->isUsbStreaming() ? 2u : 0u) |
        (audio_->isSpdifLocked() ? 4u : 0u) |
        (hwSt.audioDetected ? 8u : 0u) |
        ((hwSt.audioSourceMask & 0x0Fu) << 4));

    const bool revChanged  = (rev != lastBroadcastRev_);
    const bool metaChanged = (metaKey != lastMetaKey_);
    const bool otaChanged  = (otaSeq != lastOtaSeq_);
    const bool forced      = forceStatePush_.load(std::memory_order_acquire);

    if (!revChanged && !metaChanged && !otaChanged && !forced) {
        return;
    }

    // Throttle continuous JSON state broadcasts during rapid WebUI slider drags (~6.7 Hz max)
    // so cJSON serialization + Wi-Fi TX never spike Core 0 CPU.
    const uint32_t nowMs = millis();
    if (!forced && !otaChanged && elapsedSince(nowMs, lastStateBroadcastMs_) < 150u) {
        return;
    }

    if (countActiveWsClients(g_httpd) == 0u) {
        lastBroadcastRev_     = rev;
        lastMetaKey_          = metaKey;
        lastOtaSeq_           = otaSeq;
        lastStateBroadcastMs_ = nowMs;
        forceStatePush_.store(false, std::memory_order_release);
        return;
    }

    if (g_wsStateBuf == nullptr || g_wsStatePending.exchange(true, std::memory_order_acq_rel)) {
        return;  // Previous async broadcast still in flight; retry on next tick
    }

    const size_t len = serializeStateJson(g_wsStateBuf, kStateJsonBufSize);
    if (len == 0u) {
        g_wsStatePending.store(false, std::memory_order_release);
        return;
    }
    g_wsStateLen = len;

    if (httpd_queue_work(g_httpd, wsBroadcastStateWork, nullptr) == ESP_OK) {
        lastBroadcastRev_     = rev;
        lastMetaKey_          = metaKey;
        lastOtaSeq_           = otaSeq;
        lastStateBroadcastMs_ = nowMs;
        forceStatePush_.store(false, std::memory_order_release);
    } else {
        g_wsStatePending.store(false, std::memory_order_release);
    }
}

void WebManager::broadcastTelemetry() {
    if (g_httpd == nullptr || countActiveWsClients(g_httpd) == 0u) {
        return;
    }
    if (ota_ != nullptr && ota_->isBusy()) {
        return;
    }
    if (g_wsTelemPending.exchange(true, std::memory_order_acq_rel)) {
        return;  // Previous telemetry frame still draining on httpd task
    }

    const BoardStatus  st  = hw_->status();
    const UserSettings cfg = settings_->get();
    UiLiveTelemetry    uiT{};
    ui_->readLiveTelemetry(uiT);
    FftSnapshot        fftSnap{};
    audio_->readFftSnapshot(fftSnap);

    uint8_t flags = 0u;
    if (st.ampFault)          flags |= STATUS_AMP_FAULT;
    if (st.ampClipOtw)        flags |= STATUS_AMP_CLIP_OTW;
    if (st.analogJack)        flags |= STATUS_ANALOG_JACK;
    if (st.codecError)        flags |= STATUS_CODEC_ERROR;
    if (cfg.eq.bypassed)      flags |= STATUS_EQ_BYPASS;
    if (cfg.masterMuted)      flags |= STATUS_MASTER_MUTE;
    if (st.ampResetCooldown)  flags |= STATUS_AMP_RESET_COOLDOWN;
    if (st.ampInReset)        flags |= STATUS_AMP_IN_RESET;

    g_wsTelemFrame.magic           = TELEMETRY_MAGIC;
    g_wsTelemFrame.version         = TELEMETRY_VERSION;
    g_wsTelemFrame.state_rev       = settings_->stateRev();
    g_wsTelemFrame.status_flags    = flags;
    g_wsTelemFrame.fft_source      = static_cast<uint8_t>(audio_->fftSource());
    g_wsTelemFrame.cpu_core0_pct   = uiT.cpu0Pct;
    g_wsTelemFrame.cpu_core1_pct   = uiT.cpu1Pct;
    g_wsTelemFrame.free_heap_bytes = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    std::memcpy(g_wsTelemFrame.meter_rms,  uiT.meterRms,  sizeof(g_wsTelemFrame.meter_rms));
    std::memcpy(g_wsTelemFrame.meter_peak, uiT.meterPeak, sizeof(g_wsTelemFrame.meter_peak));
    std::memcpy(g_wsTelemFrame.fft_bins,   fftSnap.binsDb, sizeof(g_wsTelemFrame.fft_bins));

    if (httpd_queue_work(g_httpd, wsBroadcastTelemetryWork, nullptr) != ESP_OK) {
        g_wsTelemPending.store(false, std::memory_order_release);
    }
}

void WebManager::webTaskTrampoline(void* arg) {
    static_cast<WebManager*>(arg)->taskLoop();
}

void WebManager::taskLoop() {
    // Initialize Wi-Fi stack strictly on Core 0 so Wi-Fi/LwIP stays off Core 1
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.setSleep(false);

    // Probe ESP32-BT firmware version once at boot (and heal BT name if out of sync with Host NVS)
    if (ota_ != nullptr && settings_ != nullptr) {
        const UserSettings bootCfg = settings_->get();
        ota_->probeAndSyncBtOnBoot(bootCfg.deviceName);
    }

    lastTelemetryMs_   = millis();
    lastMetaRefreshMs_ = lastTelemetryMs_;

    for (;;) {
        const uint32_t nowMs = millis();

        if (ota_ != nullptr) {
            ota_->pollPendingReboot();
            if (btNameSyncReq_.exchange(false, std::memory_order_acq_rel) &&
                !ota_->isBusy() &&
                !ota_->isRebootPending()) {
                char nameCopy[33]{};
                if (strMutex_ != nullptr) xSemaphoreTake(strMutex_, portMAX_DELAY);
                std::strncpy(nameCopy, pendingBtName_, sizeof(nameCopy) - 1u);
                if (strMutex_ != nullptr) xSemaphoreGive(strMutex_);
                const bool rebootHost = btNameRebootHost_.load(std::memory_order_acquire);
                if (nameCopy[0] != '\0') {
                    ota_->applyDeviceName(nameCopy, rebootHost);
                    scheduleStateBroadcast();
                }
            }
        }

        updateWifiFsm(nowMs);

        if (g_httpd != nullptr) {
            maybeBroadcastState();

            if (elapsedSince(nowMs, lastTelemetryMs_) >= TELEMETRY_INTERVAL_MS) {
                lastTelemetryMs_ = nowMs;
                broadcastTelemetry();
            }

            // Refresh slow metadata (PSRAM free, uptime, sample rates) every 5 s while a client is open
            if (elapsedSince(nowMs, lastMetaRefreshMs_) >= 5000u) {
                lastMetaRefreshMs_ = nowMs;
                if (countActiveWsClients(g_httpd) > 0u) {
                    forceStatePush_.store(true, std::memory_order_release);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
