#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class AudioEngine;
class BoardHw;
class OtaManager;
class SettingsStore;
class UiManager;

// Core 0 Wi-Fi/AP Captive Portal + esp_http_server (HTTP + WebSocket) manager:
//   - Boots STA against saved NVS credentials with a 10 s timeout (WIFI_CONNECT_TIMEOUT_MS)
//   - Falls back to an open AP ("mason-preamp" or configured deviceName) with captive portal
//     UDP DNS responder + 302 redirect to GET / Wi-Fi configuration page
//   - Serves single-page web console in STA mode (no AP broadcast when connected) + mDNS
//   - Broadcasts 64-byte binary TelemetryPacket @ 10 Hz and cJSON full state on connect/changes
//     from static buffers via httpd_queue_work() + httpd_ws_send_frame_async()
class WebManager {
public:
    WebManager();

    // Stores subsystem references (does not start Wi-Fi on calling core; Wi-Fi starts on Core 0).
    bool begin(BoardHw& hw, AudioEngine& audio, SettingsStore& settings, UiManager& ui, OtaManager& ota);

    // Queues a whole-device name sync (BT pseudo-OTA + optional Host reboot for USB re-enumeration) on web_core0.
    void requestDeviceNameApply(const char* name, bool rebootHostForUsb = true);

    // Launches the Core 0 Wi-Fi / Captive DNS / 10 Hz WebSocket telemetry task.
    bool startTask();

    bool isApMode() const;
    bool isStaConnected() const;
    bool isReconnectPending() const { return wifiReconnectReq_.load(std::memory_order_acquire); }

    // Thread-safe status text for the LCD System screen (e.g. "IP: 192.168.1.42", "AP: 192.168.4.1").
    void copyStatusLine(char* buf, size_t len) const;

    // Thread-safe raw IP string (e.g. "192.168.1.42" or "192.168.4.1" or "").
    void copyIpString(char* buf, size_t len) const;

private:
    enum class NetState : uint8_t {
        Idle = 0,
        ConnectingSta,
        ConnectedSta,
        ApPortal,
    };

    static void webTaskTrampoline(void* arg);
    void taskLoop();

    void startStaConnect(uint32_t nowMs);
    void enterApPortal(uint32_t nowMs);
    void enterStaConnected(uint32_t nowMs);
    void updateWifiFsm(uint32_t nowMs);

    bool startHttpServer();
    void stopHttpServer();

    void startCaptiveDns();
    void stopCaptiveDns();
    void pollCaptiveDns();

    void setStatusStrings(const char* statusLine, const char* ipStr);
    void scheduleStateBroadcast();
    void maybeBroadcastState();
    void broadcastTelemetry();

    size_t serializeStateJson(char* outBuf, size_t outSize);
    void   handleWsCommandText(const char* jsonText, bool& sendStateToCaller);

    BoardHw*                  hw_       = nullptr;
    AudioEngine*              audio_    = nullptr;
    SettingsStore*            settings_ = nullptr;
    UiManager*                ui_       = nullptr;
    OtaManager*               ota_      = nullptr;

    mutable StaticSemaphore_t strMutexBuf_{};
    mutable SemaphoreHandle_t strMutex_ = nullptr;
    char                      statusLine_[32] = "IP: WiFi Init";
    char                      ipStr_[20]      = "";

    std::atomic<uint8_t>      netState_{static_cast<uint8_t>(NetState::Idle)};
    uint32_t                  stateStartMs_       = 0;
    uint32_t                  staLostSinceMs_     = 0;
    uint32_t                  lastTelemetryMs_    = 0;
    uint32_t                  lastMetaRefreshMs_  = 0;
    uint32_t                  lastStateBroadcastMs_ = 0;
    uint16_t                  lastBroadcastRev_   = 0;
    uint8_t                   lastMetaKey_        = 0;
    uint32_t                  lastOtaSeq_         = 0;

    std::atomic<bool>         forceStatePush_{false};
    std::atomic<bool>         wifiReconnectReq_{false};
    std::atomic<uint32_t>     wifiReconnectAtMs_{0};
    std::atomic<bool>         btNameSyncReq_{false};
    std::atomic<bool>         btNameRebootHost_{true};
    char                      pendingBtName_[33]  = "";

    int                       dnsSock_            = -1;
};
