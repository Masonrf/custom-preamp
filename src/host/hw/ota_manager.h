#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "bt_ota_protocol.h"

struct httpd_req;
typedef struct httpd_req httpd_req_t;

class AudioEngine;
class BoardHw;

enum class OtaState : uint8_t {
    Idle = 0,
    Busy,
    Success,
    Error,
};

enum class OtaTarget : uint8_t {
    None = 0,
    Host,
    Bt,
    DeviceName,
};

struct OtaStatusSnapshot {
    OtaState  state;
    OtaTarget target;
    uint8_t   progressPct;
    uint32_t  bytesDone;
    uint32_t  bytesTotal;
    uint32_t  seq;
    bool      btSynced;
    bool      rebootPending;
    char      hostVariant[24];
    char      hostVersion[16];
    char      btVersion[16];
    char      btName[bt_ota::kMaxBtNameLen + 1u];
    char      message[96];
};

// Manages dual-chip firmware updates and whole-device name synchronization on Core 0:
//   - ESP32-Host self-OTA via esp_ota_* with header/variant/tag/SHA-256 validation,
//     amplifier RESETn safe-hold, and Core 1 audio pause.
//   - ESP32-BT serial OTA over the BT I2S pins (GPIO 8 trigger -> BT GPIO 14 reboot into
//     early-boot OTA mode; UART1 on Host GPIO 16/18 <-> BT GPIO 25/27 at 921600 baud).
//   - Whole-device name update: pushes new Amplifier Name to ESP32-BT via pseudo-OTA
//     CMD_SET_NAME and optionally reboots ESP32-Host so TinyUSB re-enumerates with the new name.
class OtaManager {
public:
    OtaManager();

    void begin(BoardHw& hw, AudioEngine& audio);

    bool isBusy() const { return busy_.load(std::memory_order_acquire); }
    bool isRebootPending() const { return rebootPending_.load(std::memory_order_acquire); }
    uint32_t statusSeq() const { return statusSeq_.load(std::memory_order_acquire); }

    OtaStatusSnapshot status() const;

    // One-time boot probe: queries live ESP32-BT firmware version via CMD_HELLO and
    // synchronizes BT's NVS name if it differs from Host's saved deviceName. Leaves status Idle.
    bool probeAndSyncBtOnBoot(const char* desiredName);

    // Streams an ESP32-Host firmware .bin from an HTTP POST request into the inactive OTA slot.
    // Schedules a delayed esp_restart() on success (caller sends HTTP response first).
    bool flashHostFromHttp(httpd_req_t* req, char* errOut, size_t errOutSize);

    // Streams an ESP32-BT firmware .bin from an HTTP POST request to ESP32-BT over UART1.
    bool flashBtFromHttp(httpd_req_t* req, char* errOut, size_t errOutSize);

    // Applies a new whole-device Amplifier Name: triggers BT maintenance mode via GPIO 8,
    // updates ESP32-BT's NVS Bluetooth A2DP name over UART1, and optionally schedules a
    // clean Host reboot so USB Audio re-enumerates with the new device name.
    bool applyDeviceName(const char* name,
                         bool scheduleHostReboot = true,
                         char* errOut = nullptr,
                         size_t errOutSize = 0u);

    // Services deferred Host reboot after HTTP/WebSocket notifications have flushed.
    void pollPendingReboot();

private:
    void setStatus(OtaState state,
                   OtaTarget target,
                   uint8_t progressPct,
                   uint32_t bytesDone,
                   uint32_t bytesTotal,
                   const char* msg);

    bool enterBtOtaBus(bt_ota::HelloResp& helloOut,
                       uint32_t helloTimeoutMs,
                       char* errOut,
                       size_t errOutSize);
    void exitBtOtaBus(bool requestReboot);

    bool uartExchange(bt_ota::Cmd cmd,
                      uint16_t seq,
                      const void* reqPayload,
                      uint16_t reqLen,
                      bt_ota::Status& respStatus,
                      void* respPayload,
                      size_t respMaxLen,
                      uint16_t& respLenOut,
                      uint32_t timeoutMs);

    BoardHw*                  hw_    = nullptr;
    AudioEngine*              audio_ = nullptr;

    mutable StaticSemaphore_t opMutexBuf_{};
    mutable SemaphoreHandle_t opMutex_     = nullptr;
    mutable StaticSemaphore_t statusMutexBuf_{};
    mutable SemaphoreHandle_t statusMutex_ = nullptr;

    std::atomic<bool>         busy_{false};
    std::atomic<uint32_t>     statusSeq_{1u};
    std::atomic<bool>         rebootPending_{false};
    std::atomic<uint32_t>     rebootAtMs_{0u};

    OtaStatusSnapshot         snap_{};
    uint16_t                  nextSeq_ = 1u;
};
