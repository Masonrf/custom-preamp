#include "web_dashboard.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include "amplifier_controller.h"
#include "display_controller.h"
#include "volume_controller.h"
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include "audio_config.h"

namespace {

constexpr char WIFI_PREFERENCES_NAMESPACE[] = "preamp_wifi";
constexpr char WIFI_SSID_KEY[] = "ssid";
constexpr char WIFI_PASSWORD_KEY[] = "password";
constexpr char BACKLIGHT_BRIGHTNESS_KEY[] = "brightness";
constexpr uint8_t DEFAULT_BACKLIGHT_BRIGHTNESS = 128;
constexpr char ACCESS_POINT_SSID[] = "Preamp-Setup";
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
constexpr uint32_t CPU_SAMPLE_INTERVAL_US = 500000;
constexpr char ACCESS_POINT_PASSWORD_CHARS[] =
    "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnopqrstuvwxyz23456789";

Preferences wifi_preferences;
WebServer dashboard_server(80);

bool isValidWifiPassword(const String &password) {
  if (password.length() >= 8 && password.length() <= 63) {
    return true;
  }
  if (password.length() != 64) {
    return false;
  }
  for (size_t i = 0; i < password.length(); ++i) {
    if (!isxdigit(static_cast<unsigned char>(password[i]))) {
      return false;
    }
  }
  return true;
}

float toDbfs(float ratio) {
  if (ratio <= 0.0f) {
    return -120.0f;
  }
  return fmaxf(-120.0f, 20.0f * log10f(fminf(1.0f, ratio)));
}

const char DASHBOARD_PAGE[] PROGMEM = R"PAGE(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta name="color-scheme" content="dark">
  <title>Preamp monitor</title>
  <style>
    :root { color-scheme: dark; font: 16px system-ui, sans-serif; background: #10151c; color: #e8edf2; }
    body { max-width: 860px; margin: 0 auto; padding: 24px 16px 48px; }
    h1 { margin: 0 0 6px; font-size: 1.65rem; }
    h2 { margin: 0 0 16px; font-size: 1.1rem; }
    .subtle, .status { color: #a7b3c2; }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 14px; margin-top: 20px; }
    .card { background: #1a222d; border: 1px solid #2b3745; border-radius: 12px; padding: 18px; }
    .stat { display: flex; justify-content: space-between; gap: 12px; margin: 10px 0; }
    .meter { margin: 14px 0; }
    .meter-label { display: flex; justify-content: space-between; margin-bottom: 5px; font-size: .9rem; }
    .track { height: 12px; background: #303b48; border-radius: 8px; overflow: hidden; }
    .fill { height: 100%; width: 0; background: linear-gradient(90deg, #35c985, #e8c547 78%, #ef625d); transition: width .15s linear; }
    .wide { grid-column: 1 / -1; }
    .ok { color: #35c985; }
    .alert { color: #ff746e; }
    label { display: block; margin: 12px 0 5px; color: #c4cfda; }
    input { box-sizing: border-box; width: 100%; padding: 10px; color: #e8edf2; background: #10151c; border: 1px solid #465465; border-radius: 6px; }
    input[type="range"] { padding: 0; accent-color: #35c985; }
    button { margin-top: 14px; border: 0; border-radius: 6px; padding: 10px 14px; color: #08130e; background: #35c985; font-weight: 700; }
    .hidden { display: none; }
    #connection { margin-top: 8px; font-size: .9rem; }
  </style>
</head>
<body>
  <h1>Preamp monitor</h1>
  <div id="connection" class="status">Connecting to device...</div>
  <div class="grid">
    <section class="card">
      <h2>ESP32-S3 resources</h2>
      <div class="stat"><span>CPU usage</span><strong id="cpu">--</strong></div>
      <div class="meter"><div class="meter-label"><span>Heap used</span><span id="heapText">--</span></div><div class="track"><div id="heapBar" class="fill"></div></div></div>
      <div class="stat"><span>Minimum free heap</span><strong id="heapMin">--</strong></div>
      <div class="stat"><span>PSRAM free</span><strong id="psram">--</strong></div>
    </section>
    <section class="card wide">
      <h2>Amplifier status</h2>
      <div class="stat"><span>FAULTn</span><strong id="ampFault">--</strong></div>
      <div class="stat"><span>CLIP_OTWn</span><strong id="ampClipOtw">--</strong></div>
      <div class="stat"><span>RESETn</span><strong id="ampReset">--</strong></div>
      <button id="ampResetButton" type="button">Reset amplifier</button>
      <div id="ampResetMessage" class="status"></div>
    </section>
    <section class="card">
      <h2>Bluetooth input</h2>
      <div class="meter"><div class="meter-label"><span>Left</span><span id="btL">--</span></div><div class="track"><div id="btBarL" class="fill"></div></div></div>
      <div class="meter"><div class="meter-label"><span>Right</span><span id="btR">--</span></div><div class="track"><div id="btBarR" class="fill"></div></div></div>
    </section>
    <section class="card">
      <h2>Codec input</h2>
      <div class="meter"><div class="meter-label"><span>Left</span><span id="codecInL">--</span></div><div class="track"><div id="codecInBarL" class="fill"></div></div></div>
      <div class="meter"><div class="meter-label"><span>Right</span><span id="codecInR">--</span></div><div class="track"><div id="codecInBarR" class="fill"></div></div></div>
    </section>
    <section class="card">
      <h2>USB input</h2>
      <div class="meter"><div class="meter-label"><span>Left</span><span id="usbInL">--</span></div><div class="track"><div id="usbInBarL" class="fill"></div></div></div>
      <div class="meter"><div class="meter-label"><span>Right</span><span id="usbInR">--</span></div><div class="track"><div id="usbInBarR" class="fill"></div></div></div>
    </section>
    <section class="card">
      <h2>Codec output</h2>
      <div class="meter"><div class="meter-label"><span>Left</span><span id="codecOutL">--</span></div><div class="track"><div id="codecOutBarL" class="fill"></div></div></div>
      <div class="meter"><div class="meter-label"><span>Right</span><span id="codecOutR">--</span></div><div class="track"><div id="codecOutBarR" class="fill"></div></div></div>
    </section>
    <section class="card">
      <h2>Display</h2>
      <label for="backlightBrightness">Backlight brightness <span id="backlightValue">50%</span></label>
      <input id="backlightBrightness" type="range" min="0" max="255" value="128">
      <div id="backlightMessage" class="status"></div>
    </section>
    <section class="card">
      <h2>Audio output</h2>
      <div class="stat"><span>Volume</span><strong id="volumeValue">100%</strong></div>
      <input id="volumeControl" type="range" min="0" max="100" value="100" aria-label="Volume">
      <div class="stat"><span>Mute</span><strong id="muteStatus">Unmuted</strong></div>
      <button id="muteButton" type="button">Mute</button>
      <div id="volumeMessage" class="status"></div>
    </section>
    <section id="wifiCard" class="card wide hidden">
      <h2>Connect to Wi-Fi</h2>
      <p class="subtle">Enter the Wi-Fi network details here; the setup access point remains available while the S3 connects. The setup access-point password is printed to the serial monitor.</p>
      <form id="wifiForm">
        <label for="ssid">Network name (SSID)</label>
        <input id="ssid" name="ssid" maxlength="32" autocomplete="off" required>
        <label for="password">Wi-Fi password</label>
        <input id="password" name="password" type="password" minlength="8" maxlength="64" autocomplete="new-password" required>
        <button type="submit">Save and connect</button>
      </form>
      <div id="wifiMessage" class="status"></div>
    </section>
  </div>
  <script>
    const bytes = n => `${(n / 1024).toFixed(1)} KB`;
    const showMeter = (labelId, barId, peakDbfs, averageDbfs) => {
      const formatDbfs = value => value <= -120 ? '-inf' : value.toFixed(1);
      document.getElementById(labelId).textContent = `Peak ${formatDbfs(peakDbfs)} · Avg abs ${formatDbfs(averageDbfs)} dBFS`;
      document.getElementById(barId).style.width = `${Math.max(0, Math.min(100, (peakDbfs + 60) * (100 / 60)))}%`;
    };
    async function refresh() {
      if (document.hidden) return;
      try {
        const response = await fetch('/metrics', {cache: 'no-store'});
        if (!response.ok) throw new Error('Metrics request failed');
        const m = await response.json();
        document.getElementById('connection').textContent = `Connected · ${m.wifi_state} · ${m.ip}`;
        document.getElementById('cpu').textContent = `${m.cpu_percent.toFixed(1)}%`;
        document.getElementById('heapText').textContent = `${bytes(m.heap_free_bytes)} free / ${bytes(m.heap_total_bytes)}`;
        document.getElementById('heapMin').textContent = bytes(m.heap_min_free_bytes);
        document.getElementById('heapBar').style.width = `${m.heap_used_percent.toFixed(1)}%`;
        document.getElementById('psram').textContent = m.psram_total_bytes ? `${bytes(m.psram_free_bytes)} / ${bytes(m.psram_total_bytes)}` : 'Not available';
        showMeter('btL', 'btBarL', m.bt_peak_dbfs[0], m.bt_average_dbfs[0]); showMeter('btR', 'btBarR', m.bt_peak_dbfs[1], m.bt_average_dbfs[1]);
        showMeter('codecInL', 'codecInBarL', m.codec_input_peak_dbfs[0], m.codec_input_average_dbfs[0]); showMeter('codecInR', 'codecInBarR', m.codec_input_peak_dbfs[1], m.codec_input_average_dbfs[1]);
        showMeter('usbInL', 'usbInBarL', m.usb_input_peak_dbfs[0], m.usb_input_average_dbfs[0]); showMeter('usbInR', 'usbInBarR', m.usb_input_peak_dbfs[1], m.usb_input_average_dbfs[1]);
        showMeter('codecOutL', 'codecOutBarL', m.codec_output_peak_dbfs[0], m.codec_output_average_dbfs[0]); showMeter('codecOutR', 'codecOutBarR', m.codec_output_peak_dbfs[1], m.codec_output_average_dbfs[1]);
        const backlight = document.getElementById('backlightBrightness');
        if (document.activeElement !== backlight) {
          backlight.value = m.backlight_brightness;
          document.getElementById('backlightValue').textContent = `${Math.round(m.backlight_brightness * 100 / 255)}%`;
        }
        const volume = document.getElementById('volumeControl');
        if (document.activeElement !== volume) {
          volume.value = m.volume_percent;
          document.getElementById('volumeValue').textContent = `${m.volume_percent}%`;
        }
        document.getElementById('muteStatus').textContent = m.muted ? 'Muted' : 'Unmuted';
        document.getElementById('muteStatus').className = m.muted ? 'alert' : 'ok';
        document.getElementById('muteButton').textContent = m.muted ? 'Unmute' : 'Mute';
        const fault = document.getElementById('ampFault');
        fault.textContent = m.amp_fault ? 'FAULT — reset required' : 'Normal';
        fault.className = m.amp_fault ? 'alert' : 'ok';
        const clipOtw = document.getElementById('ampClipOtw');
        clipOtw.textContent = m.amp_clip_otw ? 'Clipping / overtemperature' : 'Normal';
        clipOtw.className = m.amp_clip_otw ? 'alert' : 'ok';
        const reset = document.getElementById('ampReset');
        reset.textContent = m.amp_reset_active ? 'Asserted (resetting)' : 'Released';
        reset.className = m.amp_reset_active ? 'alert' : 'ok';
        document.getElementById('ampResetButton').disabled = m.amp_reset_active;
        document.getElementById('wifiCard').classList.toggle('hidden', !m.access_point_active);
      } catch (error) {
        document.getElementById('connection').textContent = 'Device connection lost; retrying...';
      }
    }
    document.getElementById('wifiForm').addEventListener('submit', async event => {
      event.preventDefault();
      const message = document.getElementById('wifiMessage');
      message.textContent = 'Saving network details...';
      try {
        const response = await fetch('/wifi', {method: 'POST', body: new URLSearchParams(new FormData(event.target))});
        message.textContent = await response.text();
        if (!response.ok) throw new Error('Could not save Wi-Fi settings');
        event.target.reset();
      } catch (error) {
        message.textContent = error.message;
      }
    });
    document.getElementById('ampResetButton').addEventListener('click', async () => {
      if (!window.confirm('Reset the amplifier now?')) return;
      const message = document.getElementById('ampResetMessage');
      try {
        const response = await fetch('/amplifier/reset', {method: 'POST'});
        message.textContent = await response.text();
        if (!response.ok) throw new Error(message.textContent);
      } catch (error) {
        message.textContent = error.message;
      }
    });
    document.getElementById('backlightBrightness').addEventListener('input', event => {
      document.getElementById('backlightValue').textContent = `${Math.round(event.target.value * 100 / 255)}%`;
    });
    document.getElementById('backlightBrightness').addEventListener('change', async event => {
      const message = document.getElementById('backlightMessage');
      message.textContent = 'Saving brightness...';
      try {
        const response = await fetch('/display/brightness', {
          method: 'POST',
          body: new URLSearchParams({brightness: event.target.value})
        });
        message.textContent = await response.text();
        if (!response.ok) throw new Error(message.textContent);
      } catch (error) {
        message.textContent = error.message;
      }
    });
    document.getElementById('volumeControl').addEventListener('input', event => {
      document.getElementById('volumeValue').textContent = `${event.target.value}%`;
    });
    document.getElementById('volumeControl').addEventListener('change', async event => {
      const message = document.getElementById('volumeMessage');
      try {
        const response = await fetch('/audio/volume', {
          method: 'POST',
          body: new URLSearchParams({volume: event.target.value})
        });
        message.textContent = await response.text();
        if (!response.ok) throw new Error(message.textContent);
      } catch (error) {
        message.textContent = error.message;
      }
    });
    document.getElementById('muteButton').addEventListener('click', async () => {
      const message = document.getElementById('volumeMessage');
      const muted = document.getElementById('muteStatus').textContent !== 'Muted';
      try {
        const response = await fetch('/audio/mute', {
          method: 'POST',
          body: new URLSearchParams({muted: muted ? '1' : '0'})
        });
        message.textContent = await response.text();
        if (!response.ok) throw new Error(message.textContent);
      } catch (error) {
        message.textContent = error.message;
      }
    });
    refresh();
    setInterval(refresh, 500);
  </script>
</body>
</html>
)PAGE";

}  // namespace

bool WebDashboard::StereoVolumeMeter::begin() {
  return meter.begin(AudioInfo(audio_config::I2S_SAMPLE_RATE,
                               audio_config::I2S_CHANNELS, 32));
}

void WebDashboard::StereoVolumeMeter::record(const int32_t *samples,
                                             size_t count) {
  count -= count % audio_config::I2S_CHANNELS;
  if (count == 0) {
    return;
  }

  const size_t byte_count = count * sizeof(samples[0]);
  if (meter.write(reinterpret_cast<const uint8_t *>(samples), byte_count) !=
      byte_count) {
    return;
  }

  const size_t frames = count / audio_config::I2S_CHANNELS;
  for (size_t channel = 0; channel < audio_config::I2S_CHANNELS; ++channel) {
    peak_ratios[channel] =
        fmaxf(peak_ratios[channel], meter.volumeRatio(channel));
    average_ratio_sums[channel] +=
        meter.volumeAvg(channel) / 2147483647.0f * frames;
    sample_counts[channel] += frames;
  }
}

void WebDashboard::StereoVolumeMeter::snapshot(float peak_dbfs[2],
                                               float average_dbfs[2]) {
  for (size_t channel = 0; channel < audio_config::I2S_CHANNELS; ++channel) {
    peak_dbfs[channel] = toDbfs(peak_ratios[channel]);
    const float average_ratio =
        sample_counts[channel] == 0
            ? 0.0f
            : average_ratio_sums[channel] / sample_counts[channel];
    average_dbfs[channel] = toDbfs(average_ratio);
    peak_ratios[channel] = 0.0f;
    average_ratio_sums[channel] = 0.0f;
    sample_counts[channel] = 0;
  }
}

void WebDashboard::recordBluetoothInput(const int32_t *samples, size_t count) {
  bluetooth_input_meter.record(samples, count);
}

void WebDashboard::recordCodecInput(const int32_t *samples, size_t count) {
  codec_input_meter.record(samples, count);
}

void WebDashboard::recordUsbInput(const int32_t *samples, size_t count) {
  usb_input_meter.record(samples, count);
}

void WebDashboard::recordCodecOutput(const int32_t *samples, size_t count) {
  codec_output_meter.record(samples, count);
}

void WebDashboard::begin(AmplifierController &amplifier,
                         DisplayController &display,
                         VolumeController &volume) {
  amplifier_controller = &amplifier;
  display_controller = &display;
  volume_controller = &volume;
  if (!bluetooth_input_meter.begin() || !codec_input_meter.begin() ||
      !usb_input_meter.begin() || !codec_output_meter.begin()) {
    Serial.println("Failed to initialize audio level meters");
  }

  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  configureRoutes();

  preferences_available = wifi_preferences.begin(
      WIFI_PREFERENCES_NAMESPACE, false);
  if (preferences_available) {
    backlight_brightness = wifi_preferences.getUChar(
        BACKLIGHT_BRIGHTNESS_KEY, DEFAULT_BACKLIGHT_BRIGHTNESS);
  }
  if (!display_controller->setBacklightBrightness(backlight_brightness)) {
    Serial.println("Failed to set TFT backlight brightness");
  }
  if (!preferences_available) {
    Serial.println("Unable to open Wi-Fi credential storage");
    startAccessPoint();
    return;
  }

  const String ssid = wifi_preferences.getString(WIFI_SSID_KEY, "");
  const String password = wifi_preferences.getString(WIFI_PASSWORD_KEY, "");
  if (ssid.isEmpty()) {
    startAccessPoint();
    return;
  }

  beginStationConnection(ssid, password, false);
}

void WebDashboard::loop() {
  serviceNetwork();
  updateCpuUsage();
  if (server_started) {
    dashboard_server.handleClient();
  }
}

void WebDashboard::configureRoutes() {
  if (routes_configured) {
    return;
  }

  dashboard_server.on("/", HTTP_GET, []() {
    dashboard_server.send_P(200, "text/html", DASHBOARD_PAGE);
  });
  dashboard_server.on("/metrics", HTTP_GET,
                      [this]() { handleMetrics(); });
  dashboard_server.on("/wifi", HTTP_POST,
                      [this]() { handleSaveWifi(); });
  dashboard_server.on("/display/brightness", HTTP_POST,
                      [this]() { handleBacklightBrightness(); });
  dashboard_server.on("/audio/volume", HTTP_POST,
                      [this]() { handleVolume(); });
  dashboard_server.on("/audio/mute", HTTP_POST,
                      [this]() { handleMute(); });
  dashboard_server.on("/amplifier/reset", HTTP_POST,
                      [this]() { handleAmplifierReset(); });
  dashboard_server.onNotFound([]() {
    dashboard_server.send(404, "text/plain", "Not found");
  });
  routes_configured = true;
}

void WebDashboard::startAccessPoint() {
  const char *password_characters = ACCESS_POINT_PASSWORD_CHARS;
  constexpr size_t PASSWORD_LENGTH = 12;
  char password[PASSWORD_LENGTH + 1];
  for (size_t i = 0; i < PASSWORD_LENGTH; ++i) {
    password[i] =
        password_characters[esp_random() %
                            (sizeof(ACCESS_POINT_PASSWORD_CHARS) - 1)];
  }
  password[PASSWORD_LENGTH] = '\0';

  WiFi.mode(WIFI_AP);
  access_point_active =
      WiFi.softAP(ACCESS_POINT_SSID, password, 1, false, 4);
  if (!access_point_active) {
    Serial.println("Failed to start Wi-Fi setup access point");
    return;
  }

  network_state = NetworkState::ACCESS_POINT;
  if (display_controller == nullptr ||
      !display_controller->showAccessPointCredentials(
          String(ACCESS_POINT_SSID), String(password),
          WiFi.softAPIP().toString())) {
    Serial.println("Failed to show setup Wi-Fi credentials on display");
  }
  Serial.printf("Dashboard URL: http://%s/\n",
                WiFi.softAPIP().toString().c_str());
  startServer();
}

void WebDashboard::startServer() {
  if (server_started) {
    return;
  }
  dashboard_server.begin();
  server_started = true;
}

void WebDashboard::beginStationConnection(const String &ssid,
                                          const String &password,
                                          bool fromAccessPoint) {
  WiFi.mode(fromAccessPoint ? WIFI_AP_STA : WIFI_STA);
  WiFi.begin(ssid.c_str(), password.c_str());
  network_state = fromAccessPoint
                      ? NetworkState::CONNECTING_FROM_ACCESS_POINT
                      : NetworkState::CONNECTING_TO_SAVED_NETWORK;
  connection_started_ms = millis();
  Serial.printf("Connecting to saved Wi-Fi network: %s\n", ssid.c_str());
}

void WebDashboard::serviceNetwork() {
  if (network_state == NetworkState::CONNECTING_TO_SAVED_NETWORK ||
      network_state == NetworkState::CONNECTING_FROM_ACCESS_POINT) {
    if (WiFi.status() == WL_CONNECTED) {
      const bool was_access_point = access_point_active;
      if (was_access_point) {
        WiFi.softAPdisconnect(false);
        access_point_active = false;
        WiFi.mode(WIFI_STA);
        if (display_controller != nullptr) {
          display_controller->showOutputMeter();
        }
      }
      network_state = NetworkState::STATION;
      Serial.printf("Dashboard URL: http://%s/\n",
                    WiFi.localIP().toString().c_str());
      startServer();
    } else if (millis() - connection_started_ms >=
               WIFI_CONNECT_TIMEOUT_MS) {
      if (network_state == NetworkState::CONNECTING_TO_SAVED_NETWORK) {
        startAccessPoint();
      } else {
        WiFi.disconnect(false, false);
        WiFi.mode(WIFI_AP);
        network_state = NetworkState::ACCESS_POINT;
        Serial.println("Wi-Fi connection failed; setup access point remains active");
      }
    }
  }
}

void WebDashboard::handleMetrics() {
  float bt_peak_dbfs[2];
  float bt_average_dbfs[2];
  float codec_input_peak_dbfs[2];
  float codec_input_average_dbfs[2];
  float usb_input_peak_dbfs[2];
  float usb_input_average_dbfs[2];
  float codec_output_peak_dbfs[2];
  float codec_output_average_dbfs[2];
  bluetooth_input_meter.snapshot(bt_peak_dbfs, bt_average_dbfs);
  codec_input_meter.snapshot(codec_input_peak_dbfs, codec_input_average_dbfs);
  usb_input_meter.snapshot(usb_input_peak_dbfs, usb_input_average_dbfs);
  codec_output_meter.snapshot(codec_output_peak_dbfs,
                              codec_output_average_dbfs);

  const uint32_t heap_total = ESP.getHeapSize();
  const uint32_t heap_free = ESP.getFreeHeap();
  const uint32_t heap_min_free = ESP.getMinFreeHeap();
  const uint32_t psram_total = ESP.getPsramSize();
  const uint32_t psram_free = ESP.getFreePsram();
  const float heap_used_percent =
      heap_total == 0
          ? 0.0f
          : 100.0f * (heap_total - heap_free) / heap_total;
  const char *state =
      network_state == NetworkState::STATION
          ? "Wi-Fi station"
          : network_state == NetworkState::CONNECTING_TO_SAVED_NETWORK
                ? "connecting to saved Wi-Fi"
                : network_state == NetworkState::CONNECTING_FROM_ACCESS_POINT
                      ? "connecting; setup AP active"
                      : "setup access point";
  const String ip = network_state == NetworkState::STATION
                        ? WiFi.localIP().toString()
                        : WiFi.softAPIP().toString();
  const bool amplifier_faulted =
      amplifier_controller != nullptr && amplifier_controller->faulted();
  const bool amplifier_clip_otw =
      amplifier_controller != nullptr &&
      amplifier_controller->clippingOrOvertemperature();
  const bool amplifier_reset_active =
      amplifier_controller != nullptr && amplifier_controller->resetActive();

  char payload[1024];
  snprintf(
      payload, sizeof(payload),
      "{\"cpu_percent\":%.2f,\"heap_total_bytes\":%lu,"
      "\"heap_free_bytes\":%lu,\"heap_min_free_bytes\":%lu,"
      "\"heap_used_percent\":%.2f,\"psram_total_bytes\":%lu,"
      "\"psram_free_bytes\":%lu,\"wifi_state\":\"%s\",\"ip\":\"%s\","
      "\"access_point_active\":%s,\"bt_peak_dbfs\":[%.2f,%.2f],"
      "\"bt_average_dbfs\":[%.2f,%.2f],"
      "\"codec_input_peak_dbfs\":[%.2f,%.2f],"
      "\"codec_input_average_dbfs\":[%.2f,%.2f],"
      "\"usb_input_peak_dbfs\":[%.2f,%.2f],"
      "\"usb_input_average_dbfs\":[%.2f,%.2f],"
      "\"codec_output_peak_dbfs\":[%.2f,%.2f],"
      "\"codec_output_average_dbfs\":[%.2f,%.2f],"
      "\"backlight_brightness\":%u,"
      "\"volume_percent\":%u,\"muted\":%s,"
      "\"amp_fault\":%s,\"amp_clip_otw\":%s,"
      "\"amp_reset_active\":%s}",
      cpu_usage_percent, static_cast<unsigned long>(heap_total),
      static_cast<unsigned long>(heap_free),
      static_cast<unsigned long>(heap_min_free), heap_used_percent,
      static_cast<unsigned long>(psram_total),
      static_cast<unsigned long>(psram_free), state, ip.c_str(),
      access_point_active ? "true" : "false", bt_peak_dbfs[0],
      bt_peak_dbfs[1], bt_average_dbfs[0], bt_average_dbfs[1],
      codec_input_peak_dbfs[0], codec_input_peak_dbfs[1],
      codec_input_average_dbfs[0], codec_input_average_dbfs[1],
      usb_input_peak_dbfs[0], usb_input_peak_dbfs[1],
      usb_input_average_dbfs[0], usb_input_average_dbfs[1],
      codec_output_peak_dbfs[0], codec_output_peak_dbfs[1],
      codec_output_average_dbfs[0], codec_output_average_dbfs[1],
      static_cast<unsigned int>(backlight_brightness),
      static_cast<unsigned int>(volume_controller != nullptr
                                    ? volume_controller->volumePercent()
                                    : 100),
      volume_controller != nullptr && volume_controller->muted() ? "true"
                                                                  : "false",
      amplifier_faulted ? "true" : "false",
      amplifier_clip_otw ? "true" : "false",
      amplifier_reset_active ? "true" : "false");

  dashboard_server.sendHeader("Cache-Control", "no-store");
  dashboard_server.send(200, "application/json", payload);
}

void WebDashboard::handleSaveWifi() {
  if (!access_point_active ||
      dashboard_server.client().localIP() != WiFi.softAPIP()) {
    dashboard_server.send(403, "text/plain",
                          "Wi-Fi settings can only be changed through the setup access point.");
    return;
  }
  if (!preferences_available) {
    dashboard_server.send(500, "text/plain",
                          "Wi-Fi credential storage is unavailable.");
    return;
  }

  const String ssid = dashboard_server.arg("ssid");
  const String password = dashboard_server.arg("password");
  if (ssid.isEmpty() || ssid.length() > 32 ||
      !isValidWifiPassword(password)) {
    dashboard_server.send(
        400, "text/plain",
        "Enter a network name (up to 32 characters) and a valid Wi-Fi password (8-63 characters or 64 hexadecimal characters).");
    return;
  }

  if (wifi_preferences.putString(WIFI_SSID_KEY, ssid) == 0 ||
      wifi_preferences.putString(WIFI_PASSWORD_KEY, password) == 0) {
    dashboard_server.send(500, "text/plain",
                          "Could not save Wi-Fi credentials to NVS.");
    return;
  }

  dashboard_server.send(
      202, "text/plain",
      "Credentials saved. The S3 is trying to connect; the setup access point stays available if it fails.");
  beginStationConnection(ssid, password, true);
}

void WebDashboard::handleBacklightBrightness() {
  if (display_controller == nullptr) {
    dashboard_server.send(503, "text/plain",
                          "Display controller is unavailable.");
    return;
  }

  const String value = dashboard_server.arg("brightness");
  if (value.isEmpty() || value.length() > 3) {
    dashboard_server.send(400, "text/plain",
                          "Brightness must be an integer from 0 to 255.");
    return;
  }
  for (size_t i = 0; i < value.length(); ++i) {
    if (!isdigit(static_cast<unsigned char>(value[i]))) {
      dashboard_server.send(400, "text/plain",
                            "Brightness must be an integer from 0 to 255.");
      return;
    }
  }
  const long parsed_brightness = value.toInt();
  if (parsed_brightness < 0 || parsed_brightness > 255) {
    dashboard_server.send(400, "text/plain",
                          "Brightness must be an integer from 0 to 255.");
    return;
  }

  const uint8_t brightness = static_cast<uint8_t>(parsed_brightness);
  if (!display_controller->setBacklightBrightness(brightness)) {
    dashboard_server.send(500, "text/plain",
                          "Could not set TFT backlight brightness.");
    return;
  }
  backlight_brightness = brightness;

  if (!preferences_available) {
    dashboard_server.send(
        503, "text/plain",
        "Brightness changed, but settings storage is unavailable; the value will not persist after restart.");
    return;
  }
  if (wifi_preferences.putUChar(BACKLIGHT_BRIGHTNESS_KEY, brightness) !=
      sizeof(brightness)) {
    dashboard_server.send(
        500, "text/plain",
        "Brightness changed, but could not save the setting to NVS.");
    return;
  }

  dashboard_server.send(200, "text/plain", "Brightness saved.");
}

void WebDashboard::handleVolume() {
  if (volume_controller == nullptr) {
    dashboard_server.send(503, "text/plain",
                          "Volume controller is unavailable.");
    return;
  }

  const String value = dashboard_server.arg("volume");
  if (value.isEmpty() || value.length() > 3) {
    dashboard_server.send(400, "text/plain",
                          "Volume must be an integer from 0 to 100.");
    return;
  }
  for (size_t i = 0; i < value.length(); ++i) {
    if (!isdigit(static_cast<unsigned char>(value[i]))) {
      dashboard_server.send(400, "text/plain",
                            "Volume must be an integer from 0 to 100.");
      return;
    }
  }
  const long parsed_volume = value.toInt();
  if (parsed_volume < 0 || parsed_volume > 100) {
    dashboard_server.send(400, "text/plain",
                          "Volume must be an integer from 0 to 100.");
    return;
  }

  if (!volume_controller->setVolumePercent(
          static_cast<uint8_t>(parsed_volume))) {
    dashboard_server.send(500, "text/plain", "Could not set audio volume.");
    return;
  }
  dashboard_server.send(200, "text/plain", "Volume updated.");
}

void WebDashboard::handleMute() {
  if (volume_controller == nullptr) {
    dashboard_server.send(503, "text/plain",
                          "Volume controller is unavailable.");
    return;
  }

  const String value = dashboard_server.arg("muted");
  if (value != "0" && value != "1") {
    dashboard_server.send(400, "text/plain",
                          "Mute state must be 0 or 1.");
    return;
  }
  if (!volume_controller->setMuted(value == "1")) {
    dashboard_server.send(500, "text/plain", "Could not set mute state.");
    return;
  }
  dashboard_server.send(200, "text/plain",
                        value == "1" ? "Audio muted." : "Audio unmuted.");
}

void WebDashboard::handleAmplifierReset() {
  if (amplifier_controller == nullptr) {
    dashboard_server.send(503, "text/plain",
                          "Amplifier controller is unavailable.");
    return;
  }
  if (amplifier_controller->resetActive()) {
    dashboard_server.send(409, "text/plain",
                          "Amplifier reset is already in progress.");
    return;
  }
  dashboard_server.send(202, "text/plain",
                        "Amplifier reset pulse started; RESETn will release after 100 ms.");
  if (!amplifier_controller->requestReset()) {
    Serial.println("Failed to start amplifier reset pulse");
  }
}

void WebDashboard::updateCpuUsage() {
  const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
  const uint32_t idle_runtime[2] = {
      static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(0)),
      static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(1))};

  if (previous_cpu_sample_us == 0) {
    previous_cpu_sample_us = now_us;
    previous_idle_runtime[0] = idle_runtime[0];
    previous_idle_runtime[1] = idle_runtime[1];
    return;
  }

  const uint64_t elapsed_us = now_us - previous_cpu_sample_us;
  if (elapsed_us < CPU_SAMPLE_INTERVAL_US) {
    return;
  }

  const uint32_t idle_delta_0 = idle_runtime[0] - previous_idle_runtime[0];
  const uint32_t idle_delta_1 = idle_runtime[1] - previous_idle_runtime[1];
  const float idle_percent =
      100.0f * (static_cast<float>(idle_delta_0) + idle_delta_1) /
      (2.0f * static_cast<float>(elapsed_us));
  cpu_usage_percent = fmaxf(0.0f, fminf(100.0f, 100.0f - idle_percent));
  previous_cpu_sample_us = now_us;
  previous_idle_runtime[0] = idle_runtime[0];
  previous_idle_runtime[1] = idle_runtime[1];
}
