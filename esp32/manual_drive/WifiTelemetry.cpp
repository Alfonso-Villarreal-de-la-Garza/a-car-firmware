#include "WifiTelemetry.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <errno.h>
#include <stdarg.h>
#include "GuiAssets.h"
#include "NetworkCredentials.h"

// Keep the socket compatibility macro from replacing WebServer::send().
#ifdef send
#undef send
#endif

namespace WifiTelemetry {
namespace {
class BoundedHttpServer : public WebServer {
 public:
  explicit BoundedHttpServer(int port) : WebServer(port) {}

  void BeginResponse() {
    response_started_ms_ = millis();
    response_started_ = true;
    response_aborted_ = false;
  }

  uint32_t TxTimeouts() const { return tx_timeouts_; }
  uint32_t TxErrors() const { return tx_errors_; }

 protected:
  size_t _currentClientWrite(const char *bytes, size_t length) override {
    return WriteBounded(bytes, length);
  }

  size_t _currentClientWrite_P(PGM_P bytes, size_t length) override {
    // ESP32 flash is memory mapped; the SDK's write_P also uses write().
    return WriteBounded(bytes, length);
  }

 private:
  static constexpr uint32_t kResponseTimeoutMs = 500;
  uint32_t response_started_ms_ = 0;
  uint32_t tx_timeouts_ = 0;
  uint32_t tx_errors_ = 0;
  bool response_started_ = false;
  bool response_aborted_ = false;

  size_t WriteBounded(const char *bytes, size_t length) {
    if (length == 0 || response_aborted_) { return 0; }
    if (!response_started_) { BeginResponse(); }
    size_t written = 0;
    while (written < length) {
      if (millis() - response_started_ms_ >= kResponseTimeoutMs) {
        ++tx_timeouts_;
        response_aborted_ = true;
        break;
      }
      int descriptor = _currentClient.fd();
      if (descriptor < 0) {
        ++tx_errors_;
        response_aborted_ = true;
        break;
      }
      // WiFiClient::write() retries ten one-second waits even when its read
      // timeout is shorter. Use the nonblocking socket API instead, sharing
      // one deadline across the response header and all body writes.
      int result = lwip_send(descriptor, bytes + written, length - written, MSG_DONTWAIT);
      if (result > 0) {
        written += (size_t)result;
        continue;
      }
      if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK ||
                         errno == EINTR || errno == ENOMEM || errno == ENOBUFS)) {
        vTaskDelay(1);
        continue;
      }
      ++tx_errors_;
      response_aborted_ = true;
      break;
    }
    if (response_aborted_) { _currentClient.stop(); }
    return written;
  }
};

struct Snapshot {
  AcTelemetryWheel wheels[4];
  ManualState manual;
  uint32_t session, sequence, received_ms, manual_ms;
  bool have_telemetry, have_manual;
};
Snapshot shared = {};
portMUX_TYPE snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
BoundedHttpServer server(80);
volatile uint8_t network_state = 0;
uint32_t api_requests = 0;
bool early_attempted = false;
bool early_ready = false;

void Headers() {
  server.BeginResponse();
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("X-Content-Type-Options", "nosniff");
  server.sendHeader("Referrer-Policy", "same-origin");
  server.sendHeader("Content-Security-Policy", "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'; base-uri 'self'; form-action 'self'");
}

bool Append(char *destination, size_t capacity, size_t &used, const char *format, ...) {
  if (used >= capacity) { return false; }
  va_list args;
  va_start(args, format);
  int length = vsnprintf(destination + used, capacity - used, format, args);
  va_end(args);
  if (length < 0 || (size_t)length >= capacity - used) { return false; }
  used += (size_t)length;
  return true;
}

bool FormatLines(const Snapshot &snapshot, char lines[3][512]) {
  const char *names[] = {"LF", "RF", "LB", "RB"};
  size_t used = 0;
  if (!Append(lines[0], 512, used, "t=%lu ", (unsigned long)snapshot.wheels[0].time)) { return false; }
  for (unsigned i = 0; i < 4; ++i) {
    const AcTelemetryWheel &wheel = snapshot.wheels[i];
    if (!Append(lines[0], 512, used, "%s%s=%lld A/B=%u/%u err=%lu",
                i == 0 ? "" : " | ", names[i], (long long)wheel.counts,
                (wheel.ab >> 1) & 1, wheel.ab & 1, (unsigned long)wheel.errors)) { return false; }
  }
  const AcTelemetryWheel &first = snapshot.wheels[0];
  used = 0;
  if (!Append(lines[1], 512, used, "control state=%u faults=%lu drivers=%u valid=%u",
              first.state, (unsigned long)first.faults, first.drivers, first.valid)) { return false; }
  const char *control_names[] = {"rpm_milli", "duty_milli", "cpr_milli", "sign"};
  for (unsigned field = 0; field < 4; ++field) {
    if (!Append(lines[1], 512, used, " %s=", control_names[field])) { return false; }
    for (unsigned i = 0; i < 4; ++i) {
      const AcTelemetryWheel &wheel = snapshot.wheels[i];
      long value = field == 0 ? wheel.rpm_milli : field == 1 ? wheel.duty_milli : field == 2 ? (long)wheel.cpr_milli : wheel.sign;
      if (!Append(lines[1], 512, used, "%s%ld", i == 0 ? "" : ",", value)) { return false; }
    }
  }
  used = 0;
  if (!Append(lines[2], 512, used, "pid t=%lu", (unsigned long)first.time)) { return false; }
  const char *pid_names[] = {"ref_milli", "ramp_milli", "kp_bits", "ki_bits", "kd_bits"};
  for (unsigned field = 0; field < 5; ++field) {
    if (!Append(lines[2], 512, used, " %s=", pid_names[field])) { return false; }
    for (unsigned i = 0; i < 4; ++i) {
      const AcTelemetryWheel &wheel = snapshot.wheels[i];
      if (field < 2) {
        long value = field == 0 ? wheel.ref_milli : wheel.ramp_milli;
        if (!Append(lines[2], 512, used, "%s%ld", i == 0 ? "" : ",", value)) { return false; }
      } else {
        unsigned long value = field == 2 ? wheel.kp_bits : field == 3 ? wheel.ki_bits : wheel.kd_bits;
        if (!Append(lines[2], 512, used, "%s%lu", i == 0 ? "" : ",", value)) { return false; }
      }
    }
  }
  return true;
}

void Telemetry() {
  ++api_requests;
  Snapshot snapshot;
  // The control task never waits for HTTP; only this bounded copy is shared.
  portENTER_CRITICAL(&snapshot_mux);
  snapshot = shared;
  portEXIT_CRITICAL(&snapshot_mux);
  Headers();
  uint32_t now = millis();
  if (!snapshot.have_telemetry || !snapshot.have_manual || now - snapshot.manual_ms > 1000) {
    server.send(503, "application/json", "{\"schema\":1,\"error\":\"waiting_for_stm32\"}");
    return;
  }
  char lines[3][512];
  char json[2304];
  if (!FormatLines(snapshot, lines)) {
    server.send(500, "application/json", "{\"error\":\"snapshot_overflow\"}");
    return;
  }
  size_t used = 0;
  const ManualState &manual = snapshot.manual;
  bool success = Append(json, sizeof(json), used,
      "{\"schema\":1,\"session\":%lu,\"sequence\":%lu,\"age_ms\":%lu,\"lines\":[\"%s\",\"%s\",\"%s\"],\"manual\":{\"connected\":%u,\"ble_guard\":%u,\"permission\":%u,\"stm_state\":%lu,\"faults\":%lu,\"valid\":%lu,\"reason\":%lu,\"ack_age\":%lu}}",
      (unsigned long)snapshot.session, (unsigned long)snapshot.sequence,
      (unsigned long)(now - snapshot.received_ms), lines[0], lines[1], lines[2],
      manual.connected, manual.ble_guard, manual.permission, (unsigned long)manual.stm_state,
      (unsigned long)manual.faults, (unsigned long)manual.valid, (unsigned long)manual.reason,
      (unsigned long)(manual.ack_age + now - snapshot.manual_ms));
  if (!success) { server.send(500, "application/json", "{\"error\":\"json_overflow\"}"); return; }
  server.send(200, "application/json", json);
}

void NetworkTask(void *) {
  bool ready = EarlyInitialize() && (WiFi.getStatusBits() & AP_STARTED_BIT) != 0;
  if (!ready) {
    __atomic_store_n(&network_state, 2, __ATOMIC_RELEASE);
    Serial.println("event=wifi_ap_failed");
    vTaskDelete(nullptr);
    return;
  }
  for (const AcarGuiAsset &asset : acar_gui_assets) {
    server.on(asset.path, HTTP_GET, [asset]() {
      Headers();
      server.sendHeader("Content-Encoding", "gzip");
      server.send_P(200, asset.type, (PGM_P)asset.bytes, asset.length);
    });
  }
  server.on("/", HTTP_GET, []() {
    const AcarGuiAsset &asset = acar_gui_assets[0];
    Headers();
    server.sendHeader("Content-Encoding", "gzip");
    server.send_P(200, asset.type, (PGM_P)asset.bytes, asset.length);
  });
  server.on("/api/telemetry", HTTP_GET, Telemetry);
  server.onNotFound([]() { Headers(); server.send(404, "text/plain", "Not found"); });
  server.begin();
  __atomic_store_n(&network_state, 1, __ATOMIC_RELEASE);
  Serial.printf("event=wifi_ap_initialized ssid=A-CAR ip=192.168.4.1 telemetry=read_only heap=%u\n", ESP.getFreeHeap());
  uint32_t last_diagnostic = 0;
  for (;;) {
    server.handleClient();
    uint32_t now = millis();
    if (now - last_diagnostic >= 3000) {
      last_diagnostic = now;
      wifi_config_t config = {};
      wifi_mode_t mode = WIFI_MODE_NULL;
      esp_err_t configured = esp_wifi_get_config(WIFI_IF_AP, &config);
      esp_err_t mode_result = esp_wifi_get_mode(&mode);
      int8_t tx_power = 0;
      esp_err_t power_result = esp_wifi_get_max_tx_power(&tx_power);
      Serial.printf("wifi t=%lu mode=%u mode_result=%d config_result=%d started=%u channel=%u hidden=%u beacon_ms=%u auth=%u tx_power_qdb=%d power_result=%d stations=%u requests=%lu tx_timeouts=%lu tx_errors=%lu heap=%u max_block=%u min_heap=%u stack=%u\n",
                    (unsigned long)now, (unsigned)mode, (int)mode_result, (int)configured,
                    (WiFi.getStatusBits() & AP_STARTED_BIT) != 0,
                    config.ap.channel, config.ap.ssid_hidden, config.ap.beacon_interval,
                    (unsigned)config.ap.authmode, tx_power, (int)power_result, WiFi.softAPgetStationNum(),
                    (unsigned long)api_requests, (unsigned long)server.TxTimeouts(),
                    (unsigned long)server.TxErrors(), ESP.getFreeHeap(),
                    ESP.getMaxAllocHeap(), ESP.getMinFreeHeap(),
                    (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}

bool EarlyInitialize() {
  if (early_attempted) { return early_ready; }
  early_attempted = true;
  WiFi.persistent(false);
  WiFi.useStaticBuffers(true);
  const IPAddress ip(192, 168, 4, 1);
  early_ready = WiFi.mode(WIFI_AP) &&
                WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0)) &&
                WiFi.softAP(ACAR_WIFI_SSID, ACAR_WIFI_PASSWORD, 6, false, 2);
  uint32_t started = millis();
  while (early_ready && (WiFi.getStatusBits() & AP_STARTED_BIT) == 0 && millis() - started < 3000) {
    delay(10);
  }
  early_ready = early_ready && (WiFi.getStatusBits() & AP_STARTED_BIT) != 0;
  return early_ready;
}

bool Begin(uint32_t session) {
  shared.session = session;
  // Arduino control runs on core 1 at priority 1; HTTP stays below it.
  if (xTaskCreatePinnedToCore(NetworkTask, "acar-wifi", 8192, nullptr, 0, nullptr, 1) != pdPASS) { return false; }
  // Startup only: initialize Wi-Fi before Bluepad32 starts discovery.
  uint32_t started = millis();
  while (__atomic_load_n(&network_state, __ATOMIC_ACQUIRE) == 0 && millis() - started < 3000) {
    delay(10);
  }
  return __atomic_load_n(&network_state, __ATOMIC_ACQUIRE) == 1;
}

void Publish(const AcTelemetryWheel wheels[4], uint32_t now) {
  portENTER_CRITICAL(&snapshot_mux);
  memcpy(shared.wheels, wheels, sizeof(shared.wheels));
  shared.received_ms = now;
  shared.have_telemetry = true;
  ++shared.sequence;
  portEXIT_CRITICAL(&snapshot_mux);
}

void Invalidate() {
  portENTER_CRITICAL(&snapshot_mux);
  shared.have_telemetry = false;
  portEXIT_CRITICAL(&snapshot_mux);
}

void UpdateManual(const ManualState &state, uint32_t now) {
  portENTER_CRITICAL(&snapshot_mux);
  shared.manual = state;
  shared.manual_ms = now;
  shared.have_manual = true;
  portEXIT_CRITICAL(&snapshot_mux);
}
}
