#include "WifiTelemetry.h"
#include "TelemetryLinesJson.h"
#include "SnapshotReadClock.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <errno.h>
#include <stdarg.h>
#include "GuiAssets.h"
#include "NetworkCredentials.h"
#include "NetworkPolicy.h"
#ifndef ACAR_WIFI_STA_SSID
#define ACAR_WIFI_STA_SSID ""
#endif
#ifndef ACAR_WIFI_STA_PASSWORD
#define ACAR_WIFI_STA_PASSWORD ""
#endif
#ifndef ACAR_WIFI_STA_TIMEOUT_MS
#define ACAR_WIFI_STA_TIMEOUT_MS 8000
#endif
#ifndef ACAR_WIFI_AP_CHANNEL
#define ACAR_WIFI_AP_CHANNEL 6
#endif
namespace WifiTelemetry {
namespace {
struct Snapshot {
  AcTelemetryWheel wheels[4];
  ManualState manual;
  AcDiagnostic diagnostic;
  NavigationCaptureSnapshot navigation;
  ImuSnapshotRecord imu;
  uint32_t session, sequence, received_ms, manual_ms, diagnostic_ms;
  uint32_t navigation_ms;
  bool have_telemetry, have_manual, have_diagnostic;
};
struct Connection {
  int fd = -1;
  AcarNetwork::Deadline receive, transmit;
};
Snapshot shared = {};
portMUX_TYPE snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
Connection connections[AcarNetwork::kMaxConnections];
AcarNetwork::WebSocketClients ws_clients;
AcarNetwork::LatestOnlyWork publish_work;
httpd_handle_t server = nullptr;
volatile uint8_t network_state = 0;
uint32_t api_requests = 0, tx_timeouts = 0, rx_timeouts = 0, tx_errors = 0;
uint32_t nodelay_set = 0, socket_config_errors = 0;
int32_t last_tx_errno = 0;
uint32_t last_tx_requested_length = 0, last_tx_bytes_written = 0;
uint32_t ws_accepts = 0, ws_rejects = 0, ws_sends = 0, ws_send_errors = 0;
uint32_t last_source_age_ms = UINT32_MAX;
uint32_t last_wifi_event = 0, wifi_event_ms = 0, wifi_disconnect_reason = 0;
uint32_t publisher_stack_hwm_bytes = 0;
#if defined(CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE) && CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE
static constexpr unsigned kSoftwareCoexistence = 1;
#else
static constexpr unsigned kSoftwareCoexistence = 0;
#endif
bool early_attempted = false, early_ready = false, station_profile = false;
// Accessed only by the HTTP task; queued jobs contain no payload copies.
// Existing bounded schema <=1919 bytes. Navigation adds at most nine bounded
// CRC wire strings plus JSON keys/quotes; retain room for the NUL terminator.
static constexpr size_t kNavigationJsonBound =
    (ACAR_NAV_CAPTURE_HISTORY + 1U) * AC_NAVIGATION_FRAME_BYTES + 128U;
static constexpr size_t kImuJsonBound = AC_IMU_FRAME_BYTES + 64U;
static_assert(1919U + kNavigationJsonBound + kImuJsonBound < 4096U,
              "navigation and IMU JSON must fit fixed server buffer");
char json_buffer[4096];
// httpd_resp_set_hdr retains the pointer until the response is sent. The
// single HTTP task owns this storage throughout the complete request.
char content_security_policy[AcarNetwork::kContentSecurityPolicyBytes];
void Count(uint32_t &counter) { __atomic_add_fetch(&counter, 1U, __ATOMIC_RELAXED); }
Connection *FindConnection(int fd) {
  for (Connection &c : connections) if (c.fd == fd) return &c;
  return nullptr;
}
bool Retryable(int error) {
  return error == EAGAIN || error == EWOULDBLOCK || error == EINTR || error == ENOMEM || error == ENOBUFS;
}
void RecordSendFailure(int error, size_t requested, size_t written) {
  __atomic_store_n(&last_tx_errno, error, __ATOMIC_RELAXED);
  __atomic_store_n(&last_tx_requested_length, (uint32_t)requested, __ATOMIC_RELAXED);
  __atomic_store_n(&last_tx_bytes_written, (uint32_t)written, __ATOMIC_RELAXED);
}
int BoundedSend(httpd_handle_t, int fd, const char *bytes, size_t length, int flags) {
  Connection *c = FindConnection(fd);
  if (!c) return HTTPD_SOCK_ERR_FAIL;
  if (!c->transmit.Active()) c->transmit.Start(millis());
  size_t written = 0;
  int last_retry_errno = 0;
  while (written < length) {
    if (c->transmit.Expired(millis(), AcarNetwork::kResponseTimeoutMs)) {
      RecordSendFailure(last_retry_errno, length, written);
      Count(tx_timeouts); return HTTPD_SOCK_ERR_TIMEOUT;
    }
    int result = lwip_send(fd, bytes + written, length - written, flags | MSG_DONTWAIT);
    const int send_errno = result < 0 ? errno : 0;
    if (result > 0) { written += (size_t)result; continue; }
    if (result < 0 && Retryable(send_errno)) {
      last_retry_errno = send_errno;
      vTaskDelay(1); continue;
    }
    RecordSendFailure(send_errno, length, written);
    Count(tx_errors);
    return HTTPD_SOCK_ERR_FAIL;
  }
  return (int)written;
}
int BoundedReceive(httpd_handle_t, int fd, char *bytes, size_t length, int flags) {
  Connection *c = FindConnection(fd);
  if (!c) return HTTPD_SOCK_ERR_FAIL;
  AcarNetwork::BeginReceive(c->receive, c->transmit, millis());
  for (;;) {
    if (c->receive.Expired(millis(), AcarNetwork::kRequestTimeoutMs)) { Count(rx_timeouts); return HTTPD_SOCK_ERR_TIMEOUT; }
    int result = lwip_recv(fd, bytes, length, flags | MSG_DONTWAIT);
    if (result >= 0) return result;
    if (!Retryable(errno)) return HTTPD_SOCK_ERR_FAIL;
    vTaskDelay(1);
  }
}
esp_err_t OpenConnection(httpd_handle_t handle, int fd) {
  for (Connection &c : connections) {
    if (c.fd >= 0) continue;
    c.fd = fd; c.receive.Reset(); c.transmit.Reset();
    const int one = 1;
    if (lwip_setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0) {
      Count(socket_config_errors);
    } else {
      Count(nodelay_set);
    }
    if (httpd_sess_set_send_override(handle, fd, BoundedSend) == ESP_OK &&
        httpd_sess_set_recv_override(handle, fd, BoundedReceive) == ESP_OK) return ESP_OK;
    Count(socket_config_errors);
    c.fd = -1;
    return ESP_FAIL;
  }
  return ESP_FAIL;
}
void CloseConnection(httpd_handle_t, int fd) {
  ws_clients.Remove(fd);
  Connection *c = FindConnection(fd);
  // IDF's failed-open path also closes the accepted fd after this callback.
  // OpenConnection clears its slot on failure; only own successful opens here.
  if (!c) return;
  c->fd = -1; c->receive.Reset(); c->transmit.Reset();
  lwip_close(fd);
}
void BeginResponse(int fd) {
  Connection *c = FindConnection(fd);
  if (c) { c->transmit.Start(millis()); c->receive.Reset(); }
}
void Headers(httpd_req_t *request) {
  BeginResponse(httpd_req_to_sockfd(request));
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  httpd_resp_set_hdr(request, "X-Content-Type-Options", "nosniff");
  httpd_resp_set_hdr(request, "Referrer-Policy", "same-origin");
  const IPAddress ip = station_profile ? WiFi.localIP() : WiFi.softAPIP();
  if (AcarNetwork::BuildContentSecurityPolicy(content_security_policy,
      sizeof(content_security_policy), ip[0], ip[1], ip[2], ip[3])) {
    httpd_resp_set_hdr(request, "Content-Security-Policy", content_security_policy);
  } else {
    httpd_resp_set_hdr(request, "Content-Security-Policy", "default-src 'none'; frame-ancestors 'none'");
  }
}
bool Append(char *destination, size_t capacity, size_t &used, const char *format, ...) {
  if (used >= capacity) return false;
  va_list args;
  va_start(args, format);
  int length = vsnprintf(destination + used, capacity - used, format, args);
  va_end(args);
  if (length < 0 || (size_t)length >= capacity - used) return false;
  used += (size_t)length;
  return true;
}
bool FormatPayload(size_t &used, bool &ready) {
  Snapshot snapshot;
  const uint32_t now = AcarSnapshotReadClock::CopyThenSample(snapshot,
      [](Snapshot &destination) {
        portENTER_CRITICAL(&snapshot_mux);
        destination = shared;
        portEXIT_CRITICAL(&snapshot_mux);
      }, []() { return millis(); });
  used = 0;
  __atomic_store_n(&last_source_age_ms,
      snapshot.have_telemetry ? now - snapshot.received_ms : UINT32_MAX,
      __ATOMIC_RELAXED);
  ready = snapshot.have_telemetry && snapshot.have_manual && now - snapshot.manual_ms < 1000;
  if (!Append(json_buffer, sizeof(json_buffer), used, "{\"schema\":1,\"session\":%lu,\"sequence\":%lu,\"age_ms\":%lu",
              (unsigned long)snapshot.session, (unsigned long)snapshot.sequence, (unsigned long)(now - snapshot.received_ms))) return false;
  if (ready) {
    if (!AcarTelemetryJson::AppendLines(json_buffer, sizeof(json_buffer), used, snapshot.wheels)) return false;
    const ManualState &m = snapshot.manual;
    uint64_t ack_age = (uint64_t)m.ack_age + (uint32_t)(now - snapshot.manual_ms);
    if (ack_age > UINT32_MAX) ack_age = UINT32_MAX;
    if (!Append(json_buffer, sizeof(json_buffer), used,
        ",\"manual\":{\"connected\":%u,\"ble_guard\":%u,\"permission\":%u,\"stm_state\":%lu,\"faults\":%lu,\"valid\":%lu,\"reason\":%lu,\"ack_age\":%lu}",
        m.connected, m.ble_guard, m.permission,
        (unsigned long)m.stm_state, (unsigned long)m.faults, (unsigned long)m.valid, (unsigned long)m.reason, (unsigned long)ack_age)) return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, ",\"error\":\"waiting_for_stm32\"")) return false;
  const NavigationCaptureSnapshot &navigation = snapshot.navigation;
  if (!Append(json_buffer, sizeof(json_buffer), used, ",\"navigation\":{\"pose\":")) return false;
  char navigation_wire[AC_NAVIGATION_FRAME_BYTES];
  if (navigation.have_pose) {
    size_t length = AcNavigation_FormatPose(navigation_wire, sizeof(navigation_wire), &navigation.pose);
    if (length == 0) return false;
    while (length && (navigation_wire[length - 1] == '\r' || navigation_wire[length - 1] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used, "\"%.*s\"", (int)length, navigation_wire)) return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, "null")) return false;
  if (!Append(json_buffer, sizeof(json_buffer), used, ",\"pose_age_ms\":%lu,\"events\":[",
      (unsigned long)NavigationCapture_PoseAge(navigation, now))) return false;
  for (unsigned index = 0; index < navigation.event_count; ++index) {
    size_t length = AcNavigation_FormatCapture(navigation_wire, sizeof(navigation_wire), &navigation.events[index]);
    if (length == 0) return false;
    while (length && (navigation_wire[length - 1] == '\r' || navigation_wire[length - 1] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used, "%s\"%.*s\"", index ? "," : "", (int)length, navigation_wire)) return false;
  }
  if (!Append(json_buffer, sizeof(json_buffer), used, "],\"dropped\":%lu}", (unsigned long)navigation.dropped)) return false;
  if (snapshot.have_diagnostic) {
    const AcDiagnostic &d = snapshot.diagnostic;
    if (!Append(json_buffer, sizeof(json_buffer), used,
        ",\"diagnostic\":{\"boot_id\":%lu,\"reset_flags\":%lu,\"event_seq\":%lu,\"event_ms\":%lu,\"age_ms\":%lu,\"present\":%u,\"source\":%u,\"manual_reason\":%u,\"faults\":%lu,\"drivers\":%u,\"bad_feedback\":%u,\"no_response\":%u,\"live_drivers\":%u,\"current_valid\":%u,\"recovery_ready\":%u",
        (unsigned long)d.boot_id, (unsigned long)d.reset_flags, (unsigned long)d.event_seq,
        (unsigned long)d.event_ms, (unsigned long)(now - snapshot.diagnostic_ms), d.present, d.source,
        d.manual_reason, (unsigned long)d.faults, d.drivers, d.bad_feedback, d.no_response,
        d.live_drivers, d.current_valid, d.recovery_ready)) return false;
    const char *names[] = {"ref_milli", "rpm_milli", "duty_milli"};
    for (unsigned field = 0; field < 3; ++field) {
      if (!Append(json_buffer, sizeof(json_buffer), used, ",\"%s\":[", names[field])) return false;
      for (unsigned i = 0; i < 4; ++i) {
        long value = field == 0 ? d.ref_milli[i] : field == 1 ? d.rpm_milli[i] : d.duty_milli[i];
        if (!Append(json_buffer, sizeof(json_buffer), used, "%s%ld", i ? "," : "", value)) return false;
      }
      if (!Append(json_buffer, sizeof(json_buffer), used, "]")) return false;
    }
    if (!Append(json_buffer, sizeof(json_buffer), used, "}")) return false;
  }
  if (snapshot.imu.have) {
    char imu_wire[AC_IMU_FRAME_BYTES];
    size_t length = AcImu_Format(imu_wire, sizeof(imu_wire), &snapshot.imu.frame);
    if (length == 0U) return false;
    while (length && (imu_wire[length - 1U] == '\r' || imu_wire[length - 1U] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used,
        ",\"imu\":{\"wire\":\"%.*s\",\"age_ms\":%lu}", (int)length, imu_wire,
        (unsigned long)ImuSnapshot_TransportAge(snapshot.imu, now))) return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, ",\"imu\":null")) return false;
  const IPAddress ip = station_profile ? WiFi.localIP() : WiFi.softAPIP();
  return Append(json_buffer, sizeof(json_buffer), used,
      ",\"network\":{\"mode\":\"%s\",\"connected\":%u,\"ip\":\"%u.%u.%u.%u\",\"stations\":%u,\"event\":%lu,\"event_ms\":%lu,\"disconnect_reason\":%lu,\"heap\":%u,\"min_heap\":%u,\"max_block\":%u,\"http_stack_hwm_bytes\":%u,\"publisher_stack_hwm_bytes\":%lu,\"sdk_version\":\"%u.%u.%u\",\"software_coexistence\":%u,\"reset_reason\":%u,\"ws_clients\":%u,\"tx_timeouts\":%lu,\"rx_timeouts\":%lu,\"tx_errors\":%lu},\"boot\":{\"esp_session\":%lu,\"esp_reset_reason\":%u,\"stm_boot_id\":%lu}}",
      station_profile ? "sta" : "ap", station_profile ? WiFi.status() == WL_CONNECTED : (WiFi.getStatusBits() & AP_STARTED_BIT) != 0,
      ip[0], ip[1], ip[2], ip[3], station_profile ? 0 : WiFi.softAPgetStationNum(),
      (unsigned long)__atomic_load_n(&last_wifi_event, __ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&wifi_event_ms, __ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&wifi_disconnect_reason, __ATOMIC_RELAXED),
      ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(),
      (unsigned)uxTaskGetStackHighWaterMark(nullptr),
      (unsigned long)__atomic_load_n(&publisher_stack_hwm_bytes, __ATOMIC_RELAXED),
      (unsigned)ESP_IDF_VERSION_MAJOR, (unsigned)ESP_IDF_VERSION_MINOR,
      (unsigned)ESP_IDF_VERSION_PATCH, kSoftwareCoexistence,
      (unsigned)esp_reset_reason(),
      ws_clients.Count(), (unsigned long)tx_timeouts, (unsigned long)rx_timeouts, (unsigned long)tx_errors,
      (unsigned long)snapshot.session, (unsigned)esp_reset_reason(),
      (unsigned long)(snapshot.have_diagnostic ? snapshot.diagnostic.boot_id : 0));
}
esp_err_t Telemetry(httpd_req_t *request) {
  Count(api_requests);
  Headers(request);
  if (request->content_len) return ESP_FAIL;
  size_t length = 0;
  bool ready = false;
  httpd_resp_set_type(request, "application/json");
  if (!FormatPayload(length, ready)) {
    httpd_resp_set_status(request, "500 Internal Server Error");
    return httpd_resp_send(request, "{\"error\":\"snapshot_overflow\"}", HTTPD_RESP_USE_STRLEN);
  }
  if (!ready) httpd_resp_set_status(request, "503 Service Unavailable");
  return httpd_resp_send(request, json_buffer, length);
}
esp_err_t Asset(httpd_req_t *request) {
  Headers(request);
  if (request->content_len) return ESP_FAIL;
  const char *path = request->uri;
  size_t path_length = strcspn(path, "?");
  for (const AcarGuiAsset &asset : acar_gui_assets) {
    bool root = path_length == 1 && path[0] == '/' && &asset == &acar_gui_assets[0];
    if (!root && (strlen(asset.path) != path_length || strncmp(path, asset.path, path_length))) continue;
    httpd_resp_set_type(request, asset.type);
    httpd_resp_set_hdr(request, "Content-Encoding", "gzip");
    return httpd_resp_send(request, (const char *)asset.bytes, asset.length);
  }
  httpd_resp_set_status(request, "404 Not Found");
  return httpd_resp_send(request, "Not found", HTTPD_RESP_USE_STRLEN);
}
esp_err_t WebSocket(httpd_req_t *request) {
  int fd = httpd_req_to_sockfd(request);
  BeginResponse(fd);
  if (request->method == HTTP_GET) {
    if (request->content_len || !ws_clients.Add(fd)) { Count(ws_rejects); return ESP_FAIL; }
    char origin[128], host[96];
    size_t length = httpd_req_get_hdr_value_len(request, "Origin");
    if (length) {
      if (length >= sizeof(origin) ||
          httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK ||
          httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) != ESP_OK) {
        Count(ws_rejects); return ESP_FAIL;
      }
      char expected[112];
      snprintf(expected, sizeof(expected), "http://%s", host);
      if (strcmp(origin, expected)) { Count(ws_rejects); return ESP_FAIL; }
    }
    Count(ws_accepts);
    return ESP_OK;
  }
  // Read only bounded RFC control frames. Application data always closes.
  httpd_ws_frame_t incoming = {};
  if (httpd_ws_recv_frame(request, &incoming, 0) != ESP_OK || incoming.len > 125 ||
      (incoming.type != HTTPD_WS_TYPE_PING && incoming.type != HTTPD_WS_TYPE_PONG)) return ESP_FAIL;
  uint8_t payload[125];
  incoming.payload = payload;
  if (incoming.len && httpd_ws_recv_frame(request, &incoming, sizeof(payload)) != ESP_OK) return ESP_FAIL;
  Connection *connection = FindConnection(fd);
  if (connection) connection->receive.Reset();
  if (incoming.type == HTTPD_WS_TYPE_PONG) return ESP_OK;
  incoming.type = HTTPD_WS_TYPE_PONG;
  return httpd_ws_send_frame(request, &incoming);
}
void PushLatest(void *) {
  size_t length = 0;
  bool ready = false;
  if (FormatPayload(length, ready)) {
    for (size_t i = 0; i < AcarNetwork::kMaxWebSockets; ++i) {
      int fd = ws_clients.At(i);
      if (fd < 0) continue;
      if (httpd_ws_get_fd_info(server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) { ws_clients.Remove(fd); continue; }
      Connection *connection = FindConnection(fd);
      if (connection) connection->transmit.Start(millis());
      httpd_ws_frame_t frame = {};
      frame.type = HTTPD_WS_TYPE_TEXT; frame.payload = (uint8_t *)json_buffer; frame.len = length;
      if (httpd_ws_send_frame_async(server, fd, &frame) != ESP_OK) {
        Count(ws_send_errors);
        ws_clients.Remove(fd);
        httpd_sess_trigger_close(server, fd);
      } else {
        Count(ws_sends);
        // Streaming traffic is outgoing; IDF only refreshes LRU automatically
        // while processing incoming requests. Preserve this active connection.
        httpd_sess_update_lru_counter(server, fd);
      }
    }
  }
  publish_work.Complete();
}
void NetworkTask(void *) {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.task_priority = 0; config.core_id = 1; config.stack_size = 8192;
  config.max_open_sockets = AcarNetwork::kMaxConnections;
  config.max_uri_handlers = 3; config.max_resp_headers = 6;
  config.lru_purge_enable = true; config.recv_wait_timeout = 1; config.send_wait_timeout = 1;
  config.open_fn = OpenConnection; config.close_fn = CloseConnection;
  config.uri_match_fn = httpd_uri_match_wildcard;
  if (!EarlyInitialize() || httpd_start(&server, &config) != ESP_OK) {
    __atomic_store_n(&network_state, 2, __ATOMIC_RELEASE);
    vTaskDelete(nullptr); return;
  }
  httpd_uri_t telemetry = {};
  telemetry.uri = "/api/telemetry"; telemetry.method = HTTP_GET; telemetry.handler = Telemetry;
  httpd_uri_t websocket = {};
  websocket.uri = "/ws"; websocket.method = HTTP_GET; websocket.handler = WebSocket; websocket.is_websocket = true;
  websocket.handle_ws_control_frames = true;
  httpd_uri_t assets = {};
  assets.uri = "/*"; assets.method = HTTP_GET; assets.handler = Asset;
  if (httpd_register_uri_handler(server, &telemetry) != ESP_OK ||
      httpd_register_uri_handler(server, &websocket) != ESP_OK ||
      httpd_register_uri_handler(server, &assets) != ESP_OK) {
    httpd_stop(server); server = nullptr;
    __atomic_store_n(&network_state, 2, __ATOMIC_RELEASE);
    vTaskDelete(nullptr); return;
  }
  __atomic_store_n(&network_state, 1, __ATOMIC_RELEASE);
  uint32_t last_publish = 0;
  for (;;) {
    uint32_t now = millis();
    __atomic_store_n(&publisher_stack_hwm_bytes, (uint32_t)uxTaskGetStackHighWaterMark(nullptr), __ATOMIC_RELAXED);
    if (now - last_publish >= AcarNetwork::kPublishPeriodMs) {
      last_publish = now;
      if (publish_work.TryQueue() && httpd_queue_work(server, PushLatest, nullptr) != ESP_OK) publish_work.Complete();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
}
TransportStats GetTransportStats() {
  TransportStats stats;
  stats.api_requests = __atomic_load_n(&api_requests, __ATOMIC_RELAXED);
  stats.ws_accepts = __atomic_load_n(&ws_accepts, __ATOMIC_RELAXED);
  stats.ws_rejects = __atomic_load_n(&ws_rejects, __ATOMIC_RELAXED);
  stats.ws_sends = __atomic_load_n(&ws_sends, __ATOMIC_RELAXED);
  stats.ws_send_errors = __atomic_load_n(&ws_send_errors, __ATOMIC_RELAXED);
  stats.tx_timeouts = __atomic_load_n(&tx_timeouts, __ATOMIC_RELAXED);
  stats.tx_errors = __atomic_load_n(&tx_errors, __ATOMIC_RELAXED);
  stats.nodelay_set = __atomic_load_n(&nodelay_set, __ATOMIC_RELAXED);
  stats.socket_config_errors = __atomic_load_n(&socket_config_errors, __ATOMIC_RELAXED);
  stats.last_tx_errno = __atomic_load_n(&last_tx_errno, __ATOMIC_RELAXED);
  stats.last_tx_requested_length = __atomic_load_n(&last_tx_requested_length, __ATOMIC_RELAXED);
  stats.last_tx_bytes_written = __atomic_load_n(&last_tx_bytes_written, __ATOMIC_RELAXED);
  stats.rx_timeouts = __atomic_load_n(&rx_timeouts, __ATOMIC_RELAXED);
  stats.last_source_age_ms = __atomic_load_n(&last_source_age_ms, __ATOMIC_RELAXED);
  return stats;
}
bool EarlyInitialize() {
  if (early_attempted) return early_ready;
  early_attempted = true;
  // Use Arduino's dynamic-buffer profile. Reserving all Wi-Fi TX buffers at
  // boot left no malloc-capable 3732-byte block for a BTstack connection.
  // Existing socket limits, queue bounds and deadlines still limit traffic.
  WiFi.persistent(false); WiFi.useStaticBuffers(false);
  WiFi.onEvent([](arduino_event_id_t event, arduino_event_info_t info) {
    __atomic_store_n(&last_wifi_event, (uint32_t)event, __ATOMIC_RELAXED);
    __atomic_store_n(&wifi_event_ms, millis(), __ATOMIC_RELAXED);
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED)
      __atomic_store_n(&wifi_disconnect_reason, (uint32_t)info.wifi_sta_disconnected.reason, __ATOMIC_RELAXED);
  });
  if (ACAR_WIFI_STA_SSID[0] != '\0' && WiFi.mode(WIFI_STA)) {
    WiFi.setAutoReconnect(true);
    WiFi.begin(ACAR_WIFI_STA_SSID, ACAR_WIFI_STA_PASSWORD);
    uint32_t started = millis(), budget = ACAR_WIFI_STA_TIMEOUT_MS;
    if (budget > 15000) budget = 15000;
    while (WiFi.status() != WL_CONNECTED && millis() - started < budget) delay(10);
    if (WiFi.status() == WL_CONNECTED) { station_profile = true; early_ready = true; return true; }
    WiFi.disconnect(true, false);
  }
  const IPAddress ip(192, 168, 4, 1);
  early_ready = WiFi.mode(WIFI_AP) && WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0)) &&
      WiFi.softAP(ACAR_WIFI_SSID, ACAR_WIFI_PASSWORD, ACAR_WIFI_AP_CHANNEL, false, 2);
  uint32_t started = millis();
  while (early_ready && (WiFi.getStatusBits() & AP_STARTED_BIT) == 0 && millis() - started < 3000) delay(10);
  early_ready = early_ready && (WiFi.getStatusBits() & AP_STARTED_BIT) != 0;
  return early_ready;
}
bool Begin(uint32_t session) {
  portENTER_CRITICAL(&snapshot_mux); shared.session = session; portEXIT_CRITICAL(&snapshot_mux);
  if (xTaskCreatePinnedToCore(NetworkTask, "acar-wifi", 4096, nullptr, 0, nullptr, 1) != pdPASS) return false;
  uint32_t started = millis();
  while (__atomic_load_n(&network_state, __ATOMIC_ACQUIRE) == 0 && millis() - started < 3000) delay(10);
  bool ready = __atomic_load_n(&network_state, __ATOMIC_ACQUIRE) == 1;
  // Console output belongs to setup/main, never to the network task: sharing
  // HardwareSerial's unbounded mutex would couple a slow log to manual control.
  if (ready) {
    Serial.printf("event=wifi_server_ready profile=%s ip=%s reset=%u telemetry=read_only heap=%u\n",
        station_profile ? "sta" : "ap", (station_profile ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(),
        (unsigned)esp_reset_reason(), ESP.getFreeHeap());
  }
  return ready;
}
void Publish(const AcTelemetryWheel wheels[4], uint32_t now) {
  portENTER_CRITICAL(&snapshot_mux);
  memcpy(shared.wheels, wheels, sizeof(shared.wheels));
  shared.received_ms = now; shared.have_telemetry = true; ++shared.sequence;
  portEXIT_CRITICAL(&snapshot_mux);
}
void Invalidate() {
  portENTER_CRITICAL(&snapshot_mux);
  shared.have_telemetry = false;
  shared.navigation.have_pose = false;
  shared.imu.have = false;
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdateManual(const ManualState &state, uint32_t now) {
  portENTER_CRITICAL(&snapshot_mux);
  shared.manual = state; shared.manual_ms = now; shared.have_manual = true;
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdateDiagnostic(const AcDiagnostic &diagnostic, uint32_t now) {
  if (!AcDiagnostic_Valid(&diagnostic)) return;
  portENTER_CRITICAL(&snapshot_mux);
  shared.diagnostic = diagnostic; shared.diagnostic_ms = now; shared.have_diagnostic = true;
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdateNavigation(const NavigationCaptureSnapshot &navigation, uint32_t now) {
  if (navigation.event_count > ACAR_NAV_CAPTURE_HISTORY ||
      (navigation.have_pose && !AcNavigation_ValidPose(&navigation.pose))) return;
  for (unsigned index = 0; index < navigation.event_count; ++index) {
    if (!AcNavigation_ValidCapture(&navigation.events[index])) return;
  }
  portENTER_CRITICAL(&snapshot_mux);
  shared.navigation = navigation;
  shared.navigation_ms = now;
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdateImu(const ImuSnapshotRecord &imu) {
  if (imu.have && !AcImu_Valid(&imu.frame)) return;
  portENTER_CRITICAL(&snapshot_mux);
  shared.imu = imu;
  portEXIT_CRITICAL(&snapshot_mux);
}
}
