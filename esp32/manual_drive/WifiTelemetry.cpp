#include "WifiTelemetry.h"
#include "TelemetryLinesJson.h"
#include "SnapshotReadClock.h"
#include "PathSnapshot.h"
#include "RouteSnapshot.h"
#include "EspNowFamilies.h"
#include "LidarRelay.h"
#include "ControlEchoPolicy.h"
#include "LidarRadioPriority.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <stdarg.h>
#if ACAR_ESPNOW_TELEMETRY
#include <AcEspNowProtocol.h>
#include <esp_now.h>
#else
#include <esp_http_server.h>
#include <lwip/sockets.h>
#include <errno.h>
#include "GuiAssets.h"
#include "NetworkCredentials.h"
#endif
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
  AcControlAck remote_ack;
  AcControlNavigation autonomy;
  PathSnapshot path;
  RouteSnapshot route;
  uint32_t remote_ack_ms, autonomy_ms;
  bool have_remote_ack, have_autonomy;
  uint32_t session, sequence, received_ms, manual_ms, diagnostic_ms;
  uint32_t navigation_ms;
  bool have_telemetry, have_manual, have_diagnostic;
  uint32_t route_generation;
};
Snapshot shared = {};
portMUX_TYPE snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
#if !ACAR_ESPNOW_TELEMETRY
struct Connection {
  int fd = -1;
  AcarNetwork::Deadline receive, transmit;
};
Connection connections[AcarNetwork::kMaxConnections];
AcarNetwork::WebSocketClients ws_clients;
AcarNetwork::LatestOnlyWork publish_work;
httpd_handle_t server = nullptr;
#endif
volatile uint8_t network_state = 0;
uint32_t api_requests = 0, tx_timeouts = 0, rx_timeouts = 0, tx_errors = 0;
uint32_t nodelay_set = 0, socket_config_errors = 0;
int32_t last_tx_errno = 0;
uint32_t last_tx_requested_length = 0, last_tx_bytes_written = 0;
uint32_t ws_accepts = 0, ws_rejects = 0, ws_sends = 0, ws_send_errors = 0;
uint32_t last_source_age_ms = UINT32_MAX;
uint32_t last_wifi_event = 0, wifi_event_ms = 0, wifi_disconnect_reason = 0;
uint32_t publisher_stack_hwm_bytes = 0;
uint32_t espnow_snapshots_sent = 0, espnow_snapshots_aborted = 0;
uint32_t espnow_packets_sent = 0, espnow_packets_failed = 0, espnow_callback_timeouts = 0;
uint32_t espnow_radio_init_attempts = 0, espnow_radio_init_errors = 0, espnow_radio_ready = 0;
int32_t espnow_last_error = 0;
uint32_t espnow_ps_mode = UINT32_MAX, espnow_wifi_mode = UINT32_MAX, espnow_channel = 0;
uint32_t espnow_config_errors = 0;
int32_t espnow_config_result = 0;
uint32_t espnow_packet_callback_last_ms = 0, espnow_packet_callback_max_ms = 0;
uint32_t espnow_send_call_last_ms = 0, espnow_send_call_max_ms = 0;
uint32_t espnow_callback_consume_last_ms = 0, espnow_callback_consume_max_ms = 0;
uint32_t espnow_frame_duration_last_ms = 0, espnow_frame_duration_max_ms = 0;
uint32_t espnow_last_abort_stage = 0, espnow_last_fragment_index = UINT32_MAX;
#if ACAR_ESPNOW_TELEMETRY
static constexpr uint8_t kEspNowChannel = 6;
static constexpr uint32_t kEspNowTransferBudgetMs = 100;
static constexpr uint8_t kControlReceiverAddress[6] = {0x08,0xd1,0xf9,0xa3,0x95,0x98};
struct ControlPacket { uint32_t received_ms; size_t length; char data[AC_CONTROL_FRAME_BYTES]; };
ControlPacket control_packet = {};
bool control_packet_waiting = false;
portMUX_TYPE control_mux = portMUX_INITIALIZER_UNLOCKED;
struct ControlEcho { uint32_t sequence, boot_id, published_ms, source_ms; };
ControlEcho control_echoes[8] = {};
unsigned control_echo_next = 0;
uint32_t formatted_sequence = 0, formatted_boot = 0, formatted_source_ms = 0;
char family_buffer[4096];
uint32_t family_sent[4] = {}, family_aborted[4] = {};
LidarRelay lidar_relay;
portMUX_TYPE lidar_mux = portMUX_INITIALIZER_UNLOCKED;
struct LidarTransmission {
  uint8_t body[AcLidarRadio::kMaxBytes];
  size_t length = 0U;
  uint32_t crc = 0U, sequence = 0U, started_ms = 0U;
  uint8_t fragment = 0U, count = 0U;
  bool active = false, pending = false;
};
LidarTransmission lidar_tx;
uint32_t lidar_publication_sequence = 0U, lidar_status_generation = 0U, lidar_cloud_generation = 0U;
uint32_t lidar_publications_sent = 0U, lidar_publications_dropped = 0U;
uint32_t lidar_packets_sent = 0U, lidar_packets_failed = 0U;
uint32_t lidar_core_deferrals = 0U, lidar_core_deferral_max_ms = 0U, lidar_callback_max_ms = 0U;
uint32_t lidar_uart_backlogs = 0U;
bool lidar_was_status = false;
enum EspNowSendState : uint32_t { kSendIdle, kSendPending, kSendSucceeded, kSendFailed };
uint32_t espnow_send_state = kSendIdle;
uint32_t espnow_session = 0;
uint32_t espnow_submitted_ms = 0, espnow_callback_ms = 0;
uint32_t espnow_active_fragment = UINT32_MAX;
uint8_t espnow_pending_kind = 1U;
enum EspNowAbortStage : uint32_t {
  kAbortFormat = 1, kAbortPendingPrevious = 2, kAbortEncode = 3,
  kAbortBudgetBeforeSend = 4, kAbortSendApi = 5, kAbortCallbackFailed = 6,
  kAbortCallbackTimeout = 7, kAbortBudgetAfterCompletion = 8
};
#endif
#if defined(CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE) && CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE
static constexpr unsigned kSoftwareCoexistence = 1;
#else
static constexpr unsigned kSoftwareCoexistence = 0;
#endif
bool early_attempted = false, early_ready = false;
#if !ACAR_ESPNOW_TELEMETRY
bool station_profile = false;
#endif
// Owned by the HTTP task in Wi-Fi builds or the single ESP-NOW radio task.
// Existing bounded schema <=1919 bytes. Navigation adds at most nine bounded
// CRC wire strings plus JSON keys/quotes; retain room for the NUL terminator.
// Valid P1 fields encode in <=110 bytes; valid W1 fields in <=134 bytes.
// These are wire bounds, distinct from the parsers' 192-byte capacity.
static constexpr size_t kNavigationJsonBound =
    110U + 1U * (134U + 3U) + 128U;
static constexpr size_t kImuJsonBound = AC_IMU_FRAME_BYTES + 64U;
// Codec tests prove A1<=80, N1<=160 and Q1<=144 bytes, including LF.
static constexpr size_t kControlJsonBound = 80U + 160U + 128U;
static_assert(1919U + kNavigationJsonBound + kImuJsonBound + kControlJsonBound + ACAR_PATH_JSON_BOUND + ACAR_ROUTE_JSON_BOUND + ACAR_CONTROLLER_DIAG_JSON_BOUND + AcarFirmware::kBootVersionJsonBound < 4096U,
              "navigation, IMU and remote-control JSON must fit fixed server buffer");
char json_buffer[4096];
#if !ACAR_ESPNOW_TELEMETRY
// httpd_resp_set_hdr retains the pointer until the response is sent. The
// single HTTP task owns this storage throughout the complete request.
char content_security_policy[AcarNetwork::kContentSecurityPolicyBytes];
#endif
void Count(uint32_t &counter) { __atomic_add_fetch(&counter, 1U, __ATOMIC_RELAXED); }
#if !ACAR_ESPNOW_TELEMETRY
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
#endif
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
bool FormatPayload(size_t &used, bool &ready, bool coherent_navigation_only = false) {
  Snapshot snapshot;
  const uint32_t now = AcarSnapshotReadClock::CopyThenSample(snapshot,
      [](Snapshot &destination) {
        portENTER_CRITICAL(&snapshot_mux);
        destination = shared;
        portEXIT_CRITICAL(&snapshot_mux);
      }, []() { return millis(); });
  if (coherent_navigation_only && !AcarEspNowFamilies::Coherent(
      snapshot.have_autonomy ? &snapshot.autonomy : nullptr,
      snapshot.path.Have() ? &snapshot.path.Value() : nullptr)) {
    // UART updates N1 and Q1 separately. Wait for the next genuine pair;
    // never relabel an older path or renew either source timestamp.
    snapshot.have_autonomy = false;
    snapshot.path.Invalidate();
  }
  used = 0;
  __atomic_store_n(&last_source_age_ms,
      snapshot.have_telemetry ? now - snapshot.received_ms : UINT32_MAX,
      __ATOMIC_RELAXED);
  ready = snapshot.have_telemetry && snapshot.have_manual && now - snapshot.manual_ms < 1000;
#if ACAR_ESPNOW_TELEMETRY
  formatted_sequence = snapshot.sequence;
  formatted_boot = snapshot.have_diagnostic ? snapshot.diagnostic.boot_id : 0;
  formatted_source_ms = snapshot.received_ms;
#endif
  if (!Append(json_buffer, sizeof(json_buffer), used, "{\"schema\":1,\"session\":%lu,\"sequence\":%lu,\"age_ms\":%lu",
              (unsigned long)snapshot.session, (unsigned long)snapshot.sequence, (unsigned long)(now - snapshot.received_ms))) return false;
  if (ready) {
    if (!AcarTelemetryJson::AppendLines(json_buffer, sizeof(json_buffer), used, snapshot.wheels)) return false;
    const ManualState &m = snapshot.manual;
    uint64_t ack_age = (uint64_t)m.ack_age + (uint32_t)(now - snapshot.manual_ms);
    if (ack_age > UINT32_MAX) ack_age = UINT32_MAX;
    if (!Append(json_buffer, sizeof(json_buffer), used,
        ",\"manual\":{\"connected\":%u,\"ble_guard\":%u,\"permission\":%u,\"stm_state\":%lu,\"faults\":%lu,\"valid\":%lu,\"reason\":%lu,\"ack_age\":%lu",
        m.connected, m.ble_guard, m.permission,
        (unsigned long)m.stm_state, (unsigned long)m.faults, (unsigned long)m.valid, (unsigned long)m.reason, (unsigned long)ack_age)) return false;
    if(!ControllerGesture_AppendJson(json_buffer,sizeof(json_buffer),used,m.pad,now-snapshot.manual_ms))return false;
    if(!Append(json_buffer,sizeof(json_buffer),used,"}"))return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, ",\"error\":\"waiting_for_stm32\"")) return false;
  const NavigationCaptureSnapshot &navigation = snapshot.navigation;
  if (!Append(json_buffer, sizeof(json_buffer), used, ",\"navigation\":{\"pose\":")) return false;
  char navigation_wire[AC_NAVIGATION_FRAME_BYTES];
  if (navigation.have_pose) {
    size_t length = AcNavigation_FormatPose(navigation_wire, sizeof(navigation_wire), &navigation.pose);
    if (length == 0 || length > 110U) return false;
    while (length && (navigation_wire[length - 1] == '\r' || navigation_wire[length - 1] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used, "\"%.*s\"", (int)length, navigation_wire)) return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, "null")) return false;
  if (!Append(json_buffer, sizeof(json_buffer), used, ",\"pose_age_ms\":%lu,\"events\":[",
      (unsigned long)NavigationCapture_PoseAge(navigation, now))) return false;
  const unsigned first_capture=navigation.event_count?navigation.event_count-1U:0U;
  for (unsigned index = first_capture; index < navigation.event_count; ++index) {
    size_t length = AcNavigation_FormatCapture(navigation_wire, sizeof(navigation_wire), &navigation.events[index]);
    if (length == 0 || length > 134U) return false;
    while (length && (navigation_wire[length - 1] == '\r' || navigation_wire[length - 1] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used, "%s\"%.*s\"", index>first_capture ? "," : "", (int)length, navigation_wire)) return false;
  }
  if (!Append(json_buffer, sizeof(json_buffer), used, "],\"dropped\":%lu,\"autonomy\":", (unsigned long)navigation.dropped)) return false;
  if (snapshot.have_autonomy) {
    char wire[AC_CONTROL_NAVIGATION_BYTES];
    size_t length = AcControl_FormatNavigation(wire, sizeof(wire), &snapshot.autonomy);
    if (!length) return false;
    while (length && (wire[length-1U] == '\r' || wire[length-1U] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used, "{\"wire\":\"%.*s\",\"age_ms\":%lu}",
        (int)length, wire, (unsigned long)(now - snapshot.autonomy_ms))) return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, "null")) return false;
  if (!Append(json_buffer, sizeof(json_buffer), used, "},\"remote_ack\":")) return false;
  if (snapshot.have_remote_ack) {
    char wire[AC_CONTROL_FRAME_BYTES];
    size_t length = AcControl_FormatAck(wire, sizeof(wire), &snapshot.remote_ack);
    if (!length) return false;
    while (length && (wire[length-1U] == '\r' || wire[length-1U] == '\n')) --length;
    if (!Append(json_buffer, sizeof(json_buffer), used, "{\"wire\":\"%.*s\",\"age_ms\":%lu}",
        (int)length, wire, (unsigned long)(now - snapshot.remote_ack_ms))) return false;
  } else if (!Append(json_buffer, sizeof(json_buffer), used, "null")) return false;
  if (!PathSnapshot_AppendJson(json_buffer,sizeof(json_buffer),used,
      snapshot.path.Have()?&snapshot.path.Value():nullptr,
      snapshot.path.Have()?now-snapshot.path.ReceivedMs():UINT32_MAX)) return false;
  if (!RouteSnapshot_AppendJson(json_buffer,sizeof(json_buffer),used,snapshot.route,now)) return false;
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
#if ACAR_ESPNOW_TELEMETRY
  const IPAddress ip(0, 0, 0, 0);
  const char *mode = "espnow";
  const unsigned connected = __atomic_load_n(&espnow_radio_ready, __ATOMIC_RELAXED);
  const unsigned stations = 0, websocket_count = 0, http_stack_hwm = 0;
#else
  const IPAddress ip = station_profile ? WiFi.localIP() : WiFi.softAPIP();
  const char *mode = station_profile ? "sta" : "ap";
  const unsigned connected = station_profile ? WiFi.status() == WL_CONNECTED : (WiFi.getStatusBits() & AP_STARTED_BIT) != 0;
  const unsigned stations = station_profile ? 0 : WiFi.softAPgetStationNum();
  const unsigned websocket_count = ws_clients.Count();
  const unsigned http_stack_hwm = (unsigned)uxTaskGetStackHighWaterMark(nullptr);
#endif
  return Append(json_buffer, sizeof(json_buffer), used,
      ",\"network\":{\"mode\":\"%s\",\"connected\":%u,\"ip\":\"%u.%u.%u.%u\",\"stations\":%u,\"event\":%lu,\"event_ms\":%lu,\"disconnect_reason\":%lu,\"heap\":%u,\"min_heap\":%u,\"max_block\":%u,\"http_stack_hwm_bytes\":%u,\"publisher_stack_hwm_bytes\":%lu,\"sdk_version\":\"%u.%u.%u\",\"software_coexistence\":%u,\"reset_reason\":%u,\"ws_clients\":%u,\"tx_timeouts\":%lu,\"rx_timeouts\":%lu,\"tx_errors\":%lu},\"boot\":{\"esp_session\":%lu,\"esp_version\":%u,\"esp_reset_reason\":%u,\"stm_boot_id\":%lu}}",
      mode, connected, ip[0], ip[1], ip[2], ip[3], stations,
      (unsigned long)__atomic_load_n(&last_wifi_event, __ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&wifi_event_ms, __ATOMIC_RELAXED),
      (unsigned long)__atomic_load_n(&wifi_disconnect_reason, __ATOMIC_RELAXED),
      ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(),
      http_stack_hwm,
      (unsigned long)__atomic_load_n(&publisher_stack_hwm_bytes, __ATOMIC_RELAXED),
      (unsigned)ESP_IDF_VERSION_MAJOR, (unsigned)ESP_IDF_VERSION_MINOR,
      (unsigned)ESP_IDF_VERSION_PATCH, kSoftwareCoexistence,
      (unsigned)esp_reset_reason(),
      websocket_count, (unsigned long)tx_timeouts, (unsigned long)rx_timeouts, (unsigned long)tx_errors,
      (unsigned long)snapshot.session, FirmwareVersion(), (unsigned)esp_reset_reason(),
      (unsigned long)(snapshot.have_diagnostic ? snapshot.diagnostic.boot_id : 0));
}
#if !ACAR_ESPNOW_TELEMETRY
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
#else
static_assert(AcEspNow::kMaxSnapshotBytes + 1U == sizeof(json_buffer),
              "ESP-NOW snapshot limit must match the fixed JSON buffer");
static_assert(AcEspNow::kMaxPacketBytes < ESP_NOW_MAX_DATA_LEN,
              "ESP-NOW fragments must fit the IDF 4.4 packet limit");

// Runs in the high-priority Wi-Fi task: no logs, allocation, network calls or
// snapshot work. There is only one submitted packet until this status arrives.
void EspNowSent(const uint8_t *, esp_now_send_status_t status) {
  __atomic_store_n(&espnow_callback_ms, millis(), __ATOMIC_RELAXED);
  uint32_t expected = kSendPending;
  __atomic_compare_exchange_n(&espnow_send_state, &expected,
      status == ESP_NOW_SEND_SUCCESS ? kSendSucceeded : kSendFailed, false,
      __ATOMIC_RELEASE, __ATOMIC_RELAXED);
}

void EspNowControlReceived(const uint8_t *source, const uint8_t *bytes, int length) {
  if (!source || memcmp(source, kControlReceiverAddress, sizeof(kControlReceiverAddress)) ||
      !bytes || length < 12 || length >= (int)AC_CONTROL_FRAME_BYTES ||
      memcmp(bytes, "@C1,", 4)) return;
  portENTER_CRITICAL(&control_mux);
  if (!control_packet_waiting) {
    control_packet.received_ms = millis(); control_packet.length = (size_t)length;
    memcpy(control_packet.data, bytes, (size_t)length);
    control_packet_waiting = true;
  }
  portEXIT_CRITICAL(&control_mux);
}

void RememberControlEcho(uint32_t now) {
  if (!formatted_boot) return;
  portENTER_CRITICAL(&control_mux);
  control_echoes[control_echo_next] = {formatted_sequence, formatted_boot, now, formatted_source_ms};
  control_echo_next = (control_echo_next + 1U) % 8U;
  portEXIT_CRITICAL(&control_mux);
}

bool InitializeEspNow() {
  Count(espnow_radio_init_attempts);
  esp_err_t error = WiFi.mode(WIFI_STA) ? ESP_OK : ESP_FAIL;
  bool initialized = false;
  if (error == ESP_OK) {
    wifi_ps_type_t mode;
    error = esp_wifi_get_ps(&mode);
    if (error == ESP_OK) __atomic_store_n(&espnow_ps_mode, (uint32_t)mode, __ATOMIC_RELAXED);
  }
  if (error == ESP_OK) error = esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);
  if (error == ESP_OK) {
    wifi_mode_t mode;
    error = esp_wifi_get_mode(&mode);
    if (error == ESP_OK) __atomic_store_n(&espnow_wifi_mode, (uint32_t)mode, __ATOMIC_RELAXED);
  }
  if (error == ESP_OK) {
    uint8_t primary = 0;
    wifi_second_chan_t secondary;
    error = esp_wifi_get_channel(&primary, &secondary);
    if (error == ESP_OK) __atomic_store_n(&espnow_channel, (uint32_t)primary, __ATOMIC_RELAXED);
  }
  if (error == ESP_OK &&
      (__atomic_load_n(&espnow_wifi_mode, __ATOMIC_RELAXED) != WIFI_MODE_STA ||
       __atomic_load_n(&espnow_channel, __ATOMIC_RELAXED) != kEspNowChannel))
    error = ESP_ERR_INVALID_STATE;
  __atomic_store_n(&espnow_config_result, (int32_t)error, __ATOMIC_RELAXED);
  if (error != ESP_OK) Count(espnow_config_errors);
  if (error == ESP_OK) {
    error = esp_now_init();
    initialized = error == ESP_OK;
  }
  if (error == ESP_OK) error = esp_now_register_send_cb(EspNowSent);
  if (error == ESP_OK) error = esp_now_register_recv_cb(EspNowControlReceived);
  if (error == ESP_OK) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kControlReceiverAddress, sizeof(kControlReceiverAddress));
    peer.channel = kEspNowChannel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    error = esp_now_add_peer(&peer);
  }
  if (error != ESP_OK) {
    Count(espnow_radio_init_errors);
    __atomic_store_n(&espnow_last_error, (int32_t)error, __ATOMIC_RELAXED);
    if (initialized) {
      esp_now_unregister_send_cb();
      esp_now_unregister_recv_cb();
      esp_now_deinit();
    }
    return false;
  }
  __atomic_store_n(&espnow_radio_ready, 1U, __ATOMIC_RELEASE);
  return true;
}

// Only the radio task consumes completions. A late callback after a frame
// timeout still retires its one packet before any later frame can submit one.
void ObserveEspNowDuration(uint32_t &last, uint32_t &maximum, uint32_t elapsed) {
  __atomic_store_n(&last, elapsed, __ATOMIC_RELAXED);
  if (elapsed > __atomic_load_n(&maximum, __ATOMIC_RELAXED))
    __atomic_store_n(&maximum, elapsed, __ATOMIC_RELAXED);
}

bool AbortEspNowSnapshot(EspNowAbortStage stage) {
  __atomic_store_n(&espnow_last_fragment_index, espnow_active_fragment, __ATOMIC_RELAXED);
  __atomic_store_n(&espnow_last_abort_stage, (uint32_t)stage, __ATOMIC_RELAXED);
  return false;
}

uint32_t ConsumeEspNowCompletion() {
  const uint32_t state = __atomic_load_n(&espnow_send_state, __ATOMIC_ACQUIRE);
  if (state == kSendSucceeded || state == kSendFailed) {
    const uint32_t completed = __atomic_load_n(&espnow_callback_ms, __ATOMIC_RELAXED);
    ObserveEspNowDuration(espnow_packet_callback_last_ms, espnow_packet_callback_max_ms,
                         (uint32_t)(completed - espnow_submitted_ms));
    ObserveEspNowDuration(espnow_callback_consume_last_ms, espnow_callback_consume_max_ms,
                         (uint32_t)(millis() - completed));
    if (state == kSendSucceeded) {
      Count(espnow_packets_sent);
    } else {
      Count(espnow_packets_failed);
      __atomic_store_n(&espnow_last_error, (int32_t)ESP_FAIL, __ATOMIC_RELAXED);
    }
    if (espnow_pending_kind == AcLidarRadio::kPacketKind) {
      const uint32_t callback_span = (uint32_t)(completed - espnow_submitted_ms);
      if (callback_span > __atomic_load_n(&lidar_callback_max_ms, __ATOMIC_RELAXED))
        __atomic_store_n(&lidar_callback_max_ms, callback_span, __ATOMIC_RELAXED);
      if (state == kSendSucceeded) Count(lidar_packets_sent);
      else Count(lidar_packets_failed);
      if (lidar_tx.active && lidar_tx.pending) {
        lidar_tx.pending = false;
        if (state == kSendSucceeded) {
          if (++lidar_tx.fragment == lidar_tx.count) {
            lidar_tx.active = false; Count(lidar_publications_sent);
          }
        } else {
          lidar_tx.active = false; Count(lidar_publications_dropped);
        }
      }
    }
    espnow_pending_kind = 1U;
    __atomic_store_n(&espnow_send_state, (uint32_t)kSendIdle, __ATOMIC_RELEASE);
  }
  return state;
}

bool EspNowBudgetExpired(uint32_t started) {
  return (uint32_t)(millis() - started) >= kEspNowTransferBudgetMs;
}

bool SendEspNowSnapshot(const char *payload, size_t length, uint32_t sequence, uint32_t started) {
  // A timed-out packet cannot be cancelled or distinguished from another
  // packet in the SDK callback. Quarantine transmission until it completes.
  if (__atomic_load_n(&espnow_send_state, __ATOMIC_ACQUIRE) != kSendIdle)
    return AbortEspNowSnapshot(kAbortPendingPrevious);
  const uint8_t count = AcEspNow::FragmentCount(length);
  if (!count) return AbortEspNowSnapshot(kAbortEncode);
  const uint32_t crc = AcEspNow::Crc32(payload, length);
  uint8_t packet[AcEspNow::kMaxPacketBytes];
  for (uint8_t index = 0; index < count; ++index) {
    espnow_active_fragment = index;
    if (EspNowBudgetExpired(started)) return AbortEspNowSnapshot(kAbortBudgetBeforeSend);
    const size_t packet_length = AcEspNow::Encode(packet, sizeof(packet),
        espnow_session, sequence, payload, length, crc, index);
    if (!packet_length) return AbortEspNowSnapshot(kAbortEncode);
    if (EspNowBudgetExpired(started)) return AbortEspNowSnapshot(kAbortBudgetBeforeSend);
    espnow_submitted_ms = millis();
    espnow_pending_kind = 1U;
    __atomic_store_n(&espnow_send_state, (uint32_t)kSendPending, __ATOMIC_RELEASE);
    const uint32_t send_call_started = millis();
    const esp_err_t error = esp_now_send(kControlReceiverAddress, packet, packet_length);
    ObserveEspNowDuration(espnow_send_call_last_ms, espnow_send_call_max_ms,
                         (uint32_t)(millis() - send_call_started));
    if (error != ESP_OK) {
      __atomic_store_n(&espnow_send_state, (uint32_t)kSendIdle, __ATOMIC_RELEASE);
      __atomic_store_n(&espnow_last_error, (int32_t)error, __ATOMIC_RELAXED);
      Count(espnow_packets_failed);
      return AbortEspNowSnapshot(kAbortSendApi);
    }
    for (;;) {
      const uint32_t state = ConsumeEspNowCompletion();
      if (state == kSendFailed) return AbortEspNowSnapshot(kAbortCallbackFailed);
      if (state == kSendSucceeded) {
        // Let the high-priority callback return before the next submission.
        vTaskDelay(1);
        break;
      }
      if (EspNowBudgetExpired(started)) {
        Count(espnow_callback_timeouts);
        __atomic_store_n(&espnow_last_error, (int32_t)ESP_ERR_TIMEOUT, __ATOMIC_RELAXED);
        // Leave kSendPending intact: no new packet until the late callback.
        return AbortEspNowSnapshot(kAbortCallbackTimeout);
      }
      vTaskDelay(1);
    }
  }
  return EspNowBudgetExpired(started) ? AbortEspNowSnapshot(kAbortBudgetAfterCompletion) : true;
}

void ExpireLidarTransmission(uint32_t now) {
  if (lidar_tx.active && now - lidar_tx.started_ms >= AcLidarRadio::kAssemblyTimeoutMs) {
    lidar_tx.active = lidar_tx.pending = false;
    Count(lidar_publications_dropped);
    // The SDK callback still owns any pending packet. Keep the global sender
    // quarantined until that callback arrives; never reuse a late completion.
  }
}

void PumpLidarTransmission(uint32_t now, bool sensor_interval_allowed) {
  ExpireLidarTransmission(now);
  if (!sensor_interval_allowed ||
      __atomic_load_n(&espnow_send_state, __ATOMIC_ACQUIRE) != kSendIdle) return;
  if (!lidar_tx.active) {
    AcLidarRadio::Payload value;
    uint32_t selected_generation = 0U;
    bool selected = false;
    portENTER_CRITICAL(&lidar_mux);
    const bool new_status = lidar_relay.StatusGeneration() != lidar_status_generation;
    const bool new_cloud = lidar_relay.CloudGeneration() != lidar_cloud_generation;
    if (new_status && (!lidar_was_status || !new_cloud)) {
      selected = lidar_relay.CopyStatus(&value, now);
      if (selected) selected_generation = lidar_relay.StatusGeneration();
    }
    if (!selected && new_cloud) {
      selected = lidar_relay.CopyCloud(&value, now);
      if (selected) selected_generation = lidar_relay.CloudGeneration();
    }
    if (!selected && new_status) {
      selected = lidar_relay.CopyStatus(&value, now);
      if (selected) selected_generation = lidar_relay.StatusGeneration();
    }
    portEXIT_CRITICAL(&lidar_mux);
    if (!selected) return;
    lidar_was_status = value.kind == AcLidarRadio::kStatus;
    if (lidar_was_status) lidar_status_generation = selected_generation;
    else lidar_cloud_generation = selected_generation;
    lidar_tx.length = lidar_was_status ?
        AcLidarRadio::EncodeStatus(lidar_tx.body, sizeof(lidar_tx.body), value.status, value.age_ms) :
        AcLidarRadio::EncodeScan(lidar_tx.body, sizeof(lidar_tx.body), value.cloud, value.age_ms, value.pose_age_ms);
    if (!lidar_tx.length) { Count(lidar_publications_dropped); return; }
    lidar_tx.crc = AcEspNow::Crc32(lidar_tx.body, lidar_tx.length);
    lidar_tx.sequence = ++lidar_publication_sequence;
    lidar_tx.fragment = 0U;
    lidar_tx.count = AcEspNow::FragmentCount(lidar_tx.length);
    lidar_tx.started_ms = now;
    lidar_tx.active = true; lidar_tx.pending = false;
  }
  if (lidar_tx.pending) return;
  uint8_t packet[AcEspNow::kMaxPacketBytes];
  size_t length = AcEspNow::Encode(packet, sizeof(packet), espnow_session,
      lidar_tx.sequence, lidar_tx.body, lidar_tx.length, lidar_tx.crc,
      lidar_tx.fragment, AcLidarRadio::kPacketKind);
  if (!length) { lidar_tx.active = false; Count(lidar_publications_dropped); return; }
  espnow_submitted_ms = millis();
  espnow_pending_kind = AcLidarRadio::kPacketKind;
  __atomic_store_n(&espnow_send_state, (uint32_t)kSendPending, __ATOMIC_RELEASE);
  lidar_tx.pending = true;
  const esp_err_t error = esp_now_send(kControlReceiverAddress, packet, length);
  if (error != ESP_OK) {
    __atomic_store_n(&espnow_send_state, (uint32_t)kSendIdle, __ATOMIC_RELEASE);
    espnow_pending_kind = 1U;
    lidar_tx.active = lidar_tx.pending = false;
    Count(lidar_packets_failed); Count(lidar_publications_dropped);
  }
}

void NetworkTask(void *) {
  if (!EarlyInitialize()) {
    __atomic_store_n(&network_state, 2, __ATOMIC_RELEASE);
    vTaskDelete(nullptr); return;
  }
  __atomic_store_n(&network_state, 1, __ATOMIC_RELEASE);
  AcarEspNowFamilies::Schedule schedule;
  LidarRadioPriority priority;
  uint32_t sequence = 0;
  for (;;) {
    ConsumeEspNowCompletion();
    const uint32_t now = millis();
    __atomic_store_n(&publisher_stack_hwm_bytes,
        (uint32_t)uxTaskGetStackHighWaterMark(nullptr), __ATOMIC_RELAXED);
    uint32_t route_generation;
    portENTER_CRITICAL(&snapshot_mux); route_generation = shared.route_generation; portEXIT_CRITICAL(&snapshot_mux);
    AcarEspNowFamilies::Family family;
    const bool sensor_packet_pending = espnow_pending_kind == AcLidarRadio::kPacketKind &&
        __atomic_load_n(&espnow_send_state, __ATOMIC_ACQUIRE) != kSendIdle;
    const bool normal_allowed = priority.NormalAllowed(now, sensor_packet_pending);
    __atomic_store_n(&lidar_core_deferrals, priority.Deferrals(), __ATOMIC_RELAXED);
    __atomic_store_n(&lidar_core_deferral_max_ms, priority.MaximumDeferralMs(), __ATOMIC_RELAXED);
    if (normal_allowed && schedule.Take(now, route_generation, &family)) {
      priority.NormalTaken(now);
      ++sequence;
      size_t length = 0;
      bool ready = false;
      if (__atomic_load_n(&espnow_send_state, __ATOMIC_ACQUIRE) == kSendIdle)
        espnow_active_fragment = UINT32_MAX;
      // Format exactly one current copy; there is no queued/history payload.
      size_t full_length = 0;
      bool formatted = FormatPayload(full_length, ready, true) &&
          AcarEspNowFamilies::Select(json_buffer, full_length, family,
              family_buffer, sizeof(family_buffer), &length);
      if (formatted && family == AcarEspNowFamilies::Family::Status) {
        const TransportStats sensor_stats = GetTransportStats();
        // Counters are observations, outside the coherent wheel snapshot.
        --length;
        formatted = Append(family_buffer, sizeof(family_buffer), length,
            ",\"radio\":{\"family_sent\":[%lu,%lu,%lu,%lu],\"family_aborted\":[%lu,%lu,%lu,%lu],"
            "\"packets_sent\":%lu,\"packets_failed\":%lu,\"callback_timeouts\":%lu,"
            "\"frame_last_ms\":%lu,\"frame_max_ms\":%lu,\"callback_max_ms\":%lu,"
            "\"abort_stage\":%lu,\"last_fragment\":%lu,"
            "\"lidar_uart_completed\":%lu,\"lidar_uart_rejected\":%lu,\"lidar_uart_expired\":%lu,"
            "\"lidar_uart_superseded\":%lu,\"lidar_sent\":%lu,\"lidar_dropped\":%lu,"
            "\"lidar_packets_sent\":%lu,\"lidar_packets_failed\":%lu,"
            "\"lidar_core_deferrals\":%lu,\"lidar_core_deferral_max_ms\":%lu,\"lidar_callback_max_ms\":%lu,"
            "\"lidar_uart_backlogs\":%lu}}",
            (unsigned long)__atomic_load_n(&family_sent[0], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_sent[1], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_sent[2], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_sent[3], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_aborted[0], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_aborted[1], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_aborted[2], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&family_aborted[3], __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_packets_sent, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_packets_failed, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_callback_timeouts, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_frame_duration_last_ms, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_frame_duration_max_ms, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_packet_callback_max_ms, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_last_abort_stage, __ATOMIC_RELAXED),
            (unsigned long)__atomic_load_n(&espnow_last_fragment_index, __ATOMIC_RELAXED),
            (unsigned long)sensor_stats.lidar_clouds_completed,
            (unsigned long)sensor_stats.lidar_uart_rejected,
            (unsigned long)sensor_stats.lidar_uart_expired,
            (unsigned long)sensor_stats.lidar_uart_superseded,
            (unsigned long)sensor_stats.lidar_publications_sent,
            (unsigned long)sensor_stats.lidar_publications_dropped,
            (unsigned long)sensor_stats.lidar_packets_sent,
            (unsigned long)sensor_stats.lidar_packets_failed,
            (unsigned long)sensor_stats.lidar_core_deferrals,
            (unsigned long)sensor_stats.lidar_core_deferral_max_ms,
            (unsigned long)sensor_stats.lidar_callback_max_ms,
            (unsigned long)sensor_stats.lidar_uart_backlogs);
      }
      if (!formatted) AbortEspNowSnapshot(kAbortFormat);
      const bool sent = formatted && SendEspNowSnapshot(family_buffer, length, sequence, now);
      if (sent && ready && family == AcarEspNowFamilies::Family::Core) RememberControlEcho(millis());
      ObserveEspNowDuration(espnow_frame_duration_last_ms, espnow_frame_duration_max_ms,
                           (uint32_t)(millis() - now));
      if (sent) {
        Count(espnow_snapshots_sent);
        Count(family_sent[(unsigned)family]);
      } else {
        Count(espnow_snapshots_aborted);
        Count(family_aborted[(unsigned)family]);
      }
    }
    // Normal families retain their exact schedule. LiDAR gets only the free
    // interval and submits one nonblocking packet per pass, never a burst in
    // the Bluetooth/control loop and never a backlog of historical scans.
    const uint32_t after_normal = millis();
    PumpLidarTransmission(after_normal, priority.SensorAllowed(after_normal));
    vTaskDelay(pdMS_TO_TICKS(lidar_tx.active ? 1U : 20U));
  }
}
#endif
}
TransportStats GetTransportStats() {
  TransportStats stats = {};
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
  stats.espnow_snapshots_sent = __atomic_load_n(&espnow_snapshots_sent, __ATOMIC_RELAXED);
  stats.espnow_snapshots_aborted = __atomic_load_n(&espnow_snapshots_aborted, __ATOMIC_RELAXED);
  stats.espnow_packets_sent = __atomic_load_n(&espnow_packets_sent, __ATOMIC_RELAXED);
  stats.espnow_packets_failed = __atomic_load_n(&espnow_packets_failed, __ATOMIC_RELAXED);
  stats.espnow_callback_timeouts = __atomic_load_n(&espnow_callback_timeouts, __ATOMIC_RELAXED);
  stats.espnow_radio_init_attempts = __atomic_load_n(&espnow_radio_init_attempts, __ATOMIC_RELAXED);
  stats.espnow_radio_init_errors = __atomic_load_n(&espnow_radio_init_errors, __ATOMIC_RELAXED);
  stats.espnow_radio_ready = __atomic_load_n(&espnow_radio_ready, __ATOMIC_RELAXED);
  stats.espnow_last_error = __atomic_load_n(&espnow_last_error, __ATOMIC_RELAXED);
  stats.publisher_stack_hwm_bytes = __atomic_load_n(&publisher_stack_hwm_bytes, __ATOMIC_RELAXED);
  stats.espnow_ps_mode = __atomic_load_n(&espnow_ps_mode, __ATOMIC_RELAXED);
  stats.espnow_wifi_mode = __atomic_load_n(&espnow_wifi_mode, __ATOMIC_RELAXED);
  stats.espnow_channel = __atomic_load_n(&espnow_channel, __ATOMIC_RELAXED);
  stats.espnow_config_errors = __atomic_load_n(&espnow_config_errors, __ATOMIC_RELAXED);
  stats.espnow_config_result = __atomic_load_n(&espnow_config_result, __ATOMIC_RELAXED);
  stats.espnow_packet_callback_last_ms = __atomic_load_n(&espnow_packet_callback_last_ms, __ATOMIC_RELAXED);
  stats.espnow_packet_callback_max_ms = __atomic_load_n(&espnow_packet_callback_max_ms, __ATOMIC_RELAXED);
  stats.espnow_send_call_last_ms = __atomic_load_n(&espnow_send_call_last_ms, __ATOMIC_RELAXED);
  stats.espnow_send_call_max_ms = __atomic_load_n(&espnow_send_call_max_ms, __ATOMIC_RELAXED);
  stats.espnow_callback_consume_last_ms = __atomic_load_n(&espnow_callback_consume_last_ms, __ATOMIC_RELAXED);
  stats.espnow_callback_consume_max_ms = __atomic_load_n(&espnow_callback_consume_max_ms, __ATOMIC_RELAXED);
  stats.espnow_frame_duration_last_ms = __atomic_load_n(&espnow_frame_duration_last_ms, __ATOMIC_RELAXED);
  stats.espnow_frame_duration_max_ms = __atomic_load_n(&espnow_frame_duration_max_ms, __ATOMIC_RELAXED);
  stats.espnow_last_abort_stage = __atomic_load_n(&espnow_last_abort_stage, __ATOMIC_RELAXED);
  stats.espnow_last_fragment_index = __atomic_load_n(&espnow_last_fragment_index, __ATOMIC_RELAXED);
#if ACAR_ESPNOW_TELEMETRY
  stats.espnow_packet_pending = __atomic_load_n(&espnow_send_state, __ATOMIC_ACQUIRE) == kSendPending;
  portENTER_CRITICAL(&lidar_mux);
  stats.lidar_clouds_completed = lidar_relay.Completed();
  stats.lidar_uart_rejected = lidar_relay.Rejected();
  stats.lidar_uart_expired = lidar_relay.Expired();
  stats.lidar_uart_superseded = lidar_relay.Superseded();
  portEXIT_CRITICAL(&lidar_mux);
  stats.lidar_publications_sent = __atomic_load_n(&lidar_publications_sent, __ATOMIC_RELAXED);
  stats.lidar_publications_dropped = __atomic_load_n(&lidar_publications_dropped, __ATOMIC_RELAXED);
  stats.lidar_packets_sent = __atomic_load_n(&lidar_packets_sent, __ATOMIC_RELAXED);
  stats.lidar_packets_failed = __atomic_load_n(&lidar_packets_failed, __ATOMIC_RELAXED);
  stats.lidar_core_deferrals = __atomic_load_n(&lidar_core_deferrals, __ATOMIC_RELAXED);
  stats.lidar_core_deferral_max_ms = __atomic_load_n(&lidar_core_deferral_max_ms, __ATOMIC_RELAXED);
  stats.lidar_callback_max_ms = __atomic_load_n(&lidar_callback_max_ms, __ATOMIC_RELAXED);
  stats.lidar_uart_backlogs = __atomic_load_n(&lidar_uart_backlogs, __ATOMIC_RELAXED);
#else
  stats.espnow_packet_pending = 0;
#endif
  return stats;
}
bool EarlyInitialize() {
  if (early_attempted) return early_ready;
  early_attempted = true;
  // Use Arduino's dynamic-buffer profile. Reserving all Wi-Fi TX buffers at
  // boot left no malloc-capable 3732-byte block for a BTstack connection.
  // Existing socket limits, queue bounds and deadlines still limit traffic.
  WiFi.persistent(false); WiFi.useStaticBuffers(false);
#if ACAR_ESPNOW_TELEMETRY
  early_ready = InitializeEspNow();
  return early_ready;
#else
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
#endif
}
bool Begin(uint32_t session) {
  portENTER_CRITICAL(&snapshot_mux); shared.session = session; portEXIT_CRITICAL(&snapshot_mux);
#if ACAR_ESPNOW_TELEMETRY
  espnow_session = session;
  // FormatPayload previously ran on HTTPD's 8 KiB stack, not its publisher.
  if (xTaskCreatePinnedToCore(NetworkTask, "acar-espnow", 8192, nullptr, 0, nullptr, 1) != pdPASS) return false;
#else
  if (xTaskCreatePinnedToCore(NetworkTask, "acar-wifi", 4096, nullptr, 0, nullptr, 1) != pdPASS) return false;
#endif
  uint32_t started = millis();
  while (__atomic_load_n(&network_state, __ATOMIC_ACQUIRE) == 0 && millis() - started < 3000) delay(10);
  bool ready = __atomic_load_n(&network_state, __ATOMIC_ACQUIRE) == 1;
  // Console output belongs to setup/main, never to the network task: sharing
  // HardwareSerial's unbounded mutex would couple a slow log to manual control.
  if (ready) {
#if ACAR_ESPNOW_TELEMETRY
    Serial.printf("event=espnow_sender_ready transport=espnow channel=%u reset=%u control=bounded_C1\n",
        (unsigned)kEspNowChannel, (unsigned)esp_reset_reason());
#else
    Serial.printf("event=wifi_server_ready profile=%s ip=%s reset=%u telemetry=read_only heap=%u\n",
        station_profile ? "sta" : "ap", (station_profile ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str(),
        (unsigned)esp_reset_reason(), ESP.getFreeHeap());
#endif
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
  shared.have_autonomy = false;
  shared.have_remote_ack = false;
  shared.path.Invalidate();
  shared.route.Invalidate();
  ++shared.route_generation;
  portEXIT_CRITICAL(&snapshot_mux);
#if ACAR_ESPNOW_TELEMETRY
  portENTER_CRITICAL(&control_mux);
  memset(control_echoes, 0, sizeof(control_echoes));
  control_packet_waiting = false;
  portEXIT_CRITICAL(&control_mux);
  portENTER_CRITICAL(&lidar_mux);
  lidar_relay.Invalidate();
  portEXIT_CRITICAL(&lidar_mux);
#endif
}

void UpdateLidarClock(uint32_t uptime, uint32_t received_ms) {
#if ACAR_ESPNOW_TELEMETRY
  portENTER_CRITICAL(&lidar_mux);
  lidar_relay.Clock(uptime, received_ms);
  portEXIT_CRITICAL(&lidar_mux);
#else
  (void)uptime; (void)received_ms;
#endif
}
void InvalidateLidarRx() {
#if ACAR_ESPNOW_TELEMETRY
  portENTER_CRITICAL(&lidar_mux);
  lidar_relay.Invalidate();
  portEXIT_CRITICAL(&lidar_mux);
  Count(lidar_uart_backlogs);
#endif
}
void UpdateLidarStatus(const char *wire, size_t length, uint32_t received_ms) {
#if ACAR_ESPNOW_TELEMETRY
  AcLidarStatus status;
  if (!AcLidar_ParseStatus(wire, length, &status)) return;
  portENTER_CRITICAL(&lidar_mux);
  lidar_relay.Status(status, received_ms);
  portEXIT_CRITICAL(&lidar_mux);
#else
  (void)wire; (void)length; (void)received_ms;
#endif
}
void UpdateLidarPart(const char *wire, size_t length, uint32_t received_ms) {
#if ACAR_ESPNOW_TELEMETRY
  AcLidarPart part;
  if (!AcLidar_ParsePart(wire, length, &part)) return;
  portENTER_CRITICAL(&lidar_mux);
  lidar_relay.Part(part, received_ms);
  portEXIT_CRITICAL(&lidar_mux);
#else
  (void)wire; (void)length; (void)received_ms;
#endif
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
bool TakeCommand(AcControlCommand *command, uint32_t *received_ms) {
#if ACAR_ESPNOW_TELEMETRY
  if (!command || !received_ms) return false;
  ControlPacket packet;
  portENTER_CRITICAL(&control_mux);
  bool waiting = control_packet_waiting;
  if (waiting) { packet = control_packet; control_packet_waiting = false; }
  portEXIT_CRITICAL(&control_mux);
  if (!waiting || !AcControl_ParseCommand(packet.data, packet.length, command)) return false;
  uint32_t car_session, boot_id;
  portENTER_CRITICAL(&snapshot_mux);
  car_session = shared.session; boot_id = shared.have_diagnostic ? shared.diagnostic.boot_id : 0;
  portEXIT_CRITICAL(&snapshot_mux);
  uint32_t now = millis(), status = AC_CONTROL_OK;
  if (command->car_session != car_session || command->boot_id != boot_id) status = AC_CONTROL_IDENTITY;
  else if (now - packet.received_ms >= 150U) status = AC_CONTROL_STALE;
  else if (AcControlEchoPolicy::RequiresFreshTelemetry(command->op)) {
    bool fresh = false;
    portENTER_CRITICAL(&control_mux);
    for (const ControlEcho &echo : control_echoes) {
      if (echo.boot_id == boot_id && echo.sequence == command->telemetry_sequence &&
          now - echo.published_ms < AC_CONTROL_ECHO_MAX_AGE_MS &&
          now - echo.source_ms < AC_CONTROL_ECHO_MAX_AGE_MS) fresh = true;
    }
    portEXIT_CRITICAL(&control_mux);
    if (!fresh) status = AC_CONTROL_STALE;
  }
  if (status != AC_CONTROL_OK) {
    UpdateRemoteAck({command->client_session,command->request,command->op,status,boot_id,0},now);
    return false;
  }
  *received_ms = packet.received_ms; return true;
#else
  (void)command; (void)received_ms; return false;
#endif
}
void UpdateRemoteAck(const AcControlAck &ack, uint32_t now) {
  char wire[AC_CONTROL_FRAME_BYTES];
  if (ack.op == AC_CONTROL_HEARTBEAT || !AcControl_FormatAck(wire, sizeof(wire), &ack)) return;
  portENTER_CRITICAL(&snapshot_mux);
  shared.remote_ack = ack; shared.remote_ack_ms = now; shared.have_remote_ack = true;
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdateAutonomy(const char *wire, size_t length, uint32_t now) {
  AcControlNavigation value;
  if (!AcControl_ParseNavigation(wire, length, &value)) return;
  portENTER_CRITICAL(&snapshot_mux);
  if (shared.path.ObserveOrigin(value,now)) {
    shared.autonomy = value; shared.autonomy_ms = now; shared.have_autonomy = true;
  }
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdatePath(const char *wire, size_t length, uint32_t now) {
  AcControlPath value;
  if (!AcControl_ParsePath(wire,length,&value)) return;
  portENTER_CRITICAL(&snapshot_mux);
  (void)shared.path.Accept(value,now);
  portEXIT_CRITICAL(&snapshot_mux);
}
void UpdateRoute(const RouteSnapshot &route) {
  portENTER_CRITICAL(&snapshot_mux);
  bool changed = shared.route.Have() != route.Have();
  if (shared.route.Have() && route.Have()) {
    const AcRouteMeta &a = shared.route.Meta(), &b = route.Meta();
    changed = a.boot_id != b.boot_id || a.frame_seq != b.frame_seq ||
        a.revision != b.revision || a.count != b.count || a.checksum32 != b.checksum32;
  }
  if (changed) ++shared.route_generation;
  shared.route=route;
  portEXIT_CRITICAL(&snapshot_mux);
}
}
