#ifndef ACAR_WIFI_TELEMETRY_H
#define ACAR_WIFI_TELEMETRY_H

#include <AcTelemetryProtocol.h>
#include <AcDiagnosticProtocol.h>
#include <AcControlProtocol.h>
#include "NavigationCapture.h"
#include "ImuSnapshot.h"
#include "RouteSnapshot.h"
#include "ControllerGestureDiagnostics.h"
#include "FirmwareInfo.h"

#ifndef ACAR_ESPNOW_TELEMETRY
#define ACAR_ESPNOW_TELEMETRY 0
#endif

namespace WifiTelemetry {
constexpr unsigned FirmwareVersion(){return ACAR_ESPNOW_TELEMETRY?
    AcarFirmware::kEspNowVersion:AcarFirmware::kWifiVersion;}
struct ManualState {
  bool connected, ble_guard;
  uint8_t permission;
  uint32_t stm_state, faults, valid, reason, ack_age;
  ControllerGestureRecord pad;
};
struct TransportStats {
  uint32_t api_requests, ws_accepts, ws_rejects, ws_sends, ws_send_errors;
  uint32_t tx_timeouts, rx_timeouts, last_source_age_ms;
  uint32_t tx_errors;
  uint32_t nodelay_set, socket_config_errors;
  // Last timeout or terminal lwIP send failure; retained across successful sends.
  // Zero errno means no failed lwIP call supplied one. Length/written apply to
  // that callback, not the complete HTTP/WS response. Fields load independently.
  int32_t last_tx_errno;
  uint32_t last_tx_requested_length, last_tx_bytes_written;
  // ESP-NOW callback success is local MAC completion, not receiver delivery.
  // Aborted frames are never resumed; a late callback only retires its packet.
  uint32_t espnow_snapshots_sent, espnow_snapshots_aborted;
  uint32_t espnow_packets_sent, espnow_packets_failed, espnow_callback_timeouts;
  uint32_t espnow_radio_init_attempts, espnow_radio_init_errors, espnow_radio_ready;
  uint32_t espnow_packet_pending, publisher_stack_hwm_bytes;
  int32_t espnow_last_error;
  uint32_t espnow_ps_mode, espnow_wifi_mode, espnow_channel, espnow_config_errors;
  int32_t espnow_config_result;
  uint32_t espnow_packet_callback_last_ms, espnow_packet_callback_max_ms;
  uint32_t espnow_send_call_last_ms, espnow_send_call_max_ms;
  uint32_t espnow_callback_consume_last_ms, espnow_callback_consume_max_ms;
  uint32_t espnow_frame_duration_last_ms, espnow_frame_duration_max_ms;
  uint32_t espnow_last_abort_stage, espnow_last_fragment_index;
  uint32_t lidar_clouds_completed, lidar_uart_rejected, lidar_uart_expired, lidar_uart_superseded;
  uint32_t lidar_publications_sent, lidar_publications_dropped, lidar_packets_sent, lidar_packets_failed;
  uint32_t lidar_core_deferrals, lidar_core_deferral_max_ms, lidar_callback_max_ms;
  uint32_t lidar_uart_backlogs;
};

bool Begin(uint32_t session);
bool EarlyInitialize();
TransportStats GetTransportStats();
void Publish(const AcTelemetryWheel wheels[4], uint32_t now);
void Invalidate();
void UpdateManual(const ManualState &state, uint32_t now);
void UpdateDiagnostic(const AcDiagnostic &diagnostic, uint32_t now);
void UpdateNavigation(const NavigationCaptureSnapshot &navigation, uint32_t now);
void UpdateImu(const ImuSnapshotRecord &imu);
// Only the known USB receiver may enqueue bounded C1 frames. Consumption is
// on the Arduino loop; the radio callback never parses or touches UART.
bool TakeCommand(AcControlCommand *command, uint32_t *received_ms);
void UpdateRemoteAck(const AcControlAck &ack, uint32_t now);
void UpdateAutonomy(const char *wire, size_t length, uint32_t now);
void UpdatePath(const char *wire, size_t length, uint32_t now);
void UpdateRoute(const RouteSnapshot &route);
// Sensor data has its own bounded channel. It never renews motor permission.
void UpdateLidarClock(uint32_t uptime, uint32_t received_ms);
void InvalidateLidarRx();
void UpdateLidarStatus(const char *wire, size_t length, uint32_t received_ms);
void UpdateLidarPart(const char *wire, size_t length, uint32_t received_ms);
}

#endif
