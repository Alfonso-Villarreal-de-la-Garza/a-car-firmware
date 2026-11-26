#ifndef ACAR_WIFI_TELEMETRY_H
#define ACAR_WIFI_TELEMETRY_H

#include <AcTelemetryProtocol.h>
#include <AcDiagnosticProtocol.h>
#include "NavigationCapture.h"
#include "ImuSnapshot.h"

namespace WifiTelemetry {
struct ManualState {
  bool connected, ble_guard;
  uint8_t permission;
  uint32_t stm_state, faults, valid, reason, ack_age;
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
}

#endif
