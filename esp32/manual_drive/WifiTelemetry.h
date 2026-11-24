#ifndef ACAR_WIFI_TELEMETRY_H
#define ACAR_WIFI_TELEMETRY_H

#include <AcTelemetryProtocol.h>
#include <AcDiagnosticProtocol.h>
#include "NavigationCapture.h"

namespace WifiTelemetry {
struct ManualState {
  bool connected, ble_guard;
  uint8_t permission;
  uint32_t stm_state, faults, valid, reason, ack_age;
};

bool Begin(uint32_t session);
bool EarlyInitialize();
void Publish(const AcTelemetryWheel wheels[4], uint32_t now);
void Invalidate();
void UpdateManual(const ManualState &state, uint32_t now);
void UpdateDiagnostic(const AcDiagnostic &diagnostic, uint32_t now);
void UpdateNavigation(const NavigationCaptureSnapshot &navigation, uint32_t now);
}

#endif
