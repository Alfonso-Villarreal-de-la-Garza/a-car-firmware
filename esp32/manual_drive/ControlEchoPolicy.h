#ifndef ACAR_CONTROL_ECHO_POLICY_H
#define ACAR_CONTROL_ECHO_POLICY_H
#include <AcControlProtocol.h>

namespace AcControlEchoPolicy {
// Sensor STOP/RENEW cannot grant motor ownership. Identity and packet-age
// checks still precede this policy; STM32 validates the sensor owner/token.
inline bool RequiresFreshTelemetry(uint32_t operation) {
  return operation != AC_CONTROL_STOP && operation != AC_CONTROL_HEARTBEAT &&
      operation != AC_CONTROL_LIDAR_STOP && operation != AC_CONTROL_LIDAR_RENEW;
}
}
#endif
