#include <cassert>
#include <cstdio>
#include "../ControlEchoPolicy.h"

int main() {
  for (uint32_t operation=1;operation<=16;++operation) {
    const bool independent_stop_or_lease=operation==3U || operation==4U || operation==15U || operation==16U;
    assert(AcControlEchoPolicy::RequiresFreshTelemetry(operation)!=independent_stop_or_lease);
  }
  assert(AcControlEchoPolicy::RequiresFreshTelemetry(AC_CONTROL_PID));
  assert(AcControlEchoPolicy::RequiresFreshTelemetry(AC_CONTROL_NAV_START));
  assert(AcControlEchoPolicy::RequiresFreshTelemetry(AC_CONTROL_PATH_START));
  assert(AcControlEchoPolicy::RequiresFreshTelemetry(AC_CONTROL_LIDAR_START));
  assert(AcControlEchoPolicy::RequiresFreshTelemetry(0U));
  assert(AcControlEchoPolicy::RequiresFreshTelemetry(17U));
  AcControlCommand renewal={7U,2U,12U,91U,1U,AC_CONTROL_LIDAR_RENEW,0U,123U,0U,0U};
  char wire[AC_CONTROL_FRAME_BYTES];
  size_t length=AcControl_FormatCommand(wire,sizeof(wire),&renewal);
  AcControlCommand parsed={};
  assert(length && AcControl_ParseCommand(wire,length,&parsed));
  assert(!AcControlEchoPolicy::RequiresFreshTelemetry(parsed.op));
  assert(parsed.client_session==7U && parsed.boot_id==91U && parsed.a==123U);
  puts("control_echo_policy_test: PASS (only stop/sensor renewal bypass core echo; starts/gains remain guarded)");
}
