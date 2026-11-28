#include <assert.h>
#include <stdio.h>
#include "../RemoteAutonomyGate.h"

int main() {
  RemoteAutonomyGate gate;
  AcControlCommand start = {7,20,8,9,5,AC_CONTROL_NAV_START,0,1000,100,0};
  AcControlCommand beat = start; beat.request = 21; beat.op = AC_CONTROL_HEARTBEAT;
  AcControlNavigation prior = {}; prior.boot_id = 9; prior.state = AC_CONTROL_NAV_COMPLETE;
  assert(!gate.HeartbeatAllowed(beat,100,true,true,100));
  gate.Begin(start,100);
  assert(!gate.ObserveNavigation(prior)); // previous trial's terminal N1 in UART
  assert(gate.State() == RemoteAutonomyGate::PENDING);
  assert(gate.HeartbeatAllowed(beat,200,true,true,50));
  // Wheel source may be older than 600 ms; HB uses bound owner + physical/N1
  // supervision and can only renew an already requested STM32 lease.
  assert(gate.HeartbeatAllowed(beat,800,true,true,0));
  AcControlCommand stranger = beat; stranger.client_session = 88;
  assert(!gate.HeartbeatAllowed(stranger,200,true,true,200));
  stranger = beat; stranger.boot_id = 10;
  assert(!gate.HeartbeatAllowed(stranger,200,true,true,200));
  assert(gate.MustStop(850,true,true,850));
  AcControlAck ack = {7,20,AC_CONTROL_NAV_START,AC_CONTROL_OK,9,0};
  assert(!gate.ObserveAck(ack));
  prior.state = AC_CONTROL_NAV_RUNNING;
  assert(!gate.ObserveNavigation(prior));
  assert(gate.State() == RemoteAutonomyGate::RUNNING);
  assert(gate.HeartbeatAllowed(beat,900,true,true,800));
  assert(!gate.HeartbeatAllowed(beat,1300,true,true,800));
  assert(!gate.HeartbeatAllowed(beat,900,false,true,800));
  prior.state = AC_CONTROL_NAV_COMPLETE;
  assert(gate.ObserveNavigation(prior)); gate.Revoke();
  assert(!gate.HeartbeatAllowed(beat,910,true,true,910));
  gate.Begin(start,1000); prior.state = AC_CONTROL_NAV_STOPPED;
  assert(!gate.ObserveNavigation(prior));
  ack.status = AC_CONTROL_GUARD; assert(gate.ObserveAck(ack)); gate.Revoke();
  gate.Begin(start,2000); ack.status = AC_CONTROL_OK;
  assert(!gate.ObserveAck(ack));
  assert(gate.ObserveNavigation(prior)); // correlated accepted trial stopped
  puts("remote autonomy ownership, pending N1 race and bounded heartbeat tests passed");
}
