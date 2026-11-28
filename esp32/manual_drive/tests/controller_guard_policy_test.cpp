#include "../ControllerGuardPolicy.h"
#include "../ControllerHoldRequest.h"
#include "../PathStartRequest.h"
#include "../RemoteAutonomyGate.h"
#include <assert.h>
#include <stdio.h>

static ControllerGuardEvidence Evidence(uint32_t tick) {
  return {true,true,true,true,tick,42U};
}
static ManualDriveInput Centered() { return {0,0,false,false,false,false}; }

static void TestIdleMenuAndClear() {
  ManualDriveInput input=Centered();
  ControllerHoldRequest menu,clear;
  // The last real HID event was at t=10. It is deliberately never advanced.
  const uint32_t last_hid_event=10U;
  auto e=Evidence(10000U);
  assert(10000U-last_hid_event>10000U-20U);
  assert(menu.Poll(false,ControllerGuard_GestureReady(10000U,e,input,true),10000U,2000U)==ControllerHoldRequest::NONE);
  assert(menu.Poll(true,ControllerGuard_GestureReady(10050U,e,input,true),10050U,2000U)==ControllerHoldRequest::BEGIN);
  for(uint32_t now=10100U;now<=12000U;now+=50U) {
    e.bt_loop_ms=now;
    assert(e.input_sequence==42U);
    assert(menu.Poll(true,ControllerGuard_GestureReady(now,e,input,true),now,2000U)==ControllerHoldRequest::NONE);
  }
  e.bt_loop_ms=12050U;
  assert(menu.Poll(true,ControllerGuard_GestureReady(12050U,e,input,true),12050U,2000U)==ControllerHoldRequest::FIRE);
  assert(ControllerGuard_CommandInput('K',e.input_sequence,e.bt_loop_ms)==42U);
  assert(clear.Poll(false,true,12050U,1000U)==ControllerHoldRequest::NONE);
  assert(clear.Poll(true,true,12100U,1000U)==ControllerHoldRequest::BEGIN);
  assert(clear.Poll(true,true,13100U,1000U)==ControllerHoldRequest::FIRE);
}

static void TestIdleAutonomyAndTokens() {
  ManualDriveInput input=Centered();
  RemoteAutonomyGate gate;
  auto e=Evidence(20000U);
  assert(ControllerGuard_AutoReady(20000U,e,input,false,false,false));
  const uint32_t p_input=ControllerGuard_CommandInput('P',e.input_sequence,e.bt_loop_ms);
  assert(p_input==20000U);
  gate.BeginController(3U,4U,5U,6U,20000U);
  uint32_t last_token=p_input;
  for(uint32_t now=20050U;now<=20600U;now+=50U) {
    e.bt_loop_ms=now;
    const bool safe=ControllerGuard_AutoReady(now,e,input,false,false,false);
    assert(safe&&!gate.MustStop(now,safe,false,0));
    uint32_t token=ControllerGuard_CommandInput('G',e.input_sequence,e.bt_loop_ms);
    assert(AcManual_SequenceNewer(token,last_token));
    AcManualCommand command={3U,now,token,6U,'G',0,0},decoded={};
    char wire[AC_MANUAL_FRAME_BYTES];
    size_t length=AcManual_FormatCommand(wire,sizeof(wire),&command);
    assert(length&&AcManual_ParseCommand(wire,length,&decoded)&&decoded.input==token);
    last_token=token;
  }
  assert(e.input_sequence==42U); // No synthetic HID events.
  const char event_ops[]={'A','D','X','C','K','H'};
  for(char op:event_ops)assert(ControllerGuard_CommandInput(op,42U,30000U)==42U);
  assert(AcManual_SequenceNewer(25U,UINT32_MAX-24U));
  e.bt_loop_ms=UINT32_MAX-24U;
  assert(ControllerGuard_Ready(25U,e)); // Unsigned clock wrap stays bounded.
}

static void TestUnsafeAndReleaseBarriers() {
  ManualDriveInput input=Centered();
  auto e=Evidence(1000U);
  assert(ControllerGuard_Ready(1200U,e));
  assert(!ControllerGuard_Ready(1201U,e)); // BT task frozen, independent of HID.
  e=Evidence(2000U);e.link_safe=false;assert(!ControllerGuard_Ready(2000U,e));
  e=Evidence(2000U);e.ack_healthy=false;assert(!ControllerGuard_Ready(2000U,e));
  e=Evidence(2000U);e.connected=false;assert(!ControllerGuard_Ready(2000U,e));
  e=Evidence(2000U);e.has_input=false;assert(!ControllerGuard_Ready(2000U,e));
  e=Evidence(2000U);e.input_sequence=0;assert(!ControllerGuard_Ready(2000U,e));
  e=Evidence(2000U);
  input.b=true;assert(!ControllerGuard_GestureReady(2000U,e,input,true));
  input=Centered();input.a=true;assert(!ControllerGuard_AutoReady(2000U,e,input,false,false,false));
  input=Centered();input.x=100;assert(!ControllerGuard_AutoReady(2000U,e,input,false,false,false));
  input=Centered();
  assert(!ControllerGuard_AutoReady(2000U,e,input,true,false,false));
  assert(!ControllerGuard_AutoReady(2000U,e,input,false,true,false));
  assert(!ControllerGuard_AutoReady(2000U,e,input,false,false,true));
  assert(!ControllerGuard_GestureReady(2000U,e,input,false));
  ControllerHoldRequest menu;PathStartRequest lb;
  assert(menu.Poll(false,true,0,2000)==ControllerHoldRequest::NONE);
  assert(menu.Poll(true,true,1,2000)==ControllerHoldRequest::BEGIN);
  assert(!lb.Edge(false,true));assert(lb.Edge(true,true));
  // Production resets these barriers after ACK/link failure or reconnection.
  menu.Reset();lb.Reset();
  assert(menu.Poll(true,true,5000,2000)==ControllerHoldRequest::NONE);
  assert(menu.Poll(true,true,10000,2000)==ControllerHoldRequest::NONE);
  assert(!lb.Edge(true,true));
  assert(menu.Poll(false,true,10001,2000)==ControllerHoldRequest::NONE);
  assert(menu.Poll(true,true,10002,2000)==ControllerHoldRequest::BEGIN);
  assert(!lb.Edge(false,true));assert(lb.Edge(true,true));
  RemoteAutonomyGate gate;gate.BeginController(3,4,5,6,2000);
  e=Evidence(2000);
  assert(gate.MustStop(2201,ControllerGuard_AutoReady(2201,e,input,false,false,false),false,0));
  e=Evidence(2000);e.ack_healthy=false;
  assert(gate.MustStop(2050,ControllerGuard_AutoReady(2050,e,input,false,false,false),false,0));
  gate.Revoke();e.ack_healthy=true;e.bt_loop_ms=2050;
  assert(gate.State()==RemoteAutonomyGate::IDLE); // Healthy link does not rearm.
}

int main() {
  TestIdleMenuAndClear();TestIdleAutonomyAndTokens();TestUnsafeAndReleaseBarriers();
  puts("Controller guard: idle HID holds, BT liveness P/G, stale-link stops and release barriers passed");
}
