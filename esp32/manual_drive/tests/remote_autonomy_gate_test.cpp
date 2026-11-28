#include <assert.h>
#include <stdio.h>
#include "../RemoteAutonomyGate.h"
#include "../HeadingSnapshot.h"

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
  gate.Revoke();
  AcControlCommand angle=start;angle.op=AC_CONTROL_HEADING_START;angle.a=270000;angle.b=angle.c=0;
  assert(gate.Begin(angle,3000));
  assert(!gate.Begin(angle,3700)); // An exact duplicate cannot renew the pending deadline.
  assert(gate.MustStop(3750,true,true,3750));
  AcControlAck angle_ack={7,20,AC_CONTROL_NAV_START,AC_CONTROL_OK,9,0};
  assert(!gate.ObserveAck(angle_ack));
  assert(!gate.ObserveNavigation(prior)); // A distance-start ACK cannot acknowledge angle control.
  angle_ack.op=AC_CONTROL_HEADING_START;
  assert(!gate.ObserveAck(angle_ack));
  assert(gate.ObserveNavigation(prior));gate.Revoke();
  assert(gate.Begin(angle,4000));
  assert(gate.HeartbeatAllowed(beat,4100,true,true,4100));
  stranger=beat;stranger.car_session=99;
  assert(!gate.HeartbeatAllowed(stranger,4100,true,true,4100));
  stranger=angle;stranger.client_session=99;
  assert(!gate.Begin(stranger,4100));
  angle_ack.status=AC_CONTROL_GUARD;assert(gate.ObserveAck(angle_ack));gate.Revoke();
  assert(!gate.HeartbeatAllowed(beat,4110,true,true,4110));
  assert(!gate.Begin(beat,4200));assert(gate.State()==RemoteAutonomyGate::IDLE);
  HeadingSnapshot heading;
  AcControlNavigation origin={};origin.boot_id=9;origin.frame_seq=1;
  AcControlHeading h={};h.boot_id=9;h.frame_seq=1;h.seq=1;h.time_ms=100;
  h.mode=1;h.target_mdeg=-90000;h.error_mdeg=-90000;h.kp_bits=AcControl_FloatBits(.001f);
  assert(!heading.Accept(h,100));assert(heading.ObserveOrigin(origin));
  assert(heading.Accept(h,110));assert(heading.ReceivedMs()==110);
  assert(!heading.Accept(h,500));assert(heading.ReceivedMs()==110);
  h.seq=2;h.time_ms=99;assert(!heading.Accept(h,510));
  h.time_ms=200;assert(heading.Accept(h,210));
  heading.Invalidate();assert(!heading.Have());assert(heading.ObserveOrigin(origin));
  assert(!heading.Accept(h,600)); // Invalidating the link does not revive an old report.
  origin.frame_seq=2;assert(heading.ObserveOrigin(origin));assert(!heading.Have());
  h.seq=1;h.time_ms=300;assert(!heading.Accept(h,310));
  h.frame_seq=2;assert(heading.Accept(h,310));
  origin.frame_seq=1;assert(!heading.ObserveOrigin(origin));
  origin.boot_id=10;assert(heading.ObserveOrigin(origin));
  h.boot_id=9;assert(!heading.Accept(h,400));
  origin.boot_id=9;assert(!heading.ObserveOrigin(origin));
  AcControlHeading maximum={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,1,
      -180000,-180000,-500000,-1000,-1000,0,0,0,1};
  maximum.kp_bits=AcControl_FloatBits(10);maximum.ki_bits=maximum.kd_bits=AcControl_FloatBits(3);
  char json[ACAR_HEADING_JSON_BOUND+2U];json[0]='{';json[1]='\0';size_t used=1;
  assert(HeadingSnapshot_AppendJson(json,sizeof(json),used,&maximum,UINT32_MAX));
  assert(used<=ACAR_HEADING_JSON_BOUND+1U && strstr(json,"\"heading\":{\"wire\":\"@H1,") && strstr(json,"\"age_ms\":4294967295"));
  const size_t needed=used;
  for(size_t capacity=1;capacity<=needed;++capacity) {
    memset(json,0x5a,sizeof(json));json[0]='{';size_t cursor=1;
    assert(!HeadingSnapshot_AppendJson(json,capacity,cursor,&maximum,UINT32_MAX));
    assert(cursor==1 && json[0]=='{');
    for(size_t i=capacity;i<sizeof(json);++i)assert(json[i]==0x5a);
  }
  used=0;assert(HeadingSnapshot_AppendJson(json,sizeof(json),used,nullptr,0));
  assert(strcmp(json,",\"heading\":null")==0);
  puts("remote autonomy ownership, pending N1 race and bounded heartbeat tests passed");
}
