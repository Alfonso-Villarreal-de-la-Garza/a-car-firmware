#include "../remote_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void HeadingCommands(void) {
  RemoteControlServer s={0}; RemoteControlContext x={11,22,false,true,true}; bool duplicate=false;
  AcControlCommand c={1,1,11,22,5,AC_CONTROL_HEADING_START,0,0,0,0};
  const uint32_t encoded[]={0U,180000U,360000U};
  for(unsigned i=0;i<3;++i) {
    c.request=1U+i;c.a=encoded[i];
    assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK && !duplicate);
    assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK && duplicate);
  }
  c.request++;c.a=360001U;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_RANGE);
  c.request++;c.a=180000;c.b=1;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_RANGE);
  c.request++;c.b=0;c.c=1;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_RANGE);
  c.request++;c.c=0;x.guard=false;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_GUARD);
  c.request++;x.guard=true;x.quiet=false;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_GUARD);
  c.request++;x.quiet=true;x.running=true;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_GUARD);
  c.op=AC_CONTROL_HEADING_PID;c.a=AcControl_FloatBits(10);c.b=c.c=AcControl_FloatBits(3);
  c.request++;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_BUSY);
  x.running=false;c.request++;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK);
  const float invalid[][3]={{10.01f,0,0},{0,3.01f,0},{0,0,3.01f},{-0.0f,0,0},
      {0,-.1f,0},{0,0,NAN},{INFINITY,0,0}};
  for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
    c.request++;c.a=AcControl_FloatBits(invalid[i][0]);c.b=AcControl_FloatBits(invalid[i][1]);c.c=AcControl_FloatBits(invalid[i][2]);
    assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_RANGE);
  }
  c.request++;c.a=AcControl_FloatBits(.001f);c.b=c.c=0;x.quiet=false;
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_BUSY);
  c.request++;c.wheel=1;assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_FORMAT);
  c.wheel=0;c.op=AC_CONTROL_HEARTBEAT;c.client_session=2;c.request=1;x.running=true;
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_BUSY);
}
int main(void) {
  HeadingCommands();
  RemoteControlServer s={0}; RemoteControlContext x={11,22,false,true,true}; bool duplicate=false;
  AcControlCommand c={1,1,11,22,5,AC_CONTROL_PID,0,0,0,0}; c.a=AcControl_FloatBits(.001f);
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK && !duplicate);
  RemoteControl_Reply(&s,&c,AC_CONTROL_OK,7);
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK && duplicate && s.ack.detail==7);
  c.b=AcControl_FloatBits(.01f); assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_REPLAY && !duplicate);
  c.request=2; c.a=AcControl_FloatBits(NAN); assert(RemoteControl_Check(&s,&c,&x,&duplicate)!=AC_CONTROL_OK);
  c.request=3;c.a=AcControl_FloatBits(-0.0f);assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_RANGE);
  c=(AcControlCommand){1,4,11,22,5,AC_CONTROL_NAV_START,0,1000,100,0}; x.guard=false;
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_GUARD); x.guard=true;
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_GUARD && duplicate);
  c.request=5; assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK && !duplicate);
  x.running=true; x.quiet=false; c.request=6; c.op=AC_CONTROL_HEARTBEAT; c.a=c.b=c.c=0;
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK);
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK && duplicate);
  c.client_session=2; c.request=1; assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_BUSY);
  c.op=AC_CONTROL_STOP; assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK);
  AcControlAck saved=s.ack;RemoteControl_Reply(&s,&c,AC_CONTROL_OK,0);
  assert(s.ack.client_session==saved.client_session&&s.ack.request==saved.request&&s.ack.op==saved.op);
  c.boot_id=23; assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_IDENTITY);
  c.boot_id=22; x.running=false; x.quiet=true; c.op=AC_CONTROL_NAV_ZERO;
  assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_OK);
  c.client_session=1; c.request=6; assert(RemoteControl_Check(&s,&c,&x,&duplicate)==AC_CONTROL_REPLAY);
  puts("remote control gate tests passed"); return 0;
}
