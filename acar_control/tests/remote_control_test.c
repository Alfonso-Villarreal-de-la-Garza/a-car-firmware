#include "../remote_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void TestPathGuards(void) {
  const uint32_t args[][4]={{7,2,99,1},{8,3000,3000,0},{9,80,200,99},
    {10,99,2,1383491156},{12,180000,99,0}};
  for (unsigned i=0;i<sizeof(args)/sizeof(args[0]);++i) {
    RemoteControlServer server={0};RemoteControlContext ctx={11,22,false,false,false};bool dup=false;
    AcControlCommand cmd={1,1,11,22,5,args[i][0],0,args[i][1],args[i][2],args[i][3]};
    assert(RemoteControl_Check(&server,&cmd,&ctx,&dup)==AC_CONTROL_BUSY);
    ctx.quiet=true;cmd.request++;assert(RemoteControl_Check(&server,&cmd,&ctx,&dup)==AC_CONTROL_OK);
    ctx.running=true;cmd.request++;assert(RemoteControl_Check(&server,&cmd,&ctx,&dup)==AC_CONTROL_BUSY);
  }
  RemoteControlServer server={0};RemoteControlContext ctx={11,22,false,true,false};bool dup=false;
  AcControlCommand start={1,1,11,22,5,AC_CONTROL_PATH_START,0,99,1,0};
  assert(RemoteControl_Check(&server,&start,&ctx,&dup)==AC_CONTROL_GUARD);
  ctx.guard=true;start.request++;assert(RemoteControl_Check(&server,&start,&ctx,&dup)==AC_CONTROL_OK);
  assert(RemoteControl_Check(&server,&start,&ctx,&dup)==AC_CONTROL_OK && dup);
  start.a++;assert(RemoteControl_Check(&server,&start,&ctx,&dup)==AC_CONTROL_REPLAY);
  start.request++;ctx.running=true;assert(RemoteControl_Check(&server,&start,&ctx,&dup)==AC_CONTROL_GUARD);
  AcControlCommand invalidate={77,1,11,22,5,AC_CONTROL_PATH_INVALIDATE,0,0,0,0};
  ctx.quiet=ctx.guard=false;
  assert(RemoteControl_Check(&server,&invalidate,&ctx,&dup)==AC_CONTROL_OK);
  assert(RemoteControl_Check(&server,&invalidate,&ctx,&dup)==AC_CONTROL_OK);
  invalidate.boot_id=23;
  assert(RemoteControl_Check(&server,&invalidate,&ctx,&dup)==AC_CONTROL_IDENTITY);
}
int main(void) {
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
  TestPathGuards();puts("remote control gate tests passed"); return 0;
}
