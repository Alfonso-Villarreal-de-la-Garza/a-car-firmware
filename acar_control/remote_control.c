#include "remote_control.h"
#include <math.h>
#include <string.h>

static bool Same(const AcControlCommand *a, const AcControlCommand *b) {
  return a->client_session==b->client_session && a->request==b->request &&
    a->car_session==b->car_session && a->boot_id==b->boot_id &&
    a->telemetry_sequence==b->telemetry_sequence && a->op==b->op &&
    a->wheel==b->wheel && a->a==b->a && a->b==b->b && a->c==b->c;
}
void RemoteControl_Reply(RemoteControlServer *s, const AcControlCommand *c,
    uint32_t status, uint32_t detail) {
  if(s->have_request && Same(c,&s->last))
    s->ack=(AcControlAck){c->client_session,c->request,c->op,status,c->boot_id,detail};
}
AcControlResult RemoteControl_Check(RemoteControlServer *s,
    const AcControlCommand *c, const RemoteControlContext *ctx, bool *duplicate) {
  if (duplicate) *duplicate=false;
  if (!s || !ctx || !c || !duplicate || !AcControl_ValidCommand(c)) return AC_CONTROL_FORMAT;
  if (!ctx->car_session || !ctx->boot_id || c->car_session!=ctx->car_session || c->boot_id!=ctx->boot_id)
    return AC_CONTROL_IDENTITY;
  /* STOP may always make the current system safer, including from a prior
     browser client. It never grants ownership or renews a running lease. */
  if (c->op==AC_CONTROL_STOP) return AC_CONTROL_OK;
  if (s->have_request && s->client_session==c->client_session) {
    if (c->request==s->request) {
      if (!Same(c,&s->last)) return AC_CONTROL_REPLAY;
      *duplicate=true; return (AcControlResult)s->ack.status;
    }
    if (!AcControl_SequenceNewer(c->request,s->request)) return AC_CONTROL_REPLAY;
  } else {
    for (unsigned i=0;i<4;i++) if (s->retired[i]==c->client_session) return AC_CONTROL_REPLAY;
    if (ctx->running || c->op==AC_CONTROL_HEARTBEAT) return AC_CONTROL_BUSY;
    if (s->have_request) {
      memmove(s->retired+1,s->retired,3*sizeof(s->retired[0])); s->retired[0]=s->client_session;
    }
    s->client_session=c->client_session;
  }
  s->have_request=true; s->request=c->request; s->last=*c;
  AcControlResult result=AC_CONTROL_OK;
  if ((c->op==AC_CONTROL_NAV_START || c->op==AC_CONTROL_HEADING_START) &&
      (!ctx->quiet || !ctx->guard || ctx->running)) result=AC_CONTROL_GUARD;
  if ((c->op==AC_CONTROL_PID || c->op==AC_CONTROL_HEADING_PID ||
       c->op==AC_CONTROL_IMU_CAL || c->op==AC_CONTROL_NAV_ZERO) &&
      (!ctx->quiet || ctx->running)) result=AC_CONTROL_BUSY;
  if (c->op==AC_CONTROL_HEARTBEAT && (!ctx->running || !ctx->guard)) result=AC_CONTROL_STATE;
  if (c->op==AC_CONTROL_PID) {
    const float gains[]={AcControl_BitsFloat(c->a),AcControl_BitsFloat(c->b),AcControl_BitsFloat(c->c)};
    for (unsigned i=0;i<3;i++) if (!isfinite(gains[i]) || gains[i]<0 || gains[i]>10) result=AC_CONTROL_RANGE;
    if((c->a|c->b|c->c)&UINT32_C(0x80000000))result=AC_CONTROL_RANGE;
  }
  if (c->op==AC_CONTROL_NAV_START && (c->a<20 || c->a>1000 || c->b<20 || c->b>100 || c->c!=0)) result=AC_CONTROL_RANGE;
  if (c->op==AC_CONTROL_HEADING_START && (c->a>360000U || c->b!=0U || c->c!=0U)) result=AC_CONTROL_RANGE;
  if (c->op==AC_CONTROL_HEADING_PID && !AcControl_HeadingGainsAllowed(c->a,c->b,c->c)) result=AC_CONTROL_RANGE;
  RemoteControl_Reply(s,c,result,0); return result;
}
