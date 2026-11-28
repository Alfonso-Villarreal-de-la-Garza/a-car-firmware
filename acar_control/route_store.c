#include "route_store.h"
#include <math.h>
#include <string.h>

void RouteStore_Reset(RouteStore *r){if(r)memset(r,0,sizeof(*r));}
bool RouteStore_Current(const RouteStore *r,uint32_t car,uint32_t boot,uint32_t frame)
{
  return r&&r->token&&r->boot_id==boot&&r->frame_seq==frame&&r->car_session==car&&boot&&frame;
}
uint32_t RouteStore_Checksum(const RouteStore *r)
{
  if(!r||r->count!=r->expected_count||r->count<2||!r->config_set||!r->home_set)return 0;
  uint32_t hash=AcControl_PathChecksumBegin(r->frame_seq,r->token,r->count,
      r->speed_mm_s,r->lookahead_mm,r->home_heading_mdeg);
  for(unsigned i=0;i<r->count;i++)hash=AcControl_PathChecksumPoint(hash,
      (int32_t)lroundf(r->points[i].x_m*1000),(int32_t)lroundf(r->points[i].y_m*1000));
  return hash;
}
AcControlResult RouteStore_Apply(RouteStore *r,const AcControlCommand *c,
    uint32_t car,uint32_t boot,uint32_t frame)
{
  if(!r||!c||!AcControl_ValidCommand(c)||c->car_session!=car||c->boot_id!=boot||!boot||!frame)
    return AC_CONTROL_IDENTITY;
  if(c->op==AC_CONTROL_PATH_INVALIDATE){RouteStore_Reset(r);return AC_CONTROL_OK;}
  if(c->op==AC_CONTROL_PATH_BEGIN){
    if(c->c!=frame)return AC_CONTROL_IDENTITY;
    RouteStore_Reset(r);r->client_session=c->client_session;r->car_session=car;
    r->boot_id=boot;r->frame_seq=frame;r->token=c->b;r->expected_count=c->a;
    return AC_CONTROL_OK;
  }
  if(!RouteStore_Current(r,car,boot,frame)||r->client_session!=c->client_session)
    return AC_CONTROL_IDENTITY;
  if(c->op==AC_CONTROL_PATH_START)
    return r->committed&&c->a==r->token&&c->b==frame?AC_CONTROL_OK:AC_CONTROL_STATE;
  if(r->committed)return AC_CONTROL_STATE;
  if(c->op==AC_CONTROL_PATH_POINT){
    if(c->c!=r->count||r->count>=r->expected_count)return AC_CONTROL_STATE;
    r->points[r->count++]=(PurePursuitPoint){((int32_t)c->a-3000)*.001f,((int32_t)c->b-3000)*.001f};
    return AC_CONTROL_OK;
  }
  if(c->op==AC_CONTROL_PATH_CONFIG){
    if(c->c!=r->token||r->count!=r->expected_count)return AC_CONTROL_STATE;
    r->speed_mm_s=c->a;r->lookahead_mm=c->b;r->config_set=true;return AC_CONTROL_OK;
  }
  if(c->op==AC_CONTROL_PATH_HOME){
    if(c->b!=r->token||r->count!=r->expected_count)return AC_CONTROL_STATE;
    r->home_heading_mdeg=(int32_t)c->a-180000;r->home_set=true;return AC_CONTROL_OK;
  }
  if(c->op==AC_CONTROL_PATH_COMMIT){
    if(c->a!=r->token||c->b!=r->count||r->count!=r->expected_count||!r->config_set||!r->home_set)
      return AC_CONTROL_STATE;
    uint32_t hash=RouteStore_Checksum(r);
    if(hash!=c->c)return AC_CONTROL_RANGE;
    r->checksum=hash;r->committed=true;return AC_CONTROL_OK;
  }
  return AC_CONTROL_UNSUPPORTED;
}
