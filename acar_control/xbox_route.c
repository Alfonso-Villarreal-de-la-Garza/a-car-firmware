#include "xbox_route.h"
#include <math.h>
#include <string.h>

void XboxRoute_Clear(XboxRoute *route,uint32_t boot_id,uint32_t frame_seq)
{
  if(!route)return;
  uint32_t next=route->revision+1U;if(!next)next=1U;
  memset(route,0,sizeof(*route));route->revision=next;
  route->boot_id=boot_id;route->frame_seq=frame_seq;
}
bool XboxRoute_Current(const XboxRoute *route,uint32_t boot_id,uint32_t frame_seq)
{
  return route&&boot_id&&frame_seq&&route->revision&&route->boot_id==boot_id&&
    route->frame_seq==frame_seq&&route->count<=XBOX_ROUTE_MAX_POINTS;
}
XboxRouteResult XboxRoute_Capture(XboxRoute *route,const XboxRoutePose *pose,
    uint32_t now_ms,bool mission_running)
{
  if(!route||!pose||!pose->valid||!pose->boot_id||!pose->frame_seq)return XBOX_ROUTE_NO_POSE;
  if(mission_running)return XBOX_ROUTE_BUSY;
  if(now_ms-pose->time_ms>XBOX_ROUTE_POSE_MAX_AGE_MS)return XBOX_ROUTE_STALE;
  if(pose->x_mm < -AC_ROUTE_MAX_COORD_MM||pose->x_mm > AC_ROUTE_MAX_COORD_MM||
      pose->y_mm < -AC_ROUTE_MAX_COORD_MM||pose->y_mm > AC_ROUTE_MAX_COORD_MM)
    return XBOX_ROUTE_COORD_RANGE;
  if(pose->heading_mdeg < -180000||pose->heading_mdeg > 180000)return XBOX_ROUTE_INVALID;
  if(route->count>XBOX_ROUTE_MAX_POINTS)return XBOX_ROUTE_INVALID;
  if(route->count && !XboxRoute_Current(route,pose->boot_id,pose->frame_seq))return XBOX_ROUTE_FRAME;
  if(route->count==XBOX_ROUTE_MAX_POINTS)return XBOX_ROUTE_FULL;
  const PurePursuitPoint point={pose->x_mm/1000.0f,pose->y_mm/1000.0f};
  float length=route->length_m;
  if(route->count){
    const PurePursuitPoint previous=route->points[route->count-1];
    const float segment=hypotf(point.x_m-previous.x_m,point.y_m-previous.y_m);
    if(segment<.000999f)return XBOX_ROUTE_DUPLICATE;
    length+=segment;
    if(!isfinite(length)||length>AC_ROUTE_MAX_TAUGHT_LENGTH_MM/1000.0f)return XBOX_ROUTE_LENGTH_LIMIT;
  }
  if(!route->count){
    route->boot_id=pose->boot_id;route->frame_seq=pose->frame_seq;
    route->home_heading_mdeg=pose->heading_mdeg;
  }
  route->points[route->count++]=point;route->length_m=length;
  if(++route->revision==0)route->revision=1;
  return XBOX_ROUTE_OK;
}
float XboxRoute_ClosedLength(const XboxRoute *route)
{
  if(!route||route->count<2||route->count>XBOX_ROUTE_MAX_POINTS)return 0;
  return route->length_m+hypotf(route->points[route->count-1].x_m-route->points[0].x_m,
      route->points[route->count-1].y_m-route->points[0].y_m);
}
void XboxRouteGuard_Stop(XboxRouteGuard *guard)
{if(guard)guard->active=false;}
void XboxRouteGuard_Begin(XboxRouteGuard *guard,uint32_t session,uint32_t input,uint32_t now_ms)
{
  if(guard)*guard=(XboxRouteGuard){.session=session,.input=input,.input_ms=now_ms,
    .packet_ms=now_ms,.active=session!=0&&input!=0};
}
bool XboxRouteGuard_Fresh(const XboxRouteGuard *guard,uint32_t session,uint32_t now_ms)
{
  return guard&&guard->active&&session&&guard->session==session&&
    now_ms-guard->packet_ms<150U&&now_ms-guard->input_ms<300U;
}
bool XboxRouteGuard_Renew(XboxRouteGuard *guard,uint32_t session,uint32_t input,uint32_t now_ms)
{
  if(!XboxRouteGuard_Fresh(guard,session,now_ms)||!input){XboxRouteGuard_Stop(guard);return false;}
  uint32_t delta=input-guard->input;
  if(delta>=UINT32_C(0x80000000)){XboxRouteGuard_Stop(guard);return false;}
  if(delta){guard->input=input;guard->input_ms=now_ms;}
  guard->packet_ms=now_ms;return true;
}
