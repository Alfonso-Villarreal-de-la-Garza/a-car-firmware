#include "../xbox_route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static XboxRoutePose Pose(uint32_t now,int32_t x,int32_t y)
{return (XboxRoutePose){.boot_id=7,.frame_seq=2,.seq=now,.time_ms=now,.x_mm=x,.y_mm=y,.heading_mdeg=12345,.valid=true};}
static void CaptureAndNoMutationOnReject(void)
{
  XboxRoute route={0};XboxRoutePose pose=Pose(100,100,-200);
  assert(XboxRoute_Capture(&route,&pose,100,false)==XBOX_ROUTE_OK);
  assert(route.count==1&&route.revision==1&&route.home_heading_mdeg==12345);
  assert(XboxRoute_Current(&route,7,2));
  XboxRoute saved=route;
  assert(XboxRoute_Capture(&route,&pose,100,false)==XBOX_ROUTE_DUPLICATE);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  pose.x_mm=200;pose.heading_mdeg=90000;
  assert(XboxRoute_Capture(&route,&pose,100,true)==XBOX_ROUTE_BUSY);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  assert(XboxRoute_Capture(&route,&pose,131,false)==XBOX_ROUTE_STALE);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  pose.valid=false;assert(XboxRoute_Capture(&route,&pose,100,false)==XBOX_ROUTE_NO_POSE);pose.valid=true;
  pose.frame_seq=3;assert(XboxRoute_Capture(&route,&pose,100,false)==XBOX_ROUTE_FRAME);pose.frame_seq=2;
  pose.x_mm=100001;assert(XboxRoute_Capture(&route,&pose,100,false)==XBOX_ROUTE_COORD_RANGE);pose.x_mm=200;
  assert(memcmp(&route,&saved,sizeof(route))==0);
  assert(XboxRoute_Capture(&route,&pose,130,false)==XBOX_ROUTE_OK);
  assert(route.count==2&&route.revision==2&&route.home_heading_mdeg==12345);
  assert(fabsf(route.length_m-.1f)<.000001f&&fabsf(XboxRoute_ClosedLength(&route)-.2f)<.000001f);
  assert(fabsf(route.points[0].x_m-.1f)<.000001f&&fabsf(route.points[0].y_m+.2f)<.000001f);
  saved=route;
  /* There is deliberately no car-session owner in this store: reconnecting
   * an ESP32 cannot erase or relocate already captured checkpoints. */
  assert(XboxRoute_Current(&route,7,2)&&memcmp(&route,&saved,sizeof(route))==0);
  XboxRoute_Clear(&route,7,2);assert(route.count==0&&route.revision==3&&route.home_heading_mdeg==0);
  assert(route.length_m==0&&XboxRoute_ClosedLength(&route)==0&&XboxRoute_Current(&route,7,2));
}
static void BoundsAndClockWrap(void)
{
  XboxRoute route={0};XboxRoutePose pose=Pose(UINT32_MAX-5,0,0);
  assert(XboxRoute_Capture(&route,&pose,4,false)==XBOX_ROUTE_OK);
  for(unsigned i=1;i<XBOX_ROUTE_MAX_POINTS;i++){
    pose=Pose(100+i,(int32_t)i,0);
    assert(XboxRoute_Capture(&route,&pose,pose.time_ms,false)==XBOX_ROUTE_OK);
  }
  assert(route.count==32&&route.revision==32);
  XboxRoute saved=route;pose=Pose(200,100,0);
  assert(XboxRoute_Capture(&route,&pose,200,false)==XBOX_ROUTE_FULL);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  route.revision=UINT32_MAX;XboxRoute_Clear(&route,8,3);
  assert(route.revision==1&&XboxRoute_Current(&route,8,3)&&!XboxRoute_Current(&route,7,2));
  pose=Pose(300,-100000,-100000);assert(XboxRoute_Capture(&route,&pose,300,false)==XBOX_ROUTE_OK);
  pose=Pose(301,100000,100000);saved=route;
  assert(XboxRoute_Capture(&route,&pose,301,false)==XBOX_ROUTE_LENGTH_LIMIT);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  assert(XboxRoute_Capture(NULL,&pose,301,false)==XBOX_ROUTE_NO_POSE);
  assert(XboxRoute_Capture(&route,NULL,301,false)==XBOX_ROUTE_NO_POSE);
  XboxRoute_Clear(NULL,1,1);
}
static void LongTeachingLimits(void)
{
  XboxRoute route={0};
  const int32_t x_mm[]={0,10000,50000,100000};
  for(unsigned i=0;i<4;i++){
    XboxRoutePose pose=Pose(100+i,x_mm[i],0);
    assert(XboxRoute_Capture(&route,&pose,100+i,false)==XBOX_ROUTE_OK);
  }
  assert(route.count==4&&fabsf(route.length_m-100)<.00001f&&route.home_heading_mdeg==12345);
  XboxRoute saved=route;XboxRoutePose pose=Pose(110,100001,0);
  assert(XboxRoute_Capture(&route,&pose,110,false)==XBOX_ROUTE_COORD_RANGE);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  pose=Pose(111,0,-100001);
  assert(XboxRoute_Capture(&route,&pose,111,false)==XBOX_ROUTE_COORD_RANGE);
  assert(memcmp(&route,&saved,sizeof(route))==0);
  XboxRoute_Clear(&route,7,2);
  for(unsigned i=0;i<3;i++){
    pose=Pose(120+i,-100000+(int32_t)i*100000,0);
    assert(XboxRoute_Capture(&route,&pose,120+i,false)==XBOX_ROUTE_OK);
  }
  assert(route.length_m==200&&route.count==3);
  saved=route;pose=Pose(123,99999,0);
  assert(XboxRoute_Capture(&route,&pose,123,false)==XBOX_ROUTE_LENGTH_LIMIT);
  assert(memcmp(&route,&saved,sizeof(route))==0);
}
static void AutonomousInputGuard(void)
{
  XboxRouteGuard guard={0};assert(!XboxRouteGuard_Fresh(&guard,5,100));
  assert(!XboxRouteGuard_Renew(&guard,5,8,100));
  XboxRouteGuard_Begin(&guard,5,8,100);
  for(uint32_t now=150;now<400;now+=50)assert(XboxRouteGuard_Renew(&guard,5,8,now));
  assert(!XboxRouteGuard_Renew(&guard,5,8,400)&&!guard.active); /* Repeated packet/input cannot live forever. */
  assert(!XboxRouteGuard_Renew(&guard,5,9,401)); /* No automatic rearm. */
  XboxRouteGuard_Begin(&guard,5,8,500);
  assert(XboxRouteGuard_Renew(&guard,5,9,550));
  assert(!XboxRouteGuard_Renew(&guard,5,8,600)); /* Reordered source input. */
  XboxRouteGuard_Begin(&guard,5,8,700);assert(!XboxRouteGuard_Renew(&guard,6,9,750));
  XboxRouteGuard_Begin(&guard,5,8,800);assert(!XboxRouteGuard_Renew(&guard,5,9,950)); /* 150ms radio gap. */
  XboxRouteGuard_Begin(&guard,5,UINT32_MAX,UINT32_MAX-20U);
  assert(XboxRouteGuard_Renew(&guard,5,1,29));
  assert(XboxRouteGuard_Fresh(&guard,5,100));XboxRouteGuard_Stop(&guard);
  assert(!XboxRouteGuard_Renew(&guard,5,2,101));
}
int main(void)
{
  CaptureAndNoMutationOnReject();BoundsAndClockWrap();LongTeachingLimits();AutonomousInputGuard();
  puts("Xbox authoritative route capture: fresh pose, immutable home, bounds, clear and frame tests passed");return 0;
}
