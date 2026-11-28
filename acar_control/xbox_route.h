#ifndef ACAR_XBOX_ROUTE_H
#define ACAR_XBOX_ROUTE_H
#include "pure_pursuit.h"
#include <stdbool.h>
#include <stdint.h>

#define XBOX_ROUTE_MAX_POINTS AC_ROUTE_MAX_POINTS
#define XBOX_ROUTE_POSE_MAX_AGE_MS 30U
typedef enum {
  XBOX_ROUTE_OK=0, XBOX_ROUTE_NO_POSE=1, XBOX_ROUTE_STALE=2,
  XBOX_ROUTE_INVALID=3, XBOX_ROUTE_FULL=4, XBOX_ROUTE_DUPLICATE=5,
  XBOX_ROUTE_BUSY=6, XBOX_ROUTE_FRAME=7,
  XBOX_ROUTE_COORD_RANGE=8, XBOX_ROUTE_LENGTH_LIMIT=9
} XboxRouteResult;
typedef struct {
  uint32_t boot_id,frame_seq,seq,time_ms;
  int32_t x_mm,y_mm,heading_mdeg;
  bool valid;
} XboxRoutePose;
typedef struct {
  PurePursuitPoint points[XBOX_ROUTE_MAX_POINTS];
  uint32_t boot_id,frame_seq,revision,count;
  int32_t home_heading_mdeg;
  float length_m;
} XboxRoute;
typedef struct {
  uint32_t session,input,input_ms,packet_ms;
  bool active;
} XboxRouteGuard;

/* Clearing does not reset the vehicle pose. Storage survives normal manual
 * motion, STOP and ESP32 reconnection; a new STM32/frame requires a clear. */
void XboxRoute_Clear(XboxRoute *route,uint32_t boot_id,uint32_t frame_seq);
bool XboxRoute_Current(const XboxRoute *route,uint32_t boot_id,uint32_t frame_seq);
XboxRouteResult XboxRoute_Capture(XboxRoute *route,const XboxRoutePose *pose,
    uint32_t now_ms,bool mission_running);
float XboxRoute_ClosedLength(const XboxRoute *route);
void XboxRouteGuard_Begin(XboxRouteGuard *guard,uint32_t session,uint32_t input,uint32_t now_ms);
bool XboxRouteGuard_Fresh(const XboxRouteGuard *guard,uint32_t session,uint32_t now_ms);
bool XboxRouteGuard_Renew(XboxRouteGuard *guard,uint32_t session,uint32_t input,uint32_t now_ms);
void XboxRouteGuard_Stop(XboxRouteGuard *guard);
#endif
