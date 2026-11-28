#ifndef ACAR_ROUTE_STORE_H
#define ACAR_ROUTE_STORE_H
#include "pure_pursuit.h"
#include "../shared/AcControlProtocol/src/AcControlProtocol.h"

typedef struct {
  PurePursuitPoint points[PURE_PURSUIT_MAX_POINTS];
  uint32_t client_session,car_session,boot_id,frame_seq,token,checksum;
  uint32_t expected_count,count,speed_mm_s,lookahead_mm;
  int32_t home_heading_mdeg;
  bool config_set,home_set,committed;
} RouteStore;
void RouteStore_Reset(RouteStore *route);
bool RouteStore_Current(const RouteStore *route,uint32_t car_session,uint32_t boot_id,uint32_t frame_seq);
uint32_t RouteStore_Checksum(const RouteStore *route);
/* Called only after the supervisor has confirmed disarmed, stationary input.
 * ACK replay is handled by RemoteControl; a new POINT must be sequential. */
AcControlResult RouteStore_Apply(RouteStore *route,const AcControlCommand *command,
    uint32_t car_session,uint32_t boot_id,uint32_t frame_seq);
#endif
