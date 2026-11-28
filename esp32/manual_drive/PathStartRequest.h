#ifndef ACAR_PATH_START_REQUEST_H
#define ACAR_PATH_START_REQUEST_H

#include <AcControlProtocol.h>

// A controller reconnect or unsafe link must observe LB released before a
// new edge. A rejected edge is consumed, never queued until permission returns.
class PathStartRequest {
 public:
  bool Edge(bool down,bool usable) {
    if (!usable) { Reset(); return false; }
    if (!down) { released_=true; was_down_=false; return false; }
    const bool edge=released_ && !was_down_;
    was_down_=true; released_=false; return edge;
  }
  void Reset() { released_=was_down_=false; }
  static bool LocalStartStateAllowed(uint32_t state,uint32_t reason) {
    // Only a new LB edge may request STM32 recovery of an expired local lease.
    // Sensor, driver, timing and other navigation faults remain rejected.
    return state==AC_CONTROL_NAV_IDLE || state==AC_CONTROL_NAV_COMPLETE ||
      state==AC_CONTROL_NAV_STOPPED || (state==AC_CONTROL_NAV_FAULT && reason==7U);
  }
  static bool NearLastPoint(int32_t x,int32_t y,int32_t last_x,int32_t last_y){
    const int64_t dx=(int64_t)x-last_x,dy=(int64_t)y-last_y;
    // Reject large axes before multiplying: even arbitrary INT32 endpoints
    // cannot overflow this distance calculation.
    if(dx < -150 || dx > 150 || dy < -150 || dy > 150)return false;
    return dx*dx+dy*dy<=INT64_C(22500);
  }
  static bool DirectReturnAllowed(int32_t last_x,int32_t last_y,int32_t home_x,int32_t home_y){
    if(last_x < -AC_ROUTE_MAX_COORD_MM || last_x > AC_ROUTE_MAX_COORD_MM ||
       last_y < -AC_ROUTE_MAX_COORD_MM || last_y > AC_ROUTE_MAX_COORD_MM ||
       home_x < -AC_ROUTE_MAX_COORD_MM || home_x > AC_ROUTE_MAX_COORD_MM ||
       home_y < -AC_ROUTE_MAX_COORD_MM || home_y > AC_ROUTE_MAX_COORD_MM)return false;
    const int64_t dx=(int64_t)last_x-home_x,dy=(int64_t)last_y-home_y;
    return dx*dx+dy*dy<=(int64_t)AC_ROUTE_MAX_DIRECT_RETURN_MM*AC_ROUTE_MAX_DIRECT_RETURN_MM;
  }
  static bool RouteReady(const AcControlPath &path,uint32_t path_ms,
      const AcControlNavigation &nav,uint32_t navigation_ms,uint32_t now) {
    return AcControl_ValidPath(&path) && AcControl_ValidNavigation(&nav) &&
      path.route_token && path.count>=2U && path.boot_id==nav.boot_id &&
      path.frame_seq==nav.frame_seq && now-path_ms<500U && now-navigation_ms<500U &&
      nav.time_ms-path.time_ms<500U &&
      (nav.seq==path.seq || AcControl_SequenceNewer(nav.seq,path.seq)) &&
      nav.state!=AC_CONTROL_NAV_RUNNING && nav.state!=AC_CONTROL_NAV_FAULT &&
      (nav.flags&31U)==31U;
  }
 private:
  bool released_=false,was_down_=false;
};

// Observational feedback only: neither an S1 ACK nor merely sending P proves
// that the STM32 started. Require a newer, coherent N1/Q1 pair owned by Xbox.
class PathStartFeedback {
 public:
  void Begin(uint32_t car,uint32_t boot,uint32_t frame,uint32_t token,uint32_t count,
      uint32_t request,uint32_t baseline_seq,uint32_t baseline_time,uint32_t now) {
    car_=car;boot_=boot;frame_=frame;token_=token;count_=count;request_=request;
    baseline_seq_=baseline_seq;baseline_time_=baseline_time;started_=now;pending_=true;
  }
  void Cancel(){pending_=false;}
  bool Pending()const{return pending_;}
  uint32_t Request()const{return request_;}
  bool TimedOut(uint32_t now){
    if(!pending_||now-started_<3000U)return false;
    pending_=false;return true;
  }
  bool Confirm(uint32_t car,const AcControlNavigation &n,const AcControlPath &q){
    if(!pending_||car!=car_||!AcControl_ValidNavigation(&n)||!AcControl_ValidPath(&q)||
       n.boot_id!=boot_||q.boot_id!=boot_||n.frame_seq!=frame_||q.frame_seq!=frame_||
       n.state!=AC_CONTROL_NAV_RUNNING||q.mode!=2U||q.owner!=2U||q.route_token!=token_||q.count!=count_||
       n.seq!=q.seq||n.time_ms!=q.time_ms||!AcControl_SequenceNewer(n.seq,baseline_seq_)||
       !AcControl_SequenceNewer(n.time_ms,baseline_time_))return false;
    pending_=false;return true;
  }
 private:
  uint32_t car_=0,boot_=0,frame_=0,token_=0,count_=0,request_=0;
  uint32_t baseline_seq_=0,baseline_time_=0,started_=0;bool pending_=false;
};
#endif
