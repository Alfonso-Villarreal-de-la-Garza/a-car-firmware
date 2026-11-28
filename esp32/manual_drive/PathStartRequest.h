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
#endif
