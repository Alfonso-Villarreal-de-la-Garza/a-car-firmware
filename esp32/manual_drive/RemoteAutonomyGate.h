#ifndef ACAR_REMOTE_AUTONOMY_GATE_H
#define ACAR_REMOTE_AUTONOMY_GATE_H

#include <AcControlProtocol.h>

// Local coordination only: the STM32 owns the actuator lease and all limits.
// No wheel-snapshot timestamp can revive or authorize this gate.
class RemoteAutonomyGate {
 public:
  enum Phase { IDLE, PENDING, RUNNING };
  Phase State() const { return phase_; }
  uint32_t Owner() const { return phase_==IDLE ? 0U : owner_; }
  bool PathActive() const { return path_ && phase_!=IDLE; }
  void Begin(const AcControlCommand &command, uint32_t now) {
    client_ = command.client_session; request_ = command.request;
    car_ = command.car_session; boot_ = command.boot_id;
    started_ms_ = now; start_acknowledged_ = false; phase_ = PENDING;
    start_op_=command.op; owner_=1U; path_=command.op==AC_CONTROL_PATH_START;
    frame_=path_?command.b:0U; route_=path_?command.a:0U; have_path_=false;pending_timeout_ms_=750U;
  }
  void BeginController(uint32_t car,uint32_t boot,uint32_t frame,uint32_t route,uint32_t now) {
    client_=request_=0U; car_=car; boot_=boot; frame_=frame; route_=route;
    started_ms_=now; start_acknowledged_=false; phase_=PENDING;
    start_op_=0U; owner_=2U; path_=true; have_path_=false;pending_timeout_ms_=3000U;
  }
  void Revoke() { phase_ = IDLE; start_acknowledged_ = false; have_path_=false; owner_=0U; }
  bool ObserveAck(const AcControlAck &ack) {
    if (phase_ == IDLE || ack.client_session != client_ || ack.request != request_ ||
        ack.boot_id != boot_ || ack.op != start_op_ || owner_!=1U) return false;
    if (ack.status != AC_CONTROL_OK) return true;
    start_acknowledged_ = true; return false;
  }
  // True requests an immediate M1 STOP. A terminal report already in flight
  // before START's correlated ACK must not cancel a new explicit request.
  bool ObserveNavigation(const AcControlNavigation &value) {
    if (phase_ == IDLE) return value.state == AC_CONTROL_NAV_RUNNING;
    if (value.boot_id != boot_) return true;
    if (value.state == AC_CONTROL_NAV_RUNNING) { phase_ = RUNNING; return false; }
    if (phase_ == RUNNING) return true;
    return start_acknowledged_ && (value.state == AC_CONTROL_NAV_COMPLETE ||
        value.state == AC_CONTROL_NAV_STOPPED || value.state == AC_CONTROL_NAV_FAULT);
  }
  bool ObservePath(const AcControlPath &value,uint32_t now) {
    if (phase_==IDLE || !path_) return false;
    if (value.boot_id!=boot_ || value.frame_seq!=frame_) return true;
    if (phase_==PENDING && owner_==2U) return false;
    if (value.route_token!=route_) return true;
    if (phase_==RUNNING) {
      if (value.mode!=2U || value.owner!=owner_) return true;
      have_path_=true; path_ms_=now;
    }
    return false;
  }
  bool HeartbeatAllowed(const AcControlCommand &command, uint32_t now,
                        bool physical_guard, bool have_navigation, uint32_t navigation_ms) const {
    return command.op == AC_CONTROL_HEARTBEAT && command.client_session == client_ &&
        command.car_session == car_ && command.boot_id == boot_ &&
        !MustStop(now,physical_guard,have_navigation,navigation_ms) && phase_ != IDLE;
  }
  bool MustStop(uint32_t now, bool physical_guard, bool have_navigation,
                uint32_t navigation_ms) const {
    if (phase_ == IDLE) return false;
    if (!physical_guard) return true;
    if (phase_ == PENDING) return now - started_ms_ >= pending_timeout_ms_;
    if (path_ && (have_path_ ? now-path_ms_>=500U : now-started_ms_>=pending_timeout_ms_)) return true;
    return !have_navigation || now - navigation_ms >= 500U;
  }
 private:
  Phase phase_ = IDLE;
  uint32_t client_ = 0, request_ = 0, car_ = 0, boot_ = 0, started_ms_ = 0;
  uint32_t start_op_=0,owner_=0,frame_=0,route_=0,path_ms_=0;
  uint32_t pending_timeout_ms_=750U;
  bool path_=false,have_path_=false;
  bool start_acknowledged_ = false;
};
#endif
