#ifndef ACAR_REMOTE_AUTONOMY_GATE_H
#define ACAR_REMOTE_AUTONOMY_GATE_H

#include <AcControlProtocol.h>

// Local coordination only: the STM32 owns the actuator lease and all limits.
// No wheel-snapshot timestamp can revive or authorize this gate.
class RemoteAutonomyGate {
 public:
  enum Phase { IDLE, PENDING, RUNNING };
  Phase State() const { return phase_; }
  bool Begin(const AcControlCommand &command, uint32_t now) {
    if (phase_ != IDLE || !AcControl_ValidCommand(&command) ||
        (command.op != AC_CONTROL_NAV_START && command.op != AC_CONTROL_HEADING_START)) return false;
    client_ = command.client_session; request_ = command.request;
    car_ = command.car_session; boot_ = command.boot_id;
    start_op_ = command.op;
    started_ms_ = now; start_acknowledged_ = false; phase_ = PENDING; return true;
  }
  void Revoke() { phase_ = IDLE; start_acknowledged_ = false; }
  bool ObserveAck(const AcControlAck &ack) {
    if (phase_ == IDLE || ack.client_session != client_ || ack.request != request_ ||
        ack.boot_id != boot_ || ack.op != start_op_) return false;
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
    if (phase_ == PENDING) return now - started_ms_ >= 750U;
    return !have_navigation || now - navigation_ms >= 500U;
  }
 private:
  Phase phase_ = IDLE;
  uint32_t client_ = 0, request_ = 0, car_ = 0, boot_ = 0, started_ms_ = 0, start_op_ = 0;
  bool start_acknowledged_ = false;
};
#endif
