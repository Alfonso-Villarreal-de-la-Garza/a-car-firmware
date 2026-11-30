#ifndef ACAR_PCB_AUTONOMY_GUARD_H
#define ACAR_PCB_AUTONOMY_GUARD_H

#include "pcb_diagnostic_guard.h"
#include "autonomy_motor.h"
#include "fused_navigation.h"

/* Production SysTick dispatch: USB diagnostics and Xbox autonomy have separate
 * envelopes. A route never inherits the manual full-power exemption. */
static inline bool PcbDiagnostic_StopDueForAutonomy(const MotorSupervisor *motor,
    const ACarFusedNavigation *nav, uint32_t now_ms, bool manual_authorized,
    bool manual_full_power, bool usb_owner, bool controller_route_active,
    uint32_t path_owner, bool controller_guard_fresh)
{
  if (motor == NULL) return true;
  if (!controller_route_active || path_owner != 2U || usb_owner)
    return PcbDiagnostic_StopDueForOwner(motor->config.speed, motor->armed_ms,
        now_ms, manual_authorized, manual_full_power, usb_owner);

  /* This exception only removes the single-wheel USB diagnostic envelope.
   * It cannot grant permission, reset a fault, or exceed the actuator policy. */
  if (nav == NULL || manual_authorized || manual_full_power ||
      !controller_guard_fresh || !nav->configured || !nav->valid ||
      nav->state != ACAR_FUSED_RUNNING || nav->mode != ACAR_FUSED_PATH ||
      !nav->mission.configured || !nav->mission.circuit_mode ||
      nav->mission.pursuit_config.limit_policy != PURE_PURSUIT_POLICY_XBOX_FAST ||
      !nav->mission.pursuit_config.adaptive_speed ||
      !isfinite(nav->mission.pursuit_config.max_wheel_rpm) ||
      nav->mission.pursuit_config.max_wheel_rpm <= 0.0f ||
      nav->mission.pursuit_config.max_wheel_rpm > ACAR_AUTONOMY_XBOX_MAX_RPM ||
      !isfinite(nav->mission.pursuit_config.max_turn_rad_s) ||
      nav->mission.pursuit_config.max_turn_rad_s <= 0.0f ||
      nav->mission.pursuit_config.max_turn_rad_s > ACAR_XBOX_TURN_RATE_RAD_S ||
      !motor->enabled || motor->faults != 0U ||
      (motor->status != MOTOR_WAKING && motor->status != MOTOR_ACTIVE) ||
      motor->live_driver_fault_mask != 0U || motor->live_feedback_valid_mask != 15U ||
      now_ms - motor->last_update_ms > 50U)
    return true;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    const float limit = motor->config.speed[wheel].output_limit;
    if (!isfinite(limit) || limit < 0.0f || limit > ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT ||
        !isfinite(nav->target_rpm[wheel]) ||
        fabsf(nav->target_rpm[wheel]) > ACAR_AUTONOMY_XBOX_MAX_RPM ||
        !isfinite(motor->targets[wheel]) ||
        fabsf(motor->targets[wheel]) > ACAR_AUTONOMY_XBOX_MAX_RPM ||
        !isfinite(motor->ramped_target[wheel]) ||
        fabsf(motor->ramped_target[wheel]) > ACAR_AUTONOMY_XBOX_MAX_RPM ||
        !isfinite(motor->duty[wheel]) || motor->duty[wheel] < 0.0f || motor->duty[wheel] > limit)
      return true;
  }
  return false;
}

#endif
