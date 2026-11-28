#include "autonomy_motor.h"
#include <math.h>
#include <stddef.h>

bool AutonomyMotor_Apply(MotorSupervisor *motor, const MotorSupervisorConfig *config,
    const float target[MOTOR_COUNT], uint32_t now, AutonomyMotorSleep sleep)
{
  if (!motor || !config || !target || !sleep || motor->status == MOTOR_FAULT || motor->faults)
    return false;
  bool moving = false, reverse = false;
  for (unsigned w = 0; w < MOTOR_COUNT; ++w) {
    if (!isfinite(target[w]) || fabsf(target[w]) > 45.0f) return false;
    if (target[w] != 0.0f) {
      moving = true;
      if (motor->enabled && (target[w] < 0.0f ? -1 : 1) != motor->direction[w]) reverse = true;
    }
  }
  if (reverse) {
    sleep();
    /* Only an unfaulted supervisor reaches here. Resetting requires a new
     * continuous 500 ms observation of valid stationary encoder feedback. */
    MotorSupervisor_Stop(motor);
    return true;
  }
  if (!MotorSupervisor_Command(motor, target, now)) return false;
  if (motor->enabled || !moving) return true;
  if (!motor->tracking_standstill || now - motor->standstill_since_ms < MOTOR_STANDSTILL_MS)
    return true;
  if (now - motor->last_update_ms > 50U || motor->live_feedback_valid_mask != 15U ||
      motor->live_driver_fault_mask != 0U) return false;
  /* Signed targets have already selected the phases while outputs are off. */
  return MotorSupervisor_Arm(motor, config, now);
}
