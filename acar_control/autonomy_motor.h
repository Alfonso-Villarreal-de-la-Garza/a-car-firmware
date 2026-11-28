#ifndef ACAR_AUTONOMY_MOTOR_H
#define ACAR_AUTONOMY_MOTOR_H
#include "motor_supervisor.h"

/* Called under the control lock. The sleep callback must physically disable
 * all drivers before the supervisor is reset for a direction change. */
typedef void (*AutonomyMotorSleep)(void);
bool AutonomyMotor_Apply(MotorSupervisor *motor, const MotorSupervisorConfig *config,
    const float target[MOTOR_COUNT], uint32_t now_ms, AutonomyMotorSleep sleep);
#endif
