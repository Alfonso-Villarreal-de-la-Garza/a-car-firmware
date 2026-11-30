#ifndef ACAR_AUTONOMY_MOTOR_H
#define ACAR_AUTONOMY_MOTOR_H
#include "motor_supervisor.h"
#include "xbox_motion_policy.h"

/* Called under the control lock. The sleep callback must physically disable
 * all drivers before the supervisor is reset for a direction change. */
typedef void (*AutonomyMotorSleep)(void);
#define ACAR_AUTONOMY_LEGACY_MAX_RPM 45.0f
#define ACAR_AUTONOMY_XBOX_MAX_RPM ACAR_XBOX_MAX_WHEEL_RPM
#define ACAR_AUTONOMY_LEGACY_OUTPUT_LIMIT .25f
#define ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT ACAR_XBOX_OUTPUT_LIMIT
bool AutonomyMotor_Apply(MotorSupervisor *motor, const MotorSupervisorConfig *config,
    const float target[MOTOR_COUNT], uint32_t now_ms, AutonomyMotorSleep sleep);
/* The caller must bind this policy to an active Xbox-owned home mission.
 * All direction-change, standstill, fault and feedback guards are identical. */
bool AutonomyMotor_ApplyXboxHome(MotorSupervisor *motor, const MotorSupervisorConfig *config,
    const float target[MOTOR_COUNT], uint32_t now_ms, AutonomyMotorSleep sleep);
#endif
