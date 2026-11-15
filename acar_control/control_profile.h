#ifndef CONTROL_PROFILE_H
#define CONTROL_PROFILE_H

#include <stdbool.h>
#include <math.h>

#if defined(ACAR_DRV8871_BENCH) && defined(ACAR_DRV8871_THREE)
#error Select one DRV8871 bench profile
#endif

#if defined(ACAR_DRV8871_BENCH)
#define CONTROL_MOTOR_MASK 0x01U
#define CONTROL_UNIDIRECTIONAL 1
#elif defined(ACAR_DRV8871_THREE)
#define CONTROL_MOTOR_MASK 0x07U
#define CONTROL_UNIDIRECTIONAL 1
#else
#define CONTROL_MOTOR_MASK 0x0FU
#define CONTROL_UNIDIRECTIONAL 0
#endif

static inline bool ControlProfile_WheelEnabled(unsigned wheel)
{
  return wheel < 4U && (CONTROL_MOTOR_MASK & (1U << wheel)) != 0U;
}

static inline bool ControlProfile_ConfigurationAllowed(unsigned wheel,
                                                       bool forward_phase)
{
  return ControlProfile_WheelEnabled(wheel) &&
         (!CONTROL_UNIDIRECTIONAL || !forward_phase);
}

static inline bool ControlProfile_TargetAllowed(unsigned wheel, float target)
{
  return wheel < 4U && isfinite(target) &&
         (ControlProfile_WheelEnabled(wheel) || target == 0.0f) &&
         (!CONTROL_UNIDIRECTIONAL || target >= 0.0f);
}

#endif
