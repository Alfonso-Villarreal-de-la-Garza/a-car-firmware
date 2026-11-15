#ifndef CONTROL_PROFILE_H
#define CONTROL_PROFILE_H

#include <stdbool.h>
#include <math.h>
#include <stddef.h>

#if (defined(ACAR_DRV8871_BENCH) + defined(ACAR_DRV8871_THREE) + defined(ACAR_DRV8871_REAR_PAIR)) > 1
#error Select one DRV8871 bench profile
#endif

#if defined(ACAR_DRV8871_BENCH)
#define CONTROL_MOTOR_MASK 0x01U
#define CONTROL_UNIDIRECTIONAL 1
#elif defined(ACAR_DRV8871_THREE)
#define CONTROL_MOTOR_MASK 0x07U
#define CONTROL_UNIDIRECTIONAL 1
#elif defined(ACAR_DRV8871_REAR_PAIR)
#define CONTROL_MOTOR_MASK 0x07U
#define CONTROL_ENCODER_MASK 0x0FU
#define CONTROL_UNIDIRECTIONAL 1
#else
#define CONTROL_MOTOR_MASK 0x0FU
#define CONTROL_UNIDIRECTIONAL 0
#endif

#ifndef CONTROL_ENCODER_MASK
#define CONTROL_ENCODER_MASK CONTROL_MOTOR_MASK
#endif

static inline bool ControlProfile_EncoderEnabled(unsigned wheel)
{
  return wheel < 4U && (CONTROL_ENCODER_MASK & (1U << wheel)) != 0U;
}

static inline bool ControlProfile_WheelEnabled(unsigned wheel)
{
  return wheel < 4U && (CONTROL_MOTOR_MASK & (1U << wheel)) != 0U;
}

static inline bool ControlProfile_ConfigurationAllowed(unsigned wheel,
                                                       bool forward_phase)
{
  return ControlProfile_EncoderEnabled(wheel) &&
         (!CONTROL_UNIDIRECTIONAL || !forward_phase);
}

static inline bool ControlProfile_TargetAllowed(unsigned wheel, float target)
{
  return wheel < 4U && isfinite(target) &&
         (ControlProfile_EncoderEnabled(wheel) || target == 0.0f) &&
         (!CONTROL_UNIDIRECTIONAL || target >= 0.0f);
}

static inline bool ControlProfile_ArmConfigurationValid(const float targets[4],
                                                       unsigned configured)
{
  if (targets == NULL) { return false; }
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    if (!isfinite(targets[wheel]) ||
        (targets[wheel] != 0.0f &&
         (!ControlProfile_WheelEnabled(wheel) || !(configured & (1U << wheel)))))
    {
      return false;
    }
  }
#ifdef ACAR_DRV8871_REAR_PAIR
  if (targets[2] != 0.0f && (configured & 0x0CU) != 0x0CU) { return false; }
#endif
  return true;
}

#endif
