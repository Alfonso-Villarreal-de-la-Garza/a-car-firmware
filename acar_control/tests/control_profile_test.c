#include "../control_profile.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
  assert(!ControlProfile_WheelEnabled(4U));
  assert(!ControlProfile_WheelEnabled(32U));
  assert(!ControlProfile_EncoderEnabled(4U));
  assert(!ControlProfile_EncoderEnabled(32U));
  assert(!ControlProfile_TargetAllowed(4U, 0.0f));
  assert(!ControlProfile_TargetAllowed(0U, NAN));
  assert(!ControlProfile_TargetAllowed(0U, INFINITY));
  float targets[4] = {100.0f, 0.0f, 0.0f, 0.0f};
  assert(!ControlProfile_ArmConfigurationValid(NULL, 15U));
  assert(!ControlProfile_ArmConfigurationValid(targets, 0U));
  assert(ControlProfile_ArmConfigurationValid(targets, 1U));
#ifdef ACAR_DRV8871_REAR_PAIR
  targets[2] = 100.0f;
  assert(ControlProfile_ArmConfigurationValid(targets, 15U));
  /* CFG LB after SET clears RB's bit; ARM must check it again. */
  assert(!ControlProfile_ArmConfigurationValid(targets, 7U));
  targets[3] = 100.0f;
  assert(!ControlProfile_ArmConfigurationValid(targets, 15U));
#endif
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    bool enabled = (CONTROL_MOTOR_MASK & (1U << wheel)) != 0U;
    bool encoder_enabled = (CONTROL_ENCODER_MASK & (1U << wheel)) != 0U;
    assert(ControlProfile_WheelEnabled(wheel) == enabled);
    assert(ControlProfile_EncoderEnabled(wheel) == encoder_enabled);
    assert(ControlProfile_TargetAllowed(wheel, 0.0f));
    assert(ControlProfile_TargetAllowed(wheel, 100.0f) == encoder_enabled);
    assert(ControlProfile_TargetAllowed(wheel, -100.0f) ==
           (encoder_enabled && !CONTROL_UNIDIRECTIONAL));
    assert(ControlProfile_ConfigurationAllowed(wheel, false) == encoder_enabled);
    assert(ControlProfile_ConfigurationAllowed(wheel, true) ==
           (encoder_enabled && !CONTROL_UNIDIRECTIONAL));
  }
#ifdef ACAR_DRV8871_REAR_PAIR
  assert(CONTROL_MOTOR_MASK == 7U);
  assert(CONTROL_ENCODER_MASK == 15U);
#elif defined(ACAR_DRV8871_THREE)
  assert(CONTROL_MOTOR_MASK == 7U);
#elif defined(ACAR_DRV8871_BENCH)
  assert(CONTROL_MOTOR_MASK == 1U);
#else
  assert(CONTROL_MOTOR_MASK == 15U);
#endif
  puts("Control profile checks passed");
  return 0;
}
