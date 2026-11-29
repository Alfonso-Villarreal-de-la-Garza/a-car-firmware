#include "../motor_supervisor.h"
#include "../rear_pair.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void CheckFeedbackMapping(void)
{
  float rpm[4] = {40.0f, 60.0f, 100.0f, 140.0f};
  bool valid[4] = {true, true, true, true};
  float mapped[4];
  bool mapped_valid[4];
  RearPair_MapFeedback(rpm, valid, mapped, mapped_valid);
  assert(mapped[0] == 40.0f && mapped[1] == 60.0f && mapped[2] == 120.0f);
  assert(mapped_valid[0] && mapped_valid[1] && mapped_valid[2]);
  assert(mapped[3] == 0.0f && mapped_valid[3]);

  valid[3] = false;
  RearPair_MapFeedback(rpm, valid, mapped, mapped_valid);
  assert(!mapped_valid[2] && mapped[2] == 0.0f);
  valid[3] = true;
  rpm[2] = NAN;
  RearPair_MapFeedback(rpm, valid, mapped, mapped_valid);
  assert(!mapped_valid[2]);
  rpm[2] = -100.0f;
  rpm[3] = -140.0f;
  RearPair_MapFeedback(rpm, valid, rpm, valid);
  assert(rpm[2] == -120.0f && valid[2]);
  assert(rpm[3] == 0.0f && valid[3]);
}

static void CheckTargetMapping(void)
{
  float requested[4] = {80.0f, 90.0f, 100.0f, 100.0f};
  float mapped[4] = {1.0f, 2.0f, 3.0f, 4.0f};
  assert(RearPair_MapTargets(requested, mapped));
  assert(mapped[0] == 80.0f && mapped[1] == 90.0f);
  assert(mapped[2] == 100.0f && mapped[3] == 0.0f);
  requested[3] = 101.0f;
  assert(!RearPair_MapTargets(requested, mapped));
  assert(mapped[0] == 80.0f && mapped[2] == 100.0f && mapped[3] == 0.0f);
  requested[2] = requested[3] = -1.0f;
  assert(!RearPair_MapTargets(requested, mapped));
  requested[2] = requested[3] = 331.0f;
  assert(!RearPair_MapTargets(requested, mapped));
  requested[2] = requested[3] = 100.0f;
  requested[0] = NAN;
  assert(!RearPair_MapTargets(requested, mapped));
  assert(mapped[0] == 80.0f && mapped[1] == 90.0f && mapped[2] == 100.0f);
  requested[0] = 80.0f;
  assert(RearPair_MapTargets(requested, requested));
  assert(requested[2] == 100.0f && requested[3] == 0.0f);
}

static void CheckGainComparison(void)
{
  SpeedControllerConfig first = {
    .kp = 0.002f, .ki = 0.01f, .kd = 0.00001f,
    .feedforward_gain = 0.001f, .output_limit = 0.4f,
    .derivative_filter_seconds = 0.03f
  };
  SpeedControllerConfig same = first;
  assert(RearPair_GainsEqual(&first, &same));
  same.kp = 0.003f;
  assert(!RearPair_GainsEqual(&first, &same));
  same = first;
  same.ki = 0.02f;
  assert(!RearPair_GainsEqual(&first, &same));
  same = first;
  same.kd = 0.00002f;
  assert(!RearPair_GainsEqual(&first, &same));
  same = first;
  same.feedforward_gain = 0.002f;
  assert(!RearPair_GainsEqual(&first, &same));
  same = first;
  same.output_limit = 0.3f;
  assert(!RearPair_GainsEqual(&first, &same));
  same = first;
  same.derivative_filter_seconds = 0.04f;
  assert(!RearPair_GainsEqual(&first, &same));
  same=first;same.static_feedforward=.14f;
  assert(!RearPair_GainsEqual(&first,&same));
  same=first;same.integral_recovery_max_target_rpm=5;
  assert(!RearPair_GainsEqual(&first,&same));
  same=first;same.integral_recovery_quiet_rpm=.1f;
  assert(!RearPair_GainsEqual(&first,&same));
  same=first;same.integral_recovery_seconds=.2f;
  assert(!RearPair_GainsEqual(&first,&same));
}

static void CheckThreeControllersAndRearFault(void)
{
  MotorSupervisor state;
  MotorSupervisorConfig config = {.ramp_rpm_per_second = 200.0f};
  for (unsigned controller = 0; controller < 3U; ++controller)
  {
    config.speed[controller] = (SpeedControllerConfig){
      .kp = 0.002f, .ki = 0.01f, .kd = 0.00001f,
      .output_limit = 0.5f, .derivative_filter_seconds = 0.03f
    };
  }
  const float requested[4] = {80.0f, 90.0f, 100.0f, 100.0f};
  float target[4];
  float rpm[4] = {0};
  bool valid[4] = {true, true, true, true};
  float mapped_rpm[4];
  bool mapped_valid[4];
  assert(RearPair_MapTargets(requested, target));
  MotorSupervisor_Init(&state);
  assert(MotorSupervisor_Command(&state, target, 0U));
  RearPair_MapFeedback(rpm, valid, mapped_rpm, mapped_valid);
  for (unsigned now = 0; now <= 500U; now += 10U)
  {
    MotorSupervisor_Update(&state, mapped_rpm, mapped_valid, 0U, now, 0.01f);
  }
  assert(MotorSupervisor_Arm(&state, &config, 500U));
  MotorSupervisor_Update(&state, mapped_rpm, mapped_valid, 0U, 510U, 0.01f);
  rpm[0] = 1.0f;
  rpm[1] = 2.0f;
  rpm[2] = 2.0f;
  rpm[3] = 4.0f;
  RearPair_MapFeedback(rpm, valid, mapped_rpm, mapped_valid);
  MotorSupervisor_Update(&state, mapped_rpm, mapped_valid, 0U, 520U, 0.01f);
  assert(state.controller[0].previous_measurement == 1.0f);
  assert(state.controller[1].previous_measurement == 2.0f);
  assert(state.controller[2].previous_measurement == 3.0f);
  for (unsigned controller = 0; controller < 3U; ++controller)
  {
    assert(state.controller[controller].initialized && state.duty[controller] > 0.0f);
  }
  assert(!state.controller[3].initialized && state.duty[3] == 0.0f);

  valid[3] = false;
  RearPair_MapFeedback(rpm, valid, mapped_rpm, mapped_valid);
  MotorSupervisor_Update(&state, mapped_rpm, mapped_valid, 0U, 530U, 0.01f);
  assert(!state.enabled && (state.faults & MOTOR_FAULT_FEEDBACK));
  for (unsigned controller = 0; controller < MOTOR_COUNT; ++controller)
  {
    assert(state.duty[controller] == 0.0f);
  }
}

int main(void)
{
  CheckFeedbackMapping();
  CheckTargetMapping();
  CheckGainComparison();
  CheckThreeControllersAndRearFault();
  puts("Rear-pair mapping regression checks passed");
  return 0;
}
