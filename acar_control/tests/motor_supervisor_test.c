#include "../motor_supervisor.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float stopped_rpm[MOTOR_COUNT] = {0};
static const bool valid_feedback[MOTOR_COUNT] = {true, true, true, true};

static MotorSupervisorConfig TestConfig(void)
{
  MotorSupervisorConfig config = {.ramp_rpm_per_second = 200.0f};
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    config.speed[wheel].kp = 0.002f;
    config.speed[wheel].output_limit = 0.3f;
    config.forward_phase[wheel] = wheel % 2U == 0U;
  }
  return config;
}

static void Standstill(MotorSupervisor *state, uint32_t start_ms)
{
  for (uint32_t elapsed = 0; elapsed <= MOTOR_STANDSTILL_MS; elapsed += 10U)
  {
    MotorSupervisor_Update(state, stopped_rpm, valid_feedback,
                             0U, start_ms + elapsed, 0.01f);
  }
}

static void AssertOff(const MotorSupervisor *state)
{
  assert(!state->enabled);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    assert(state->duty[wheel] == 0.0f);
  }
}

int main(void)
{
  MotorSupervisor state;
  MotorSupervisorConfig config = TestConfig();
  MotorSupervisor_Init(&state);
  AssertOff(&state);
  assert(state.status == MOTOR_DISARMED);
  assert(!MotorSupervisor_Arm(&state, &config, 0U));
  float targets[MOTOR_COUNT] = {100.0f, 0.0f, 0.0f, -100.0f};
  assert(MotorSupervisor_Command(&state, targets, 0U));
  Standstill(&state, 0U);
  assert(MotorSupervisor_Arm(&state, &config, 500U));
  assert(state.enabled && state.status == MOTOR_WAKING);
  assert(state.phase[0] && state.phase[3]);
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 501U, 0.001f);
  assert(state.status == MOTOR_WAKING && state.duty[0] == 0.0f);
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 502U, 0.001f);
  assert(state.status == MOTOR_ACTIVE);
  assert(fabsf(state.ramped_target[0] - 0.2f) < 0.0001f);
  assert(state.duty[0] > 0.0f && state.duty[0] <= 0.3f);
  assert(state.duty[3] > 0.0f && state.duty[1] == 0.0f);

  targets[0] = 0.0f;
  assert(MotorSupervisor_Command(&state, targets, 510U));
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 510U, 0.008f);
  assert(state.duty[0] == 0.0f && !state.controller[0].initialized);
  targets[0] = -100.0f;
  assert(!MotorSupervisor_Command(&state, targets, 520U));
  AssertOff(&state);
  assert(state.faults & MOTOR_FAULT_REVERSAL);
  assert(!MotorSupervisor_Arm(&state, &config, 520U));

  MotorSupervisor_Stop(&state);
  AssertOff(&state);
  assert(state.faults == 0U);
  config = (MotorSupervisorConfig){.ramp_rpm_per_second = 200.0f};
  Standstill(&state, 1000U);
  assert(MotorSupervisor_Arm(&state, &config, 1500U));
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 2000U, 0.01f);
  AssertOff(&state);
  assert(state.faults & MOTOR_FAULT_TIMEOUT);

  MotorSupervisor_Stop(&state);
  config = TestConfig();
  Standstill(&state, 3000U);
  assert(MotorSupervisor_Arm(&state, &config, 3500U));
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 4U, 3510U, 0.01f);
  AssertOff(&state);
  assert(state.driver_fault_mask == 4U && state.faults & MOTOR_FAULT_DRIVER);

  MotorSupervisor_Stop(&state);
  Standstill(&state, 4000U);
  assert(MotorSupervisor_Arm(&state, &config, 4500U));
  bool invalid_feedback[MOTOR_COUNT] = {true, false, true, true};
  MotorSupervisor_Update(&state, stopped_rpm, invalid_feedback, 0U, 4510U, 0.01f);
  AssertOff(&state);
  assert(state.faults & MOTOR_FAULT_FEEDBACK);

  MotorSupervisor_Stop(&state);
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 5000U, 0.0f);
  AssertOff(&state);
  assert(state.faults & MOTOR_FAULT_TIMING);

  MotorSupervisor_Stop(&state);
  Standstill(&state, 6000U);
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 7000U, 0.01f);
  assert(!MotorSupervisor_Arm(&state, &config, 7000U));
  puts("Motor supervisor regression checks passed");
  return 0;
}
