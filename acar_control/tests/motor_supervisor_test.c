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

static void AssertFaultClearsMotion(const MotorSupervisor *state,
                                    uint32_t expected_faults)
{
  AssertOff(state);
  assert(state->status == MOTOR_FAULT);
  assert(state->faults == expected_faults);
  assert(!state->tracking_standstill);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    assert(state->targets[wheel] == 0.0f);
    assert(state->ramped_target[wheel] == 0.0f);
    assert(state->controller[wheel].integral == 0.0f);
    assert(state->controller[wheel].previous_measurement == 0.0f);
    assert(state->controller[wheel].derivative == 0.0f);
    assert(!state->controller[wheel].initialized);
  }
}

static void StartFourWheelPid(MotorSupervisor *state,
                              MotorSupervisorConfig *config)
{
  const float targets[MOTOR_COUNT] = {100.0f, 120.0f, 140.0f, 160.0f};
  const float rpm[MOTOR_COUNT] = {0.25f, 0.5f, 0.75f, 1.0f};
  *config = TestConfig();
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    config->speed[wheel].ki = 0.01f;
    config->speed[wheel].kd = 0.00001f;
    config->speed[wheel].derivative_filter_seconds = 0.03f;
  }
  MotorSupervisor_Init(state);
  assert(MotorSupervisor_Command(state, targets, 0U));
  Standstill(state, 0U);
  assert(MotorSupervisor_Arm(state, config, 500U));
  MotorSupervisor_Update(state, stopped_rpm, valid_feedback, 0U, 510U, 0.01f);
  MotorSupervisor_Update(state, rpm, valid_feedback, 0U, 520U, 0.01f);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    assert(state->targets[wheel] != 0.0f);
    assert(state->ramped_target[wheel] > 0.0f);
    assert(state->duty[wheel] > 0.0f);
    assert(state->controller[wheel].initialized);
    assert(state->controller[wheel].integral > 0.0f);
    assert(state->controller[wheel].previous_measurement > 0.0f);
    assert(state->controller[wheel].derivative > 0.0f);
  }
}

static void CheckTimeoutClearsFourWheelMotion(void)
{
  MotorSupervisor state;
  MotorSupervisorConfig config;
  const float rpm[MOTOR_COUNT] = {0.25f, 0.5f, 0.75f, 1.0f};
  const float new_targets[MOTOR_COUNT] = {50.0f, 60.0f, 70.0f, 80.0f};
  StartFourWheelPid(&state, &config);
  for (uint32_t now_ms = 530U; now_ms < 1000U; now_ms += 10U)
  {
    MotorSupervisor_Update(&state, rpm, valid_feedback, 0U, now_ms, 0.01f);
    assert(state.status == MOTOR_ACTIVE && state.enabled);
  }
  MotorSupervisor_Update(&state, rpm, valid_feedback, 0U, 1000U, 0.01f);
  AssertFaultClearsMotion(&state, MOTOR_FAULT_TIMEOUT);
  assert(!MotorSupervisor_Command(&state, new_targets, 1001U));
  assert(!MotorSupervisor_Arm(&state, &config, 1001U));
  AssertFaultClearsMotion(&state, MOTOR_FAULT_TIMEOUT);

  /* A later driver fault must accumulate without clearing the first cause. */
  MotorSupervisor_Update(&state, rpm, valid_feedback, 2U, 1010U, 0.01f);
  AssertFaultClearsMotion(&state, MOTOR_FAULT_TIMEOUT | MOTOR_FAULT_DRIVER);
  assert(state.driver_fault_mask == 2U);
  MotorSupervisor_Update(&state, rpm, valid_feedback, 0U, 1020U, 0.01f);
  AssertFaultClearsMotion(&state, MOTOR_FAULT_TIMEOUT | MOTOR_FAULT_DRIVER);
  assert(state.driver_fault_mask == 2U);

  MotorSupervisor_Stop(&state);
  assert(state.status == MOTOR_DISARMED && state.faults == 0U);
  assert(state.driver_fault_mask == 0U);
  Standstill(&state, 2000U);
  assert(MotorSupervisor_Arm(&state, &config, 2500U));
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 2510U, 0.01f);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    assert(state.targets[wheel] == 0.0f && state.ramped_target[wheel] == 0.0f);
    assert(state.duty[wheel] == 0.0f && !state.controller[wheel].initialized);
  }
}

static void CheckFailedCommandClearsFourWheelMotion(void)
{
  const float invalid_targets[MOTOR_COUNT] = {50.0f, 60.0f, 70.0f, 331.0f};
  for (unsigned variant = 0; variant < 2U; ++variant)
  {
    MotorSupervisor state;
    MotorSupervisorConfig config;
    StartFourWheelPid(&state, &config);
    /* NULL is the UART-fault path; an invalid fourth target exercises
     * rejection after inspecting the other three command values. */
    assert(!MotorSupervisor_Command(&state,
                                    variant == 0U ? NULL : invalid_targets, 530U));
    AssertFaultClearsMotion(&state, MOTOR_FAULT_COMMAND);
    assert(!MotorSupervisor_Arm(&state, &config, 530U));
    MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0U, 540U, 0.01f);
    AssertFaultClearsMotion(&state, MOTOR_FAULT_COMMAND);
  }
}

static void CheckThreeIndependentPidStates(void)
{
  MotorSupervisor state;
  MotorSupervisorConfig config = {.ramp_rpm_per_second = 200.0f};
  const float targets[MOTOR_COUNT] = {100.0f, 120.0f, 140.0f, 0.0f};
  for (unsigned wheel = 0; wheel < 3U; ++wheel)
  {
    config.speed[wheel] = (SpeedControllerConfig){
      .kp = 0.002f + 0.001f * wheel,
      .ki = 0.01f + 0.005f * wheel,
      .kd = 0.00001f,
      .output_limit = 0.5f,
      .derivative_filter_seconds = 0.03f
    };
  }
  MotorSupervisor_Init(&state);
  assert(MotorSupervisor_Command(&state, targets, 0U));
  Standstill(&state, 0U);
  assert(MotorSupervisor_Arm(&state, &config, 500U));
  const float first_rpm[MOTOR_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
  MotorSupervisor_Update(&state, first_rpm, valid_feedback, 0U, 510U, 0.01f);
  const float second_rpm[MOTOR_COUNT] = {1.0f, 2.0f, 3.0f, 0.0f};
  MotorSupervisor_Update(&state, second_rpm, valid_feedback, 0U, 520U, 0.01f);
  for (unsigned wheel = 0; wheel < 3U; ++wheel)
  {
    assert(state.controller[wheel].initialized);
    assert(state.controller[wheel].integral > 0.0f);
    assert(state.controller[wheel].derivative > 0.0f);
    assert(state.duty[wheel] > 0.0f);
  }
  assert(state.duty[3] == 0.0f && !state.controller[3].initialized);

  MotorSupervisor unperturbed = state;
  const float unchanged_rpm[MOTOR_COUNT] = {1.0f, 2.0f, 3.0f, 0.0f};
  const float changed_lf_rpm[MOTOR_COUNT] = {5.0f, 2.0f, 3.0f, 0.0f};
  MotorSupervisor_Update(&state, changed_lf_rpm, valid_feedback, 0U, 530U, 0.01f);
  MotorSupervisor_Update(&unperturbed, unchanged_rpm, valid_feedback, 0U, 530U, 0.01f);
  assert(state.duty[0] != unperturbed.duty[0]);
  assert(state.controller[0].derivative != unperturbed.controller[0].derivative);
  for (unsigned wheel = 1; wheel < 3U; ++wheel)
  {
    assert(state.duty[wheel] == unperturbed.duty[wheel]);
    assert(state.controller[wheel].integral == unperturbed.controller[wheel].integral);
    assert(state.controller[wheel].derivative == unperturbed.controller[wheel].derivative);
    assert(state.controller[wheel].previous_measurement ==
           unperturbed.controller[wheel].previous_measurement);
  }
  assert(state.duty[3] == 0.0f && !state.controller[3].initialized);
}

int main(void)
{
  CheckTimeoutClearsFourWheelMotion();
  CheckFailedCommandClearsFourWheelMotion();
  CheckThreeIndependentPidStates();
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
