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
  /* Fresh stationary observations may accumulate while a fault stays latched. */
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
static void CheckStaticFeedforwardStopAndValidation(void)
{
  MotorSupervisor state;MotorSupervisor_Init(&state);MotorSupervisorConfig config=TestConfig();
  const float targets[4]={-2,2,-2,2},zero[4]={0};
  for(unsigned w=0;w<4;w++){
    config.speed[w].ki=.006f;config.speed[w].feedforward_gain=.003f;
    config.speed[w].output_limit=.25f;config.speed[w].static_feedforward=.14f;
  }
  assert(MotorSupervisor_Command(&state,targets,0));Standstill(&state,0);
  assert(MotorSupervisor_Arm(&state,&config,500));
  MotorSupervisor_Update(&state,stopped_rpm,valid_feedback,0,510,.01f);
  for(unsigned w=0;w<4;w++){
    assert(state.direction[w]==(w%2?1:-1));
    assert(state.duty[w]>.15f&&state.duty[w]<.151f);
  }
  assert(MotorSupervisor_Command(&state,zero,520));
  MotorSupervisor_Update(&state,stopped_rpm,valid_feedback,0,520,.01f);
  for(unsigned w=0;w<4;w++)assert(state.duty[w]==0&&!state.controller[w].initialized);
  MotorSupervisor_Stop(&state);AssertOff(&state);
  const float bad[]={-.01f,.25001f,NAN,INFINITY};
  for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++){
    MotorSupervisor_Init(&state);assert(MotorSupervisor_Command(&state,targets,0));Standstill(&state,0);
    config.speed[0].static_feedforward=bad[i];
    assert(!MotorSupervisor_Arm(&state,&config,500));AssertOff(&state);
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

static MotorSupervisorConfig ResponseConfig(void)
{
  MotorSupervisorConfig config = TestConfig();
  config.ramp_rpm_per_second = 2000.0f;
  config.response = (MotorResponseConfig){
    .enabled = true, .min_target_rpm = 40.0f, .min_ramped_rpm = 30.0f,
    .min_duty = 0.2f, .min_revolutions = 0.1f, .window_ms = 1000U
  };
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    config.speed[wheel].kp = 0.001f;
    config.speed[wheel].feedforward_gain = 0.003f;
    config.speed[wheel].output_limit = 1.0f;
  }
  return config;
}

static void StartResponse(MotorSupervisor *state, MotorSupervisorConfig *config,
                           uint32_t start, float target)
{
  float targets[4] = {target, target, target, target};
  MotorSupervisor_Init(state);
  Standstill(state, start);
  assert(MotorSupervisor_Command(state, targets, start + 500U));
  assert(MotorSupervisor_Arm(state, config, start + 500U));
}

static bool RunResponse(MotorSupervisor *state, const float rpm[4], uint32_t start,
                         uint32_t elapsed, float target)
{
  float targets[4] = {target, target, target, target};
  uint32_t now = start + 500U + elapsed;
  if (elapsed % 100U == 0U) { assert(MotorSupervisor_Command(state, targets, now)); }
  MotorSupervisor_Update(state, rpm, valid_feedback, 0, now, 0.01f);
  return state->status == MOTOR_FAULT;
}

static void CheckResponseGuard(void)
{
  // Replay the observed useful front feedback and missing-channel chatter:
  // absolute speed is nonzero at the back, but signed net rotation is absent.
  MotorSupervisor state;
  MotorSupervisorConfig config = ResponseConfig();
  StartResponse(&state, &config, 0, 330);
  bool faulted = false;
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    float rpm[4] = {328.607f, 339.208f, elapsed % 20U ? -5.3f : 5.3f, 0};
    if (RunResponse(&state, rpm, 0, elapsed, 330)) { faulted = true; break; }
  }
  assert(faulted && state.faults == MOTOR_FAULT_RESPONSE);
  assert(state.response_fault_mask == 12U);
  AssertOff(&state);

  // Each individual wheel is identified, rather than reporting a generic stop.
  for (unsigned failed = 0; failed < MOTOR_COUNT; ++failed) {
    StartResponse(&state, &config, 0, 330);
    faulted = false;
    for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
      float rpm[4] = {330, 330, 330, 330};
      rpm[failed] = 0;
      if (RunResponse(&state, rpm, 0, elapsed, 330)) { faulted = true; break; }
    }
    assert(faulted && state.response_fault_mask == (uint8_t)(1U << failed));
    AssertOff(&state);
  }

  // Healthy progress remains active across repeated windows and timer wrap.
  uint32_t start = UINT32_MAX - 700U;
  StartResponse(&state, &config, start, 330);
  const float moving[4] = {330, 330, 330, 330};
  for (uint32_t elapsed = 10; elapsed <= 3500; elapsed += 10) {
    assert(!RunResponse(&state, moving, start, elapsed, 330));
  }
  assert(state.enabled && state.response_fault_mask == 0U);

  StartResponse(&state, &config, start, 330);
  faulted = false;
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    if (RunResponse(&state, stopped_rpm, start, elapsed, 330)) { faulted = true; break; }
  }
  assert(faulted && state.response_fault_mask == 15U);

  // Correct reverse feedback is positive progress in the commanded direction.
  const float reversing[4] = {-100, -100, -100, -100};
  StartResponse(&state, &config, 0, -330);
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    assert(!RunResponse(&state, reversing, 0, elapsed, -330));
  }
  StartResponse(&state, &config, 0, 330);
  faulted = false;
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    if (RunResponse(&state, reversing, 0, elapsed, 330)) { faulted = true; break; }
  }
  assert(faulted && state.response_fault_mask == 15U);

  // Disabled/default profiles and genuinely low demand are not watched.
  config.response.enabled = false;
  StartResponse(&state, &config, 0, 330);
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    assert(!RunResponse(&state, stopped_rpm, 0, elapsed, 330));
  }
  config.response.enabled = true;
  StartResponse(&state, &config, 0, 20);
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    assert(!RunResponse(&state, stopped_rpm, 0, elapsed, 20));
  }
  config.speed[0].output_limit = config.speed[1].output_limit = 0.1f;
  config.speed[2].output_limit = config.speed[3].output_limit = 0.1f;
  StartResponse(&state, &config, 0, 330);
  for (uint32_t elapsed = 10; elapsed <= 2500; elapsed += 10) {
    assert(!RunResponse(&state, stopped_rpm, 0, elapsed, 330));
  }
}

static void CheckExplicitRecovery(void)
{
  MotorSupervisor state;
  MotorSupervisorConfig config;
  StartFourWheelPid(&state, &config);
  assert(!MotorSupervisor_Recover(&state, 520));  // Active outputs cannot recover.
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 4, 530, 0.01f);
  assert(state.driver_fault_mask == 4 && state.live_driver_fault_mask == 4);
  assert(!MotorSupervisor_Recover(&state, 530));
  for (uint32_t now = 540; now < 1040; now += 10) {
    MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0, now, 0.01f);
    assert(state.status == MOTOR_FAULT && !MotorSupervisor_Recover(&state, now));
  }
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0, 1040, 0.01f);
  assert(state.driver_fault_mask == 4 && state.live_driver_fault_mask == 0);
  assert(state.live_feedback_valid_mask == 15U);
  assert(MotorSupervisor_RecoveryReady(&state, 1040));
  assert(MotorSupervisor_Recover(&state, 1040));
  AssertOff(&state);
  assert(state.status == MOTOR_DISARMED && state.faults == 0);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) { assert(state.targets[wheel] == 0); }
  assert(state.tracking_standstill && state.tracking_driver_clear);
  assert(!MotorSupervisor_RecoveryReady(&state, 1040));
  assert(!MotorSupervisor_Recover(&state, 1040));

  // A cleared physical line does not clear the software latch by itself.
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 2, 1050, 0.01f);
  const float still_moving[4] = {0, 0, 15, 0};
  for (uint32_t now = 1060; now <= 1700; now += 10) {
    MotorSupervisor_Update(&state, still_moving, valid_feedback, 0, now, 0.01f);
  }
  assert(state.status == MOTOR_FAULT && !MotorSupervisor_Recover(&state, 1700));
  Standstill(&state, 1710);
  assert(!MotorSupervisor_Recover(&state, 2261));  // Last feedback is 51 ms old.
  bool invalid[4] = {true, true, false, true};
  MotorSupervisor_Update(&state, stopped_rpm, invalid, 0, 2270, 0.01f);
  assert(state.live_feedback_valid_mask == 11U && !state.tracking_standstill);
  assert(!MotorSupervisor_RecoveryReady(&state, 2270));
  assert(!MotorSupervisor_Recover(&state, 2270));
  Standstill(&state, 2280);
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 1, 2790, 0.01f);
  assert(!MotorSupervisor_Recover(&state, 2790));
  Standstill(&state, 2800);
  assert(MotorSupervisor_RecoveryReady(&state, 3300));
  assert(MotorSupervisor_Recover(&state, 3300));

  // Timing-invalid and nonfinite feedback cannot inherit an old ready state.
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 0, 3310, 0.0f);
  assert(state.live_feedback_valid_mask == 0U);
  assert(!MotorSupervisor_RecoveryReady(&state, 3310));
  Standstill(&state, 3320);
  assert(MotorSupervisor_RecoveryReady(&state, 3820));
  const float not_finite[4] = {0, NAN, 0, 0};
  MotorSupervisor_Update(&state, not_finite, valid_feedback, 0, 3830, 0.01f);
  assert(state.live_feedback_valid_mask == 13U);
  assert(!MotorSupervisor_RecoveryReady(&state, 3830));
  Standstill(&state, 3840);
  assert(MotorSupervisor_RecoveryReady(&state, 4340));
  MotorSupervisor_Update(&state, NULL, NULL, 0, 4350, 0.01f);
  assert(state.live_feedback_valid_mask == 0U && !state.tracking_standstill);
  assert(!MotorSupervisor_RecoveryReady(&state, 4350));

  // The same dwell and freshness rules work through the millisecond wrap.
  MotorSupervisor_Init(&state);
  uint32_t first = UINT32_MAX - 200U;
  MotorSupervisor_Update(&state, stopped_rpm, valid_feedback, 1, first, 0.01f);
  Standstill(&state, first + 10U);
  assert(MotorSupervisor_Recover(&state, first + 510U));
  assert(!MotorSupervisor_Recover(NULL, 0));
  assert(!MotorSupervisor_RecoveryReady(NULL, 0));
}

int main(void)
{
  CheckStaticFeedforwardStopAndValidation();
  CheckTimeoutClearsFourWheelMotion();
  CheckFailedCommandClearsFourWheelMotion();
  CheckThreeIndependentPidStates();
  CheckResponseGuard();
  CheckExplicitRecovery();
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
