#include "motor_supervisor.h"

#include <math.h>
#include <stddef.h>

void MotorSupervisor_Init(MotorSupervisor *state)
{
  if (state != NULL)
  {
    *state = (MotorSupervisor){0};
  }
}

void MotorSupervisor_Stop(MotorSupervisor *state)
{
  MotorSupervisor_Init(state);
}

bool MotorSupervisor_RecoveryReady(const MotorSupervisor *state, uint32_t now_ms)
{
  return !(state == NULL || state->enabled || state->status != MOTOR_FAULT ||
      state->live_driver_fault_mask != 0U || !state->tracking_driver_clear ||
      state->live_feedback_valid_mask != (1U << MOTOR_COUNT) - 1U ||
      now_ms - state->last_driver_update_ms > 50U ||
      now_ms - state->driver_clear_since_ms < MOTOR_STANDSTILL_MS ||
      !state->tracking_standstill || now_ms - state->last_update_ms > 50U ||
      now_ms - state->standstill_since_ms < MOTOR_STANDSTILL_MS);
}

bool MotorSupervisor_Recover(MotorSupervisor *state, uint32_t now_ms)
{
  if (!MotorSupervisor_RecoveryReady(state, now_ms)) { return false; }
  uint32_t feedback_ms = state->last_update_ms;
  uint32_t standstill_ms = state->standstill_since_ms;
  uint32_t driver_ms = state->last_driver_update_ms;
  uint32_t driver_clear_ms = state->driver_clear_since_ms;
  MotorSupervisor_Init(state);
  state->last_update_ms = feedback_ms;
  state->standstill_since_ms = standstill_ms;
  state->tracking_standstill = true;
  state->last_driver_update_ms = driver_ms;
  state->driver_clear_since_ms = driver_clear_ms;
  state->tracking_driver_clear = true;
  state->live_feedback_valid_mask = (1U << MOTOR_COUNT) - 1U;
  return true;
}

static void LatchFault(MotorSupervisor *state, uint32_t fault)
{
  state->faults |= fault;
  state->enabled = false;
  state->status = MOTOR_FAULT;
  state->tracking_standstill = false;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    state->targets[wheel] = 0.0f;
    state->duty[wheel] = 0.0f;
    state->ramped_target[wheel] = 0.0f;
    SpeedController_Reset(&state->controller[wheel]);
    state->response_monitoring[wheel] = false;
  }
}

static bool ResponseConfigValid(const MotorResponseConfig *config)
{
  if (!config->enabled) { return true; }
  return isfinite(config->min_target_rpm) && config->min_target_rpm > 0.0f &&
         config->min_target_rpm <= MOTOR_MAX_TARGET_RPM &&
         isfinite(config->min_ramped_rpm) && config->min_ramped_rpm > 0.0f &&
         config->min_ramped_rpm <= MOTOR_MAX_TARGET_RPM &&
         isfinite(config->min_duty) && config->min_duty >= 0.0f && config->min_duty <= 1.0f &&
         isfinite(config->min_revolutions) && config->min_revolutions > 0.0f &&
         config->window_ms > 0U && config->window_ms <= 10000U;
}

static uint8_t CheckResponse(MotorSupervisor *state, const float rpm[MOTOR_COUNT],
                             uint32_t now_ms, float elapsed_seconds)
{
  const MotorResponseConfig *config = &state->config.response;
  uint8_t failed = 0;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    bool watch = config->enabled && fabsf(state->targets[wheel]) >= config->min_target_rpm &&
        state->ramped_target[wheel] >= config->min_ramped_rpm &&
        state->duty[wheel] >= config->min_duty;
    if (!watch) {
      state->response_monitoring[wheel] = false;
      state->response_revolutions[wheel] = 0.0f;
      continue;
    }
    if (!state->response_monitoring[wheel]) {
      state->response_monitoring[wheel] = true;
      state->response_started_ms[wheel] = now_ms;
      state->response_revolutions[wheel] = 0.0f;
      continue;
    }
    // Signed progress cancels back-and-forth single-count chatter from a
    // missing quadrature channel and detects feedback with the wrong sign.
    state->response_revolutions[wheel] +=
        (float)state->direction[wheel] * rpm[wheel] * elapsed_seconds / 60.0f;
    if (now_ms - state->response_started_ms[wheel] >= config->window_ms) {
      if (!isfinite(state->response_revolutions[wheel]) ||
          state->response_revolutions[wheel] < config->min_revolutions) {
        failed |= (uint8_t)(1U << wheel);
      } else {
        state->response_started_ms[wheel] = now_ms;
        state->response_revolutions[wheel] = 0.0f;
      }
    }
  }
  return failed;
}

bool MotorSupervisor_Command(MotorSupervisor *state,
                              const float targets[MOTOR_COUNT],
                              uint32_t now_ms)
{
  if (state == NULL || state->status == MOTOR_FAULT)
  {
    return false;
  }
  if (targets == NULL)
  {
    LatchFault(state, MOTOR_FAULT_COMMAND);
    return false;
  }
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    if (!isfinite(targets[wheel]) || fabsf(targets[wheel]) > MOTOR_MAX_TARGET_RPM)
    {
      LatchFault(state, MOTOR_FAULT_COMMAND);
      return false;
    }
    int8_t direction = targets[wheel] < 0.0f ? -1 : 1;
    if (state->enabled && targets[wheel] != 0.0f &&
        direction != state->direction[wheel])
    {
      LatchFault(state, MOTOR_FAULT_REVERSAL);
      return false;
    }
  }
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    state->targets[wheel] = targets[wheel];
  }
  state->last_command_ms = now_ms;
  return true;
}

bool MotorSupervisor_Arm(MotorSupervisor *state,
                          const MotorSupervisorConfig *config,
                          uint32_t now_ms)
{
  if (state == NULL || config == NULL || state->status != MOTOR_DISARMED ||
      !state->tracking_standstill ||
      now_ms - state->standstill_since_ms < MOTOR_STANDSTILL_MS ||
      now_ms - state->last_update_ms > 50U ||
      !isfinite(config->ramp_rpm_per_second) ||
      config->ramp_rpm_per_second <= 0.0f || !ResponseConfigValid(&config->response))
  {
    return false;
  }
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    SpeedControllerState temporary = {0};
    float output;
    if ((state->targets[wheel] != 0.0f && config->speed[wheel].kp <= 0.0f &&
         config->speed[wheel].feedforward_gain <= 0.0f) ||
        !SpeedController_Step(&config->speed[wheel], &temporary,
                               0.0f, 0.0f, 0.01f, &output))
    {
      return false;
    }
  }
  state->config = *config;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    state->direction[wheel] = state->targets[wheel] < 0.0f ? -1 : 1;
    state->phase[wheel] = state->direction[wheel] > 0 ?
                          config->forward_phase[wheel] : !config->forward_phase[wheel];
    state->response_monitoring[wheel] = false;
    state->response_revolutions[wheel] = 0.0f;
  }
  state->armed_ms = now_ms;
  state->last_command_ms = now_ms;
  state->status = MOTOR_WAKING;
  state->enabled = true;
  return true;
}

void MotorSupervisor_Update(MotorSupervisor *state,
                             const float rpm[MOTOR_COUNT],
                             const bool valid[MOTOR_COUNT],
                             uint8_t driver_fault_mask,
                             uint32_t now_ms,
                             float elapsed_seconds)
{
  if (state == NULL)
  {
    return;
  }
  bool timing_valid = isfinite(elapsed_seconds) && elapsed_seconds > 0.0f &&
                      elapsed_seconds <= MOTOR_MAX_SAMPLE_SECONDS;
  state->live_feedback_valid_mask = 0;
  if (timing_valid && rpm != NULL && valid != NULL) {
    for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
      if (valid[wheel] && isfinite(rpm[wheel])) {
        state->live_feedback_valid_mask |= (uint8_t)(1U << wheel);
      }
    }
  }
  state->live_driver_fault_mask = driver_fault_mask;
  state->driver_fault_mask |= driver_fault_mask;
  if (driver_fault_mask != 0U ||
      (state->tracking_driver_clear && now_ms - state->last_driver_update_ms > 50U)) {
    state->tracking_driver_clear = false;
  }
  state->last_driver_update_ms = now_ms;
  if (driver_fault_mask == 0U && !state->tracking_driver_clear) {
    state->tracking_driver_clear = true;
    state->driver_clear_since_ms = now_ms;
  }
  if (driver_fault_mask != 0U)
  {
    LatchFault(state, MOTOR_FAULT_DRIVER);
    return;
  }
  if (!timing_valid)
  {
    LatchFault(state, MOTOR_FAULT_TIMING);
    return;
  }

  bool still = true;
  if (state->live_feedback_valid_mask != (1U << MOTOR_COUNT) - 1U) {
    state->tracking_standstill = false;
    if (state->enabled) { LatchFault(state, MOTOR_FAULT_FEEDBACK); }
    return;
  }
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    still = still && fabsf(rpm[wheel]) < 10.0f;
  }
  if (state->tracking_standstill && now_ms - state->last_update_ms > 50U)
  {
    state->tracking_standstill = false;
  }
  state->last_update_ms = now_ms;
  if (!still)
  {
    state->tracking_standstill = false;
  }
  else if (!state->tracking_standstill)
  {
    state->tracking_standstill = true;
    state->standstill_since_ms = now_ms;
  }
  // Continue observing fresh standstill feedback while faulted. Recovery
  // acknowledges a cleared cause; it never re-enables an actuator itself.
  if (state->status == MOTOR_FAULT || !state->enabled)
  {
    return;
  }
  if (now_ms - state->last_command_ms >= MOTOR_COMMAND_TIMEOUT_MS)
  {
    LatchFault(state, MOTOR_FAULT_TIMEOUT);
    return;
  }
  if (state->status == MOTOR_WAKING && now_ms - state->armed_ms < MOTOR_WAKE_MS)
  {
    return;
  }
  state->status = MOTOR_ACTIVE;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    float target = fabsf(state->targets[wheel]);
    if (target == 0.0f)
    {
      state->duty[wheel] = 0.0f;
      state->ramped_target[wheel] = 0.0f;
      SpeedController_Reset(&state->controller[wheel]);
      continue;
    }
    float change = state->config.ramp_rpm_per_second * elapsed_seconds;
    state->ramped_target[wheel] += fminf(change,
                                      fmaxf(-change, target - state->ramped_target[wheel]));
    if (!SpeedController_Step(&state->config.speed[wheel], &state->controller[wheel],
                               state->ramped_target[wheel],
                               state->direction[wheel] * rpm[wheel],
                               elapsed_seconds, &state->duty[wheel]))
    {
      LatchFault(state, MOTOR_FAULT_CONTROLLER);
      return;
    }
  }
  uint8_t response_faults = CheckResponse(state, rpm, now_ms, elapsed_seconds);
  if (response_faults != 0U) {
    state->response_fault_mask |= response_faults;
    LatchFault(state, MOTOR_FAULT_RESPONSE);
  }
}
