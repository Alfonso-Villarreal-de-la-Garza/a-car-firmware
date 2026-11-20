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
  }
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
      config->ramp_rpm_per_second <= 0.0f)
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
  state->driver_fault_mask |= driver_fault_mask;
  if (driver_fault_mask != 0U)
  {
    LatchFault(state, MOTOR_FAULT_DRIVER);
    return;
  }
  if (state->status == MOTOR_FAULT)
  {
    return;
  }
  if (!isfinite(elapsed_seconds) || elapsed_seconds <= 0.0f ||
      elapsed_seconds > MOTOR_MAX_SAMPLE_SECONDS)
  {
    LatchFault(state, MOTOR_FAULT_TIMING);
    return;
  }

  bool still = true;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel)
  {
    if (rpm == NULL || valid == NULL || !valid[wheel] || !isfinite(rpm[wheel]))
    {
      state->tracking_standstill = false;
      if (state->enabled)
      {
        LatchFault(state, MOTOR_FAULT_FEEDBACK);
      }
      return;
    }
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
  if (!state->enabled)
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
}
