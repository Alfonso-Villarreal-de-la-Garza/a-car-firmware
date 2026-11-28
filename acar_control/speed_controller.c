#include "speed_controller.h"

#include <math.h>
#include <stddef.h>

void SpeedController_Reset(SpeedControllerState *state)
{
  if (state != NULL)
  {
    *state = (SpeedControllerState){0};
  }
}

static bool ConfigIsValid(const SpeedControllerConfig *config)
{
  return config != NULL &&
         isfinite(config->kp) && config->kp >= 0.0f &&
         isfinite(config->ki) && config->ki >= 0.0f &&
         isfinite(config->kd) && config->kd >= 0.0f &&
         isfinite(config->feedforward_gain) && config->feedforward_gain >= 0.0f &&
         isfinite(config->output_limit) &&
         config->output_limit >= 0.0f && config->output_limit <= 1.0f &&
         isfinite(config->static_feedforward) && config->static_feedforward >= 0.0f &&
         config->static_feedforward <= config->output_limit &&
         isfinite(config->derivative_filter_seconds) &&
         config->derivative_filter_seconds >= 0.0f &&
         (config->kd == 0.0f || config->derivative_filter_seconds > 0.0f);
}

bool SpeedController_Step(const SpeedControllerConfig *config,
                          SpeedControllerState *state,
                          float target_rpm,
                          float measured_rpm,
                          float elapsed_seconds,
                          float *output)
{
  if (output == NULL)
  {
    SpeedController_Reset(state);
    return false;
  }
  *output = 0.0f;
  if (!ConfigIsValid(config) || state == NULL ||
      !isfinite(target_rpm) || target_rpm < 0.0f ||
      !isfinite(measured_rpm) ||
      !isfinite(elapsed_seconds) || elapsed_seconds <= 0.0f ||
      !isfinite(state->integral) || !isfinite(state->previous_measurement) ||
      !isfinite(state->derivative))
  {
    SpeedController_Reset(state);
    return false;
  }

  float derivative = 0.0f;
  if (state->initialized && config->kd > 0.0f)
  {
    float raw_derivative = (measured_rpm - state->previous_measurement) /
                           elapsed_seconds;
    float weight = elapsed_seconds /
                   (config->derivative_filter_seconds + elapsed_seconds);
    derivative = state->derivative +
                 weight * (raw_derivative - state->derivative);
  }

  float error = target_rpm - measured_rpm;
  float integral = config->ki > 0.0f ? state->integral : 0.0f;
  float increment = config->ki * error * elapsed_seconds;
  float base = (target_rpm > 0.0f ? config->static_feedforward : 0.0f) +
               config->feedforward_gain * target_rpm +
               config->kp * error - config->kd * derivative;
  float candidate = base + integral + increment;
  if (!isfinite(derivative) || !isfinite(increment) ||
      !isfinite(base) || !isfinite(candidate))
  {
    SpeedController_Reset(state);
    return false;
  }

  /* Integrate only if the step does not push farther into saturation. */
  bool saturating_high = candidate > config->output_limit && increment > 0.0f;
  bool saturating_low = candidate < 0.0f && increment < 0.0f;
  if (!saturating_high && !saturating_low)
  {
    integral += increment;
  }
  float command = base + integral;
  *output = fminf(config->output_limit, fmaxf(0.0f, command));
  state->integral = integral;
  state->previous_measurement = measured_rpm;
  state->derivative = derivative;
  state->initialized = true;
  return true;
}
