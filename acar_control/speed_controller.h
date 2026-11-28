#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

#include <stdbool.h>

typedef struct
{
  float kp;
  float ki;
  float kd;
  float feedforward_gain;
  float output_limit;
  float derivative_filter_seconds;
  float static_feedforward; /* Duty offset for nonzero target; default zero. */
} SpeedControllerConfig;

typedef struct
{
  float integral;
  float previous_measurement;
  float derivative;
  bool initialized;
} SpeedControllerState;

void SpeedController_Reset(SpeedControllerState *state);

/* Target is a nonnegative speed magnitude. Measurement is positive in the
 * commanded direction. Output is a normalized duty in [0, output_limit].
 * The caller owns direction changes, fault shutdown and elapsed-time limits.
 * Gains use duty/RPM, duty/(RPM*s), duty*s/RPM and duty/RPM respectively.
 * static_feedforward is duty, applied before PID/output saturation only for
 * a nonzero target. PID may cancel it; it is not a minimum output floor.
 * Invalid input resets state, returns false and writes a zero output. */
bool SpeedController_Step(const SpeedControllerConfig *config,
                          SpeedControllerState *state,
                          float target_rpm,
                          float measured_rpm,
                          float elapsed_seconds,
                          float *output);

#endif
