#include "heading_controller.h"
#include <math.h>
#include <stddef.h>

static const float pi = 3.14159265358979323846f;
static bool Between(float value, float lower, float upper)
{ return isfinite(value) && value >= lower && value <= upper; }
static float Clamp(float value, float lower, float upper)
{ return value < lower ? lower : value > upper ? upper : value; }

bool HeadingController_ConfigValid(const HeadingControllerConfig *c)
{
  /* Positive P supplies a signed request while integral accumulation is
   * paused during driver wake and direction-change standstill. */
  return c != NULL && Between(c->kp, .001f, 10) && Between(c->ki, 0, 3) &&
      Between(c->kd, 0, 3) && Between(c->max_rate_rad_s, .000001f, 1) &&
      Between(c->max_accel_rad_s2, .1f, 5) &&
      Between(c->tolerance_rad, .001f, .174533f) &&
      Between(c->release_tolerance_rad, c->tolerance_rad, .349066f);
}

void HeadingController_Reset(HeadingControllerState *state)
{ if (state != NULL) *state = (HeadingControllerState){0}; }

bool HeadingController_Step(const HeadingControllerConfig *c,
    HeadingControllerState *s, float target, float measured, float rate,
    float dt, bool actuator_ready, float *out)
{
  if (out != NULL) *out = 0;
  if (out == NULL || s == NULL || !HeadingController_ConfigValid(c) ||
      !Between(target, -pi, pi) || !Between(measured, -pi, pi) ||
      !Between(rate, -8.727f, 8.727f) || !Between(dt, .001f, .05f) ||
      !isfinite(s->error_rad) || !isfinite(s->integral) || !isfinite(s->output)) {
    HeadingController_Reset(s); return false;
  }
  const float error = remainderf(target - measured, 2 * pi);
  s->error_rad = error;
  if ((s->holding && fabsf(error) <= c->release_tolerance_rad) ||
      (fabsf(error) <= c->tolerance_rad && fabsf(rate) <= .05235988f)) {
    s->holding = true; s->initialized = true;
    s->integral = s->output = 0;
    return true;
  }
  s->holding = false;
  float integral = c->ki > 0 ? Clamp(s->integral, -c->max_rate_rad_s, c->max_rate_rad_s) : 0;
  const float previous = s->initialized ? Clamp(s->output, -c->max_rate_rad_s, c->max_rate_rad_s) : 0;
  const float step = c->max_accel_rad_s2 * dt;
  const float lower = fmaxf(-c->max_rate_rad_s, previous - step);
  const float upper = fminf(c->max_rate_rad_s, previous + step);
  const float base = c->kp * error - c->kd * rate;
  const float increment = actuator_ready ? c->ki * error * dt : 0;
  const float candidate = base + integral + increment;
  if (!isfinite(base) || !isfinite(increment) || !isfinite(candidate)) {
    HeadingController_Reset(s); return false;
  }
  /* Rate and acceleration saturation both prevent further wind-up. The
   * derivative comes directly from gyro rate, avoiding a setpoint kick. */
  if (!(increment > 0 && candidate > upper) && !(increment < 0 && candidate < lower))
    integral = Clamp(integral + increment, -c->max_rate_rad_s, c->max_rate_rad_s);
  s->integral = integral;
  s->output = Clamp(base + integral, lower, upper);
  s->initialized = true;
  *out = s->output;
  return true;
}
