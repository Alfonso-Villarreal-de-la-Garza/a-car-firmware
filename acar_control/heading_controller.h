#ifndef ACAR_HEADING_CONTROLLER_H
#define ACAR_HEADING_CONTROLLER_H

#include <stdbool.h>

/* CCW radians in the fixed local navigation frame. Output is rad/s.
 * Gains are provisional: (rad/s)/rad, (rad/s)/(rad*s), and (rad/s)/(rad/s). */
typedef struct {
  float kp, ki, kd;
  float max_rate_rad_s, max_accel_rad_s2;
  float tolerance_rad, release_tolerance_rad;
} HeadingControllerConfig;

typedef struct {
  float error_rad, integral, output;
  bool holding, initialized;
} HeadingControllerState;

bool HeadingController_ConfigValid(const HeadingControllerConfig *config);
void HeadingController_Reset(HeadingControllerState *state);
/* Invalid inputs reset the state and return zero. Actuator readiness controls
 * integral accumulation only: an unarmed caller still receives a bounded
 * signed request with which to select its motor directions safely. */
bool HeadingController_Step(const HeadingControllerConfig *config,
    HeadingControllerState *state, float target_rad, float measured_rad,
    float gyro_ccw_rad_s, float dt_s, bool actuator_ready, float *out_turn);

#endif
