#include "rear_pair.h"

#include <math.h>
#include <stddef.h>

void RearPair_MapFeedback(const float rpm[4],
                           const bool valid[4],
                           float control_rpm[4],
                           bool control_valid[4])
{
  if (control_rpm == NULL || control_valid == NULL)
  {
    return;
  }
  float mapped_rpm[4] = {0};
  bool mapped_valid[4] = {false, false, false, true};
  if (rpm != NULL && valid != NULL)
  {
    for (unsigned front = 0; front < 2U; ++front)
    {
      mapped_rpm[front] = rpm[front];
      mapped_valid[front] = valid[front] && isfinite(rpm[front]);
    }
    mapped_valid[2] = valid[2] && valid[3] &&
                      isfinite(rpm[2]) && isfinite(rpm[3]);
    if (mapped_valid[2])
    {
      mapped_rpm[2] = 0.5f * rpm[2] + 0.5f * rpm[3];
    }
  }
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    control_rpm[wheel] = mapped_rpm[wheel];
    control_valid[wheel] = mapped_valid[wheel];
  }
}

bool RearPair_MapTargets(const float requested[4], float control[4])
{
  if (requested == NULL || control == NULL)
  {
    return false;
  }
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    if (!isfinite(requested[wheel]) || requested[wheel] < 0.0f ||
        requested[wheel] > 330.0f)
    {
      return false;
    }
  }
  if (requested[2] != requested[3])
  {
    return false;
  }
  control[0] = requested[0];
  control[1] = requested[1];
  control[2] = requested[2];
  control[3] = 0.0f;
  return true;
}

bool RearPair_GainsEqual(const SpeedControllerConfig *a,
                          const SpeedControllerConfig *b)
{
  return a != NULL && b != NULL &&
         a->kp == b->kp && a->ki == b->ki && a->kd == b->kd &&
         a->feedforward_gain == b->feedforward_gain &&
         a->static_feedforward == b->static_feedforward &&
         a->integral_recovery_max_target_rpm == b->integral_recovery_max_target_rpm &&
         a->integral_recovery_quiet_rpm == b->integral_recovery_quiet_rpm &&
         a->integral_recovery_seconds == b->integral_recovery_seconds &&
         a->output_limit == b->output_limit &&
         a->derivative_filter_seconds == b->derivative_filter_seconds;
}
