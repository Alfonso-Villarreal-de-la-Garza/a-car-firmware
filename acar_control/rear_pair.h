#ifndef REAR_PAIR_H
#define REAR_PAIR_H

#include "speed_controller.h"

#include <stdbool.h>

/* Array order is LF, RF, LB, RB. Rear encoders must already have matching
 * forward signs. The shared rear controller occupies LB; RB is inactive. */
void RearPair_MapFeedback(const float rpm[4],
                           const bool valid[4],
                           float control_rpm[4],
                           bool control_valid[4]);

/* Rejects different rear targets or targets outside [0, 330] RPM.
 * On rejection the destination is unchanged. In-place mapping is supported. */
bool RearPair_MapTargets(const float requested[4], float control[4]);

bool RearPair_GainsEqual(const SpeedControllerConfig *a,
                          const SpeedControllerConfig *b);

#endif
