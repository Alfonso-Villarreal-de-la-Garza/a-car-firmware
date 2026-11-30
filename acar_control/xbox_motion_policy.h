#ifndef ACAR_XBOX_MOTION_POLICY_H
#define ACAR_XBOX_MOTION_POLICY_H

#include "vehicle_geometry.h"

/* Xbox autonomous references. These do not grant actuator permission. */
#define ACAR_XBOX_MAX_WHEEL_RPM 264.0f
#define ACAR_XBOX_CRUISE_SPEED_MPS \
  (ACAR_XBOX_MAX_WHEEL_RPM * 3.14159265358979323846f * \
   ACAR_WHEEL_DIAMETER_MM * .001f / 60.0f)
#define ACAR_XBOX_APPROACH_SPEED_MPS .25f
#define ACAR_XBOX_LINEAR_ACCEL_MPS2 .25f
#define ACAR_XBOX_OUTPUT_LIMIT .85f
#define ACAR_XBOX_TURN_RATE_RAD_S .30f
#define ACAR_XBOX_TURN_ACCEL_RAD_S2 .60f

#endif
