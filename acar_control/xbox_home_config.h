#ifndef ACAR_XBOX_HOME_CONFIG_H
#define ACAR_XBOX_HOME_CONFIG_H

#include "pure_pursuit.h"
#include "xbox_motion_policy.h"

/* Explicit Xbox policy; legacy path and heading callers keep their limits. */
static inline PurePursuitConfig ACarXboxHomeConfig(void)
{
  PurePursuitConfig config=PurePursuitConfig_Default();
  config.limit_policy=PURE_PURSUIT_POLICY_XBOX_FAST;
  config.cruise_speed_mps=ACAR_XBOX_CRUISE_SPEED_MPS;
  config.max_wheel_rpm=ACAR_XBOX_MAX_WHEEL_RPM;
  config.linear_accel_mps2=ACAR_XBOX_LINEAR_ACCEL_MPS2;
  config.max_turn_rad_s=ACAR_XBOX_TURN_RATE_RAD_S;
  config.angular_accel_rad_s2=ACAR_XBOX_TURN_ACCEL_RAD_S2;
  config.adaptive_speed=true;
  config.lookahead_time_s=.8f;
  config.max_lookahead_m=.8f;
  config.approach_distance_m=.4f;
  config.approach_speed_mps=ACAR_XBOX_APPROACH_SPEED_MPS;
  config.brake_margin_m=.03f;
  config.coordinate_limit_m=AC_ROUTE_MAX_COORD_MM/1000.0f;
  config.path_length_limit_m=AC_ROUTE_MAX_DIRECT_RETURN_MM/1000.0f;
  return config;
}

/* The closed circuit reuses the taught geometry. Individual taught segments
 * remain bounded by the 200m taught length; its closure stays <=100m. */
static inline PurePursuitConfig ACarXboxCircuitConfig(void)
{
  PurePursuitConfig config=ACarXboxHomeConfig();
  config.path_length_limit_m=AC_ROUTE_MAX_TAUGHT_LENGTH_MM/1000.0f;
  return config;
}

#endif
