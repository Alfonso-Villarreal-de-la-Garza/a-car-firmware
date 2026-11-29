#ifndef ACAR_XBOX_HOME_CONFIG_H
#define ACAR_XBOX_HOME_CONFIG_H

#include "pure_pursuit.h"

/* Explicit Xbox policy; legacy path and heading callers keep their limits. */
static inline PurePursuitConfig ACarXboxHomeConfig(void)
{
  PurePursuitConfig config=PurePursuitConfig_Default();
  config.limit_policy=PURE_PURSUIT_POLICY_XBOX_FAST;
  config.cruise_speed_mps=.25f;
  config.max_wheel_rpm=90;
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
