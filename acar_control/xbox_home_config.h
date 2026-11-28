#ifndef ACAR_XBOX_HOME_CONFIG_H
#define ACAR_XBOX_HOME_CONFIG_H

#include "pure_pursuit.h"

/* Only the Xbox direct-home mission opts into this cruise and domain. */
static inline PurePursuitConfig ACarXboxHomeConfig(void)
{
  PurePursuitConfig config=PurePursuitConfig_Default();
  config.cruise_speed_mps=.12f;
  config.coordinate_limit_m=AC_ROUTE_MAX_COORD_MM/1000.0f;
  config.path_length_limit_m=AC_ROUTE_MAX_DIRECT_RETURN_MM/1000.0f;
  return config;
}

#endif
