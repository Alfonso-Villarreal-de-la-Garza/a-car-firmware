#ifndef AC_ROUTE_LIMITS_H
#define AC_ROUTE_LIMITS_H

/* Bounded Xbox teaching and direct-home-return domain. All wire coordinates
 * remain signed millimetres; point count, CRC and checksum layout are stable. */
#define AC_ROUTE_MAX_POINTS 32U
#define AC_ROUTE_MAX_COORD_MM 100000
#define AC_ROUTE_MAX_TAUGHT_LENGTH_MM 200000U
#define AC_ROUTE_MAX_DIRECT_RETURN_MM 100000U
#define AC_ROUTE_TELEMETRY_DISTANCE_MM 200000U
#define AC_ROUTE_MAX_RUNTIME_MS 1800000U
#define AC_ROUTE_LEGACY_RUNTIME_MS 180000U

#endif
