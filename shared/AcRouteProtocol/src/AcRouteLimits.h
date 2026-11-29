#ifndef AC_ROUTE_LIMITS_H
#define AC_ROUTE_LIMITS_H

/* Bounded Xbox teaching, entry transfer and closed-circuit domain. Wire coordinates
 * remain signed millimetres; point count, CRC and checksum layout are stable. */
#define AC_ROUTE_MAX_POINTS 32U
#define AC_ROUTE_MAX_COORD_MM 100000
#define AC_ROUTE_MAX_TAUGHT_LENGTH_MM 200000U
#define AC_ROUTE_MAX_DIRECT_RETURN_MM 100000U
/* Observational total: taught polyline (200 m) plus two 100 m connectors.
 * This does not expand teaching, coordinates, commands or the runtime cap. */
#define AC_ROUTE_TELEMETRY_DISTANCE_MM 400000U
#define AC_ROUTE_MAX_RUNTIME_MS 1800000U
#define AC_ROUTE_LEGACY_RUNTIME_MS 180000U

#endif
