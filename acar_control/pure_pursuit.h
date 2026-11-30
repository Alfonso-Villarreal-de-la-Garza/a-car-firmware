#ifndef ACAR_PURE_PURSUIT_H
#define ACAR_PURE_PURSUIT_H
#include <stdbool.h>
#include "../shared/AcRouteProtocol/src/AcRouteLimits.h"

#define PURE_PURSUIT_MAX_POINTS AC_ROUTE_MAX_POINTS
/* Fixed session frame: +X initial forward, +Y initial left, yaw CCW. */
typedef struct { float x_m, y_m; } PurePursuitPoint;
typedef enum {
  PURE_PURSUIT_POLICY_LEGACY=0,
  PURE_PURSUIT_POLICY_XBOX_FAST=1
} PurePursuitLimitPolicy;
typedef struct {
  float cruise_speed_mps, lookahead_m;
  float track_m, wheel_diameter_m, max_wheel_rpm, max_turn_rad_s;
  float linear_accel_mps2, angular_accel_rad_s2;
  float goal_tolerance_m, max_cross_track_m, start_tolerance_m;
  float max_start_heading_rad;
  float coordinate_limit_m,path_length_limit_m; /* Legacy defaults: 3m/5m. */
  PurePursuitLimitPolicy limit_policy; /* Zero preserves legacy speed/RPM limits. */
  /* Opt-in Xbox planner. A zeroed extension preserves the legacy follower. */
  bool adaptive_speed;
  float lookahead_time_s, max_lookahead_m;
  float approach_distance_m, approach_speed_mps, brake_margin_m;
} PurePursuitConfig;
typedef enum {
  PURE_PURSUIT_EMPTY=0, PURE_PURSUIT_READY, PURE_PURSUIT_RUNNING,
  PURE_PURSUIT_COMPLETE, PURE_PURSUIT_STOPPED, PURE_PURSUIT_FAULT
} PurePursuitState;
typedef enum {
  PURE_PURSUIT_REASON_NONE=0, PURE_PURSUIT_REASON_CONFIG,
  PURE_PURSUIT_REASON_PATH, PURE_PURSUIT_REASON_POSE,
  PURE_PURSUIT_REASON_TIMING, PURE_PURSUIT_REASON_ALIGNMENT,
  PURE_PURSUIT_REASON_DEVIATION, PURE_PURSUIT_REASON_OVERSHOOT
} PurePursuitReason;
typedef struct {
  PurePursuitConfig config;
  PurePursuitPoint points[PURE_PURSUIT_MAX_POINTS];
  float cumulative_m[PURE_PURSUIT_MAX_POINTS];
  unsigned count, segment;
  PurePursuitState state;
  PurePursuitReason reason;
  float progress_m, total_length_m, remaining_m, goal_distance_m;
  float cross_track_m, target_x_m, target_y_m, curvature;
  float command_speed_mps, command_turn_rad_s, target_rpm[4];
} PurePursuit;

PurePursuitConfig PurePursuitConfig_Default(void);
bool PurePursuitConfig_Valid(const PurePursuitConfig *config);
/* Load never grants motion permission. All storage is bounded and caller-owned. */
bool PurePursuit_Load(PurePursuit *tracker, const PurePursuitConfig *config,
    const PurePursuitPoint *points, unsigned count);
/* Explicit start; pose and all path coordinates use the same existing frame.
 * Caller separately verifies stationary feedback and supervisor permission. */
bool PurePursuit_Start(PurePursuit *tracker, float x_m, float y_m, float yaw_rad);
/* Caller supplies only a fresh, valid fused pose and enforces heartbeat,
 * acquisition timing, motor feedback and progress/stall supervision. */
bool PurePursuit_Step(PurePursuit *tracker, float x_m, float y_m,
    float yaw_rad, float dt_s);
/* STOP never rearms. An existing FAULT remains latched until a new Load. */
void PurePursuit_Stop(PurePursuit *tracker);
#endif
