#ifndef ACAR_FUSED_NAVIGATION_H
#define ACAR_FUSED_NAVIGATION_H

#include <stdbool.h>
#include <stdint.h>
#include "heading_controller.h"
#include "path_mission.h"

#define ACAR_PATH_MAX_RUN_MS PATH_MISSION_MAX_RUN_MS

/* Local session frame: +X initial forward, +Y initial left, yaw CCW radians.
 * No absolute position or magnetic heading is inferred. All gains provisional. */
typedef enum {
  ACAR_FUSED_IDLE = 0, ACAR_FUSED_RUNNING, ACAR_FUSED_COMPLETE,
  ACAR_FUSED_STOPPED, ACAR_FUSED_FAULT
} ACarFusedNavigationState;

typedef enum {
  ACAR_FUSED_DISTANCE = 0, ACAR_FUSED_HEADING = 1, ACAR_FUSED_PATH = 2
} ACarFusedNavigationMode;

typedef enum {
  ACAR_FUSED_REASON_NONE = 0, ACAR_FUSED_REASON_REQUESTED,
  ACAR_FUSED_REASON_CONFIG, ACAR_FUSED_REASON_TIMING,
  ACAR_FUSED_REASON_ENCODER, ACAR_FUSED_REASON_IMU,
  ACAR_FUSED_REASON_SUPERVISOR, ACAR_FUSED_REASON_LEASE,
  ACAR_FUSED_REASON_TIMEOUT, ACAR_FUSED_REASON_DEVIATION,
  ACAR_FUSED_REASON_STALLED
} ACarFusedNavigationReason;

typedef struct {
  float wheel_diameter_mm, track_mm, counts_per_rev[4];
  int8_t encoder_sign[4];
  float fusion_tau_s;
  float cruise_speed_mps, max_target_rpm;
  float heading_kp, heading_kd; /* (rad/s)/rad and (rad/s)/(rad/s). */
  HeadingControllerConfig heading_pid; /* Separate stationary heading hold. */
  float max_turn_rad_s, max_heading_error_rad, max_lateral_error_m;
  float slowdown_distance_m, stop_tolerance_m, acceleration_mps2;
  float max_measured_rpm;
  uint32_t lease_ms, timeout_ms, stall_ms;
} ACarFusedNavigationConfig;

typedef struct {
  uint32_t now_ms, gyro_sample_ms;
  float dt_s, gyro_ccw_rad_s;
  int16_t raw_delta[4]; /* LF, RF, LB, RB; apply configured raw encoder signs. */
  bool encoders_valid, gyro_valid, gyro_calibrated, supervisor_ok;
  bool actuator_ready; /* False while disarmed, waking, or changing direction. */
} ACarFusedNavigationInput;

typedef struct {
  ACarFusedNavigationConfig config;
  ACarFusedNavigationState state;
  ACarFusedNavigationReason reason;
  ACarFusedNavigationMode mode;
  bool configured, valid, input_seen, gyro_seen, supervisor_ok;
  uint32_t last_update_ms, last_gyro_sample_ms, started_ms, heartbeat_ms;
  uint32_t motion_checkpoint_ms;
  uint32_t heading_acquisition_ms;
  double x_m, y_m, yaw_rad, path_m, wheel_yaw_rad;
  double start_x_m, start_y_m, start_yaw_rad, start_path_m;
  float goal_distance_m, progress_m, remaining_m, lateral_error_m;
  float heading_error_rad, gyro_ccw_rad_s;
  float measured_forward_mps, measured_max_wheel_mps;
  float command_speed_mps, command_turn_rad_s, target_rpm[4];
  float motion_checkpoint_m;
  float heading_target_rad, heading_checkpoint_error_rad;
  HeadingControllerState heading_controller;
  PathMission mission;
  bool supervisor_recovery_pending;
  uint32_t supervisor_recovery_ms;
} ACarFusedNavigation;

ACarFusedNavigationConfig ACarFusedNavigation_DefaultConfig(void);
bool ACarFusedNavigation_Init(ACarFusedNavigation *nav, const ACarFusedNavigationConfig *config);
/* Pose reset stops any active test; references are never changed on Start. */
bool ACarFusedNavigation_ResetPose(ACarFusedNavigation *nav, double x_m, double y_m, double yaw_ccw_rad);
bool ACarFusedNavigation_Step(ACarFusedNavigation *nav, const ACarFusedNavigationInput *input);
/* Explicit rearm only; supported forward test distance is 20..1000 mm. */
bool ACarFusedNavigation_StartDistance(ACarFusedNavigation *nav, uint32_t now_ms, float distance_mm);
/* Target uses the existing local orientation reference; Start never zeros it.
 * Heading hold stays RUNNING while settled and must retain its heartbeat. */
bool ACarFusedNavigation_StartHeading(ACarFusedNavigation *nav, uint32_t now_ms, float target_rad);
/* Path coordinates belong to the existing pose frame. Loading does not arm,
 * reset the pose or clear a fault; the caller binds route/session ownership. */
bool ACarFusedNavigation_LoadPath(ACarFusedNavigation *nav, const PurePursuitConfig *config,
    const PurePursuitPoint *points, unsigned count, float home_heading_rad);
bool ACarFusedNavigation_StartPath(ACarFusedNavigation *nav, uint32_t now_ms);
bool ACarFusedNavigation_LoadHomeReturn(ACarFusedNavigation *nav,const PurePursuitConfig *config,
    PurePursuitPoint last,PurePursuitPoint home,float home_heading_rad);
bool ACarFusedNavigation_LoadClosedCircuit(ACarFusedNavigation *nav,const PurePursuitConfig *config,
    const PurePursuitPoint *points,unsigned count,float home_heading_rad);
/* Explicit new operator request only. Caller additionally verifies 500ms
 * standstill, driver-clear and that its stored route belongs to this frame. */
bool ACarFusedNavigation_RecoverLease(ACarFusedNavigation *nav,uint32_t now_ms);
/* Only after an accepted explicit motor-supervisor R recovery. Request does
 * not clear a fault or arm: the next sample must independently validate all
 * sensors, standstill and the now-cleared supervisor, within 100ms. */
bool ACarFusedNavigation_RequestSupervisorRecovery(ACarFusedNavigation *nav,uint32_t now_ms);
bool ACarFusedNavigation_Heartbeat(ACarFusedNavigation *nav, uint32_t now_ms);
void ACarFusedNavigation_Stop(ACarFusedNavigation *nav, ACarFusedNavigationReason reason);
/* BMI088 wire yaw/rate are clockwise-positive in the current board profile. */
float ACarFusedNavigation_GyroCwDpsToCcwRadS(float clockwise_dps);

#endif
