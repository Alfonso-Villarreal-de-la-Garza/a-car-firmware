#ifndef ACAR_PATH_MISSION_H
#define ACAR_PATH_MISSION_H
#include <stdbool.h>
#include <stdint.h>
#include "pure_pursuit.h"
#include "heading_controller.h"

#define PATH_MISSION_MAX_RUN_MS AC_ROUTE_LEGACY_RUNTIME_MS
#define PATH_MISSION_TURN_TIMEOUT_MS 20000U
#define PATH_MISSION_STALL_MS 4000U
typedef enum {
  PATH_MISSION_IDLE=0, PATH_MISSION_OUTBOUND=1, PATH_MISSION_TURNAROUND=2,
  PATH_MISSION_RETURN=3, PATH_MISSION_FINAL_ALIGN=4, PATH_MISSION_COMPLETE=5,
  PATH_MISSION_FAULT=6, PATH_MISSION_STOPPED=7
} PathMissionPhase;
typedef enum {
  PATH_MISSION_REASON_NONE=0, PATH_MISSION_REASON_CONFIG,
  PATH_MISSION_REASON_PATH, PATH_MISSION_REASON_POSE,
  PATH_MISSION_REASON_TIMING, PATH_MISSION_REASON_ALIGNMENT,
  PATH_MISSION_REASON_DEVIATION, PATH_MISSION_REASON_STALLED,
  PATH_MISSION_REASON_TIMEOUT, PATH_MISSION_REASON_POSITION
} PathMissionReason;
typedef enum {
  PATH_CIRCUIT_NONE=0, PATH_CIRCUIT_ENTRY=1, PATH_CIRCUIT_ORDERED=2,
  PATH_CIRCUIT_CLOSURE=3, PATH_CIRCUIT_FINISHED=4
} PathCircuitStage;
typedef struct {
  uint32_t now_ms;
  float dt_s, x_m, y_m, yaw_rad, gyro_ccw_rad_s, measured_max_wheel_mps;
  bool actuator_ready;
} PathMissionInput;
typedef struct {
  PurePursuit follower;
  PurePursuitConfig pursuit_config;
  PurePursuitPoint originalpoints[PURE_PURSUIT_MAX_POINTS];
  HeadingControllerConfig heading_config;
  HeadingControllerState heading_controller;
  unsigned count;
  PathMissionPhase phase;
  PathMissionReason reason;
  float home_heading_rad, leg_length_m, total_length_m;
  float home_x_m,home_y_m;
  float progress_m, remaining_m, goal_distance_m;
  float target_x_m, target_y_m, heading_error_rad, heading_target_rad;
  float command_speed_mps, command_turn_rad_s, target_rpm[4];
  uint32_t started_ms, last_update_ms, phase_started_ms, checkpoint_ms;
  uint32_t stationary_since_ms;
  uint32_t run_limit_ms;
  float checkpoint_progress_m, checkpoint_angle_abs_rad;
  bool configured, input_seen, turn_permitted, tracking_stationary, return_required,direct_return;
  bool circuit_mode,circuit_leg_arrived;
  PathCircuitStage circuit_stage;
  unsigned circuit_leg,circuit_target,circuit_visited;
  float circuit_completed_m,circuit_goal_x_m,circuit_goal_y_m;
} PathMission;

bool PathMission_Load(PathMission *mission, const PurePursuitConfig *pursuit_config,
    const HeadingControllerConfig *heading_config, const PurePursuitPoint *points,
    unsigned count, float home_heading_rad);
bool PathMission_Start(PathMission *mission, const PathMissionInput *input);
/* Xbox teaching closes only the direct segment last -> first, then aligns
 * the first checkpoint's heading. It never resets the navigation frame. */
bool PathMission_LoadHomeReturn(PathMission *mission,const PurePursuitConfig *pursuit_config,
    const HeadingControllerConfig *heading_config,PurePursuitPoint last,
    PurePursuitPoint home,float home_heading_rad);
/* Zero means infeasible. The accepted Xbox closure budget retains at least
 * 180s and never exceeds the shared 1800s ceiling. */
uint32_t PathMission_HomeReturnBudgetMs(float distance_m,float cruise_speed_mps);
/* Start at the last taught point, transfer to the first, then visit every
 * taught point in order, close last->first and restore the first heading.
 * Each leg has a fresh two-point follower and explicit arrival/rest gate. */
bool PathMission_LoadClosedCircuit(PathMission *mission,const PurePursuitConfig *pursuit_config,
    const HeadingControllerConfig *heading_config,const PurePursuitPoint *points,
    unsigned count,float home_heading_rad);
/* START is accepted only after an explicit Load, not after STOP/COMPLETE/FAULT. */
bool PathMission_Step(PathMission *mission, const PathMissionInput *input);
void PathMission_Stop(PathMission *mission);
#endif
