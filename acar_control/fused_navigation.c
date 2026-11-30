#include "fused_navigation.h"
#include "xbox_motion_policy.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static const double pi = 3.14159265358979323846;
static float Clamp(float value, float lower, float upper)
{ return value < lower ? lower : value > upper ? upper : value; }
static double Wrap(double angle) { return remainder(angle, 2.0 * pi); }
static bool Between(float value, float lower, float upper)
{ return isfinite(value) && value >= lower && value <= upper; }
static void ZeroCommands(ACarFusedNavigation *nav)
{
  nav->command_speed_mps = nav->command_turn_rad_s = 0.0f;
  for (unsigned i = 0; i < 4U; ++i) nav->target_rpm[i] = 0.0f;
}

ACarFusedNavigationConfig ACarFusedNavigation_DefaultConfig(void)
{
  ACarFusedNavigationConfig c = {
    .wheel_diameter_mm = 68.0f, .track_mm = 200.0f,
    .counts_per_rev = {1132.1f, 1132.1f, 1132.1f, 1132.1f},
    .encoder_sign = {-1, 1, -1, 1}, .fusion_tau_s = 2.0f,
    .cruise_speed_mps = 0.10f, .max_target_rpm = 45.0f,
    .heading_kp = 1.5f, .heading_kd = 0.15f, .max_turn_rad_s = 0.6f,
    .heading_pid = {.kp = 1.5f, .ki = 0, .kd = .15f,
      .max_rate_rad_s = .6f, .max_accel_rad_s2 = 1.2f,
      .tolerance_rad = .00872664626f, .release_tolerance_rad = .01745329252f},
    .max_heading_error_rad = 0.523598776f, .max_lateral_error_m = 0.10f,
    .slowdown_distance_m = 0.20f, .stop_tolerance_m = 0.008f,
    .acceleration_mps2 = 0.25f, .max_measured_rpm = 450.0f,
    .lease_ms = 300U, .timeout_ms = 20000U, .stall_ms = 1500U
  };
  return c;
}
static bool ValidConfig(const ACarFusedNavigationConfig *c)
{
  if (c == NULL || !Between(c->wheel_diameter_mm, 10, 1000) || !Between(c->track_mm, 10, 3000) ||
      !Between(c->fusion_tau_s, .05f, 30) || !Between(c->cruise_speed_mps, .02f, .15f) ||
      !Between(c->max_target_rpm, 1, 45) || !Between(c->heading_kp, 0, 10) || !Between(c->heading_kd, 0, 3) ||
      !Between(c->max_turn_rad_s, .05f, 1) || !Between(c->max_heading_error_rad, .1f, 1.5f) ||
      !Between(c->max_lateral_error_m, .02f, .5f) || !Between(c->slowdown_distance_m, .02f, 1) ||
      !Between(c->stop_tolerance_m, .003f, .03f) || !Between(c->acceleration_mps2, .02f, .5f) ||
      !Between(c->max_measured_rpm, 45, 1000) || c->lease_ms < 50U || c->lease_ms > 300U ||
      c->timeout_ms < 1000U || c->timeout_ms > 20000U || c->stall_ms < 500U || c->stall_ms > 5000U ||
      !HeadingController_ConfigValid(&c->heading_pid)) return false;
  for (unsigned i = 0; i < 4U; ++i)
    if (!Between(c->counts_per_rev[i], 1, 1000000) || (c->encoder_sign[i] != -1 && c->encoder_sign[i] != 1)) return false;
  return true;
}
bool ACarFusedNavigation_Init(ACarFusedNavigation *nav, const ACarFusedNavigationConfig *config)
{
  if (nav == NULL) return false;
  ACarFusedNavigationConfig selected = config ? *config : ACarFusedNavigation_DefaultConfig();
  memset(nav, 0, sizeof(*nav));
  if (!ValidConfig(&selected)) { nav->state = ACAR_FUSED_FAULT; nav->reason = ACAR_FUSED_REASON_CONFIG; return false; }
  nav->config = selected; nav->configured = true; return true;
}
void ACarFusedNavigation_Stop(ACarFusedNavigation *nav, ACarFusedNavigationReason reason)
{
  if (nav == NULL) return;
  nav->supervisor_recovery_pending=false;
  ZeroCommands(nav);
  HeadingController_Reset(&nav->heading_controller);
  PathMission_Stop(&nav->mission);
  if (nav->state == ACAR_FUSED_FAULT && (reason == ACAR_FUSED_REASON_REQUESTED || reason == ACAR_FUSED_REASON_NONE)) return;
  nav->reason = reason;
  nav->state = reason == ACAR_FUSED_REASON_NONE || reason == ACAR_FUSED_REASON_REQUESTED ? ACAR_FUSED_STOPPED : ACAR_FUSED_FAULT;
}
bool ACarFusedNavigation_ResetPose(ACarFusedNavigation *nav, double x, double y, double yaw)
{
  if (nav == NULL || !nav->configured || !isfinite(x) || !isfinite(y) || !isfinite(yaw) || fabs(x) > 1e6 || fabs(y) > 1e6) return false;
  ACarFusedNavigationConfig config = nav->config;
  (void)ACarFusedNavigation_Init(nav, &config);
  nav->x_m = x; nav->y_m = y; nav->yaw_rad = nav->wheel_yaw_rad = Wrap(yaw);
  return true;
}
float ACarFusedNavigation_GyroCwDpsToCcwRadS(float rate)
{ return -rate * (float)(pi / 180.0); }

static bool InvalidInput(ACarFusedNavigation *nav, ACarFusedNavigationReason reason)
{
  nav->supervisor_recovery_pending=false;
  nav->valid = false; ZeroCommands(nav);
  if (nav->state == ACAR_FUSED_RUNNING) ACarFusedNavigation_Stop(nav, reason);
  else if (nav->state != ACAR_FUSED_FAULT) nav->reason = reason;
  return false;
}
bool ACarFusedNavigation_StartDistance(ACarFusedNavigation *nav, uint32_t now, float distance_mm)
{
  if (nav == NULL || !nav->configured || !nav->valid || !nav->input_seen || !nav->supervisor_ok ||
      nav->state == ACAR_FUSED_RUNNING || !Between(distance_mm, 20, 1000) ||
      now - nav->last_update_ms > 30U || now - nav->last_gyro_sample_ms > 30U ||
      nav->measured_max_wheel_mps > .03f || fabsf(nav->gyro_ccw_rad_s) > .1f) return false;
  nav->start_x_m = nav->x_m; nav->start_y_m = nav->y_m; nav->start_yaw_rad = nav->yaw_rad;
  nav->start_path_m = nav->path_m; nav->goal_distance_m = distance_mm * .001f;
  nav->progress_m = nav->lateral_error_m = nav->heading_error_rad = 0.0f;
  nav->remaining_m = nav->goal_distance_m; nav->started_ms = nav->heartbeat_ms = now;
  nav->motion_checkpoint_ms = now; nav->motion_checkpoint_m = 0.0f;
  nav->mode = ACAR_FUSED_DISTANCE; nav->heading_target_rad = (float)nav->start_yaw_rad;
  HeadingController_Reset(&nav->heading_controller);
  nav->state = ACAR_FUSED_RUNNING; nav->reason = ACAR_FUSED_REASON_NONE; ZeroCommands(nav);
  return true;
}
bool ACarFusedNavigation_StartHeading(ACarFusedNavigation *nav, uint32_t now, float target)
{
  if (nav == NULL || !nav->configured || !nav->valid || !nav->input_seen || !nav->supervisor_ok ||
      nav->state == ACAR_FUSED_RUNNING || !Between(target, -(float)pi, (float)pi) ||
      now - nav->last_update_ms > 30U || now - nav->last_gyro_sample_ms > 30U ||
      nav->measured_max_wheel_mps > .03f || fabsf(nav->gyro_ccw_rad_s) > .1f) return false;
  nav->mode = ACAR_FUSED_HEADING; nav->heading_target_rad = (float)Wrap(target);
  nav->start_x_m = nav->x_m; nav->start_y_m = nav->y_m; nav->start_yaw_rad = nav->yaw_rad;
  nav->start_path_m = nav->path_m;
  nav->goal_distance_m = nav->progress_m = nav->remaining_m = nav->lateral_error_m = 0;
  nav->heading_error_rad = (float)Wrap(nav->heading_target_rad - nav->yaw_rad);
  nav->heading_checkpoint_error_rad = fabsf(nav->heading_error_rad);
  nav->started_ms = nav->heartbeat_ms = nav->motion_checkpoint_ms = nav->heading_acquisition_ms = now;
  HeadingController_Reset(&nav->heading_controller);
  nav->state = ACAR_FUSED_RUNNING; nav->reason = ACAR_FUSED_REASON_NONE;
  ZeroCommands(nav); return true;
}
bool ACarFusedNavigation_Heartbeat(ACarFusedNavigation *nav, uint32_t now)
{
  if (nav == NULL || nav->state != ACAR_FUSED_RUNNING || now - nav->heartbeat_ms >= 0x80000000U) return false;
  /* A late heartbeat cannot revive a lease which has already expired. */
  if (now - nav->heartbeat_ms >= nav->config.lease_ms) { ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_LEASE); return false; }
  nav->heartbeat_ms = now; return true;
}

bool ACarFusedNavigation_LoadPath(ACarFusedNavigation *nav, const PurePursuitConfig *config,
    const PurePursuitPoint *points, unsigned count,float home_heading)
{
  if(!nav||!nav->configured||nav->state==ACAR_FUSED_RUNNING||nav->state==ACAR_FUSED_FAULT||!config||
      config->limit_policy!=PURE_PURSUIT_POLICY_LEGACY)
    return false;
  if(fabsf(config->track_m-nav->config.track_mm*.001f)>.00001f ||
      fabsf(config->wheel_diameter_m-nav->config.wheel_diameter_mm*.001f)>.00001f ||
      config->max_wheel_rpm>nav->config.max_target_rpm ||
      config->max_turn_rad_s>nav->config.max_turn_rad_s)return false;
  return PathMission_Load(&nav->mission,config,&nav->config.heading_pid,points,count,home_heading);
}
bool ACarFusedNavigation_StartPath(ACarFusedNavigation *nav,uint32_t now)
{
  if(!nav||!nav->configured||!nav->valid||!nav->input_seen||!nav->supervisor_ok||
      nav->state==ACAR_FUSED_RUNNING||nav->state==ACAR_FUSED_FAULT||
      now-nav->last_update_ms>30U||now-nav->last_gyro_sample_ms>30U||
      nav->measured_max_wheel_mps>.03f||fabsf(nav->gyro_ccw_rad_s)>.1f)return false;
  PathMissionInput input={.now_ms=now,.dt_s=.01f,.x_m=(float)nav->x_m,.y_m=(float)nav->y_m,
    .yaw_rad=(float)nav->yaw_rad,.gyro_ccw_rad_s=nav->gyro_ccw_rad_s,
    .measured_max_wheel_mps=nav->measured_max_wheel_mps,.actuator_ready=false};
  if(!PathMission_Start(&nav->mission,&input))return false;
  nav->mode=ACAR_FUSED_PATH;
  nav->start_x_m=nav->x_m;nav->start_y_m=nav->y_m;nav->start_yaw_rad=nav->yaw_rad;
  nav->start_path_m=nav->path_m;
  nav->goal_distance_m=nav->mission.total_length_m;
  nav->progress_m=0;nav->remaining_m=nav->mission.total_length_m;
  nav->lateral_error_m=nav->heading_error_rad=0;
  nav->started_ms=nav->heartbeat_ms=nav->motion_checkpoint_ms=now;
  nav->motion_checkpoint_m=0;
  HeadingController_Reset(&nav->heading_controller);
  nav->state=ACAR_FUSED_RUNNING;nav->reason=ACAR_FUSED_REASON_NONE;
  ZeroCommands(nav);return true;
}
bool ACarFusedNavigation_LoadHomeReturn(ACarFusedNavigation *nav,const PurePursuitConfig *config,
    PurePursuitPoint last,PurePursuitPoint home,float home_heading)
{
  if(!nav||!nav->configured||nav->state==ACAR_FUSED_RUNNING||nav->state==ACAR_FUSED_FAULT||
      !PurePursuitConfig_Valid(config))
    return false;
  const float max_wheel_rpm=config->limit_policy==PURE_PURSUIT_POLICY_XBOX_FAST?
      ACAR_XBOX_MAX_WHEEL_RPM:nav->config.max_target_rpm;
  if(fabsf(config->track_m-nav->config.track_mm*.001f)>.00001f||
      fabsf(config->wheel_diameter_m-nav->config.wheel_diameter_mm*.001f)>.00001f||
      config->max_wheel_rpm>max_wheel_rpm||config->max_turn_rad_s>nav->config.max_turn_rad_s)
    return false;
  return PathMission_LoadHomeReturn(&nav->mission,config,&nav->config.heading_pid,last,home,home_heading);
}
bool ACarFusedNavigation_LoadClosedCircuit(ACarFusedNavigation *nav,const PurePursuitConfig *config,
    const PurePursuitPoint *points,unsigned count,float home_heading)
{
  if(!nav||!nav->configured||nav->state==ACAR_FUSED_RUNNING||nav->state==ACAR_FUSED_FAULT||
      !PurePursuitConfig_Valid(config))return false;
  const float max_rpm=config->limit_policy==PURE_PURSUIT_POLICY_XBOX_FAST?ACAR_XBOX_MAX_WHEEL_RPM:nav->config.max_target_rpm;
  if(fabsf(config->track_m-nav->config.track_mm*.001f)>.00001f||
      fabsf(config->wheel_diameter_m-nav->config.wheel_diameter_mm*.001f)>.00001f||
      config->max_wheel_rpm>max_rpm||config->max_turn_rad_s>nav->config.max_turn_rad_s)return false;
  return PathMission_LoadClosedCircuit(&nav->mission,config,&nav->config.heading_pid,points,count,home_heading);
}
bool ACarFusedNavigation_RecoverLease(ACarFusedNavigation *nav,uint32_t now)
{
  if(!nav||!nav->configured||nav->state!=ACAR_FUSED_FAULT||nav->reason!=ACAR_FUSED_REASON_LEASE||
      !nav->valid||!nav->input_seen||!nav->supervisor_ok||now-nav->last_update_ms>30U||
      now-nav->last_gyro_sample_ms>30U||nav->measured_max_wheel_mps>.03f||
      !isfinite(nav->measured_max_wheel_mps)||!isfinite(nav->gyro_ccw_rad_s)||
      fabsf(nav->gyro_ccw_rad_s)>.1f)return false;
  ZeroCommands(nav);nav->state=ACAR_FUSED_STOPPED;nav->reason=ACAR_FUSED_REASON_REQUESTED;
  return true;
}
static bool RecoverySensorsReady(const ACarFusedNavigation *nav,uint32_t now)
{
  return nav&&nav->configured&&nav->valid&&nav->input_seen&&nav->gyro_seen&&
    now-nav->last_update_ms<=30U&&now-nav->last_gyro_sample_ms<=30U&&
    Between(nav->measured_max_wheel_mps,0,.03f)&&Between(nav->gyro_ccw_rad_s,-.1f,.1f);
}
bool ACarFusedNavigation_RequestSupervisorRecovery(ACarFusedNavigation *nav,uint32_t now)
{
  if(!nav)return false;
  nav->supervisor_recovery_pending=false;
  if(nav->state!=ACAR_FUSED_FAULT||nav->reason!=ACAR_FUSED_REASON_SUPERVISOR||
      !RecoverySensorsReady(nav,now))return false;
  ZeroCommands(nav);nav->supervisor_recovery_pending=true;nav->supervisor_recovery_ms=now;
  return true;
}
static void CompleteSupervisorRecovery(ACarFusedNavigation *nav,uint32_t now)
{
  if(!nav->supervisor_recovery_pending)return;
  nav->supervisor_recovery_pending=false;
  if(nav->state==ACAR_FUSED_FAULT&&nav->reason==ACAR_FUSED_REASON_SUPERVISOR&&
      now-nav->supervisor_recovery_ms<=100U&&nav->supervisor_ok&&RecoverySensorsReady(nav,now)){
    ZeroCommands(nav);nav->state=ACAR_FUSED_STOPPED;nav->reason=ACAR_FUSED_REASON_REQUESTED;
  }
}

static void UpdateRelativePose(ACarFusedNavigation *nav)
{
  const double dx = nav->x_m - nav->start_x_m, dy = nav->y_m - nav->start_y_m;
  const double cosine = cos(nav->start_yaw_rad), sine = sin(nav->start_yaw_rad);
  nav->progress_m = (float)(dx * cosine + dy * sine);
  nav->lateral_error_m = (float)(-dx * sine + dy * cosine);
  nav->remaining_m = fmaxf(0.0f, nav->goal_distance_m - nav->progress_m);
  nav->heading_error_rad = (float)Wrap(nav->start_yaw_rad - nav->yaw_rad);
}
static void ControlHeading(ACarFusedNavigation *nav, float dt, uint32_t now, bool actuator_ready)
{
  const ACarFusedNavigationConfig *c = &nav->config;
  const float rpm_per_mps = (float)(60.0 / (pi * c->wheel_diameter_mm * .001));
  const float half_track_m = c->track_mm * .0005f;
  HeadingControllerConfig pid = c->heading_pid;
  /* Feed the actual kinematic wheel limit into outer-loop anti-windup. */
  pid.max_rate_rad_s = fminf(pid.max_rate_rad_s, c->max_target_rpm / (rpm_per_mps * half_track_m));
  const bool was_holding = nav->heading_controller.holding;
  float turn = 0;
  if (!HeadingController_Step(&pid, &nav->heading_controller, nav->heading_target_rad,
      (float)nav->yaw_rad, nav->gyro_ccw_rad_s, dt, actuator_ready, &turn)) {
    ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_CONFIG); return;
  }
  const float error = fabsf(nav->heading_error_rad);
  if (nav->heading_controller.holding || was_holding) {
    nav->heading_acquisition_ms = nav->motion_checkpoint_ms = now;
    nav->heading_checkpoint_error_rad = error;
  } else {
    if (now - nav->heading_acquisition_ms >= c->timeout_ms) {
      ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_TIMEOUT); return;
    }
    if (nav->heading_checkpoint_error_rad - error >= .008726646f) {
      nav->heading_checkpoint_error_rad = error; nav->motion_checkpoint_ms = now;
    } else if (now - nav->motion_checkpoint_ms >= 4000U) {
      ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_STALLED); return;
    }
  }
  nav->command_speed_mps = 0;
  nav->command_turn_rad_s = turn;
  const float rpm = turn * half_track_m * rpm_per_mps;
  nav->target_rpm[0] = nav->target_rpm[2] = -rpm;
  nav->target_rpm[1] = nav->target_rpm[3] = rpm;
}

static void Control(ACarFusedNavigation *nav, float dt, uint32_t now, bool actuator_ready)
{
  const ACarFusedNavigationConfig *c = &nav->config;
  if (!nav->supervisor_ok) { ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_SUPERVISOR); return; }
  if (now - nav->heartbeat_ms >= c->lease_ms) { ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_LEASE); return; }
  if(nav->mode==ACAR_FUSED_PATH){
    if(nav->mission.run_limit_ms<AC_ROUTE_LEGACY_RUNTIME_MS||nav->mission.run_limit_ms>AC_ROUTE_MAX_RUNTIME_MS){
      ACarFusedNavigation_Stop(nav,ACAR_FUSED_REASON_CONFIG);return;
    }
    if(now-nav->started_ms>=nav->mission.run_limit_ms){ACarFusedNavigation_Stop(nav,ACAR_FUSED_REASON_TIMEOUT);return;}
    PathMissionInput input={.now_ms=now,.dt_s=dt,.x_m=(float)nav->x_m,.y_m=(float)nav->y_m,
      .yaw_rad=(float)nav->yaw_rad,.gyro_ccw_rad_s=nav->gyro_ccw_rad_s,
      .measured_max_wheel_mps=nav->measured_max_wheel_mps,.actuator_ready=actuator_ready};
    if(!PathMission_Step(&nav->mission,&input)){
      ACarFusedNavigationReason reason=ACAR_FUSED_REASON_DEVIATION;
      if(nav->mission.reason==PATH_MISSION_REASON_CONFIG||nav->mission.reason==PATH_MISSION_REASON_PATH)reason=ACAR_FUSED_REASON_CONFIG;
      if(nav->mission.reason==PATH_MISSION_REASON_TIMING)reason=ACAR_FUSED_REASON_TIMING;
      if(nav->mission.reason==PATH_MISSION_REASON_STALLED)reason=ACAR_FUSED_REASON_STALLED;
      if(nav->mission.reason==PATH_MISSION_REASON_TIMEOUT)reason=ACAR_FUSED_REASON_TIMEOUT;
      ACarFusedNavigation_Stop(nav,reason);return;
    }
    nav->progress_m=nav->mission.progress_m;nav->remaining_m=nav->mission.remaining_m;
    nav->lateral_error_m=nav->mission.follower.cross_track_m;
    nav->heading_error_rad=nav->mission.heading_error_rad;
    if(nav->mission.phase==PATH_MISSION_COMPLETE){
      ZeroCommands(nav);nav->state=ACAR_FUSED_COMPLETE;nav->reason=ACAR_FUSED_REASON_NONE;return;
    }
    nav->command_speed_mps=nav->mission.command_speed_mps;
    nav->command_turn_rad_s=nav->mission.command_turn_rad_s;
    memcpy(nav->target_rpm,nav->mission.target_rpm,sizeof(nav->target_rpm));
    return;
  }
  if (nav->mode == ACAR_FUSED_HEADING) { ControlHeading(nav, dt, now, actuator_ready); return; }
  if (now - nav->started_ms >= c->timeout_ms) { ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_TIMEOUT); return; }
  if (fabsf(nav->lateral_error_m) > c->max_lateral_error_m || fabsf(nav->heading_error_rad) > c->max_heading_error_rad || nav->progress_m < -.03f) {
    ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_DEVIATION); return;
  }
  if (nav->remaining_m <= c->stop_tolerance_m) {
    ZeroCommands(nav); nav->state = ACAR_FUSED_COMPLETE; nav->reason = ACAR_FUSED_REASON_NONE; return;
  }
  if (nav->progress_m - nav->motion_checkpoint_m >= .005f) {
    nav->motion_checkpoint_m = nav->progress_m; nav->motion_checkpoint_ms = now;
  } else if (now - nav->motion_checkpoint_ms >= c->stall_ms) {
    ACarFusedNavigation_Stop(nav, ACAR_FUSED_REASON_STALLED); return;
  }
  const float requested = c->cruise_speed_mps * Clamp(nav->remaining_m / c->slowdown_distance_m, .25f, 1.0f);
  const float change = c->acceleration_mps2 * dt;
  nav->command_speed_mps += Clamp(requested - nav->command_speed_mps, -2.0f * change, change);
  nav->command_turn_rad_s = Clamp(c->heading_kp * nav->heading_error_rad - c->heading_kd * nav->gyro_ccw_rad_s, -c->max_turn_rad_s, c->max_turn_rad_s);
  const float differential = .0005f * c->track_mm * nav->command_turn_rad_s;
  const float rpm_per_mps = (float)(60.0 / (pi * c->wheel_diameter_mm * .001));
  float left = fmaxf(0.0f, nav->command_speed_mps - differential) * rpm_per_mps;
  float right = fmaxf(0.0f, nav->command_speed_mps + differential) * rpm_per_mps;
  const float maximum = fmaxf(left, right), scale = maximum > c->max_target_rpm ? c->max_target_rpm / maximum : 1.0f;
  nav->target_rpm[0] = nav->target_rpm[2] = left * scale;
  nav->target_rpm[1] = nav->target_rpm[3] = right * scale;
}

bool ACarFusedNavigation_Step(ACarFusedNavigation *nav, const ACarFusedNavigationInput *in)
{
  if (nav == NULL) return false;
  if (!nav->configured) return InvalidInput(nav, ACAR_FUSED_REASON_CONFIG);
  if (in == NULL) return InvalidInput(nav, ACAR_FUSED_REASON_TIMING);
  const uint32_t gap = in->now_ms - nav->last_update_ms;
  const bool time_ok = Between(in->dt_s, .001f, .03f) && (!nav->input_seen || (gap > 0U && gap <= 30U && fabsf((float)gap * .001f - in->dt_s) <= .003f));
  const bool gyro_forward = !nav->gyro_seen || in->gyro_sample_ms == nav->last_gyro_sample_ms || in->gyro_sample_ms - nav->last_gyro_sample_ms < 0x80000000U;
  nav->last_update_ms = in->now_ms; nav->input_seen = true; nav->supervisor_ok = in->supervisor_ok;
  if (!time_ok) return InvalidInput(nav, ACAR_FUSED_REASON_TIMING);
  if (!in->encoders_valid) return InvalidInput(nav, ACAR_FUSED_REASON_ENCODER);
  if (!in->gyro_valid || !in->gyro_calibrated || !gyro_forward || in->now_ms - in->gyro_sample_ms > 30U || !Between(in->gyro_ccw_rad_s, -8.727f, 8.727f))
    return InvalidInput(nav, ACAR_FUSED_REASON_IMU);
  double wheel[4];
  for (unsigned i = 0; i < 4U; ++i) {
    const float limit = nav->config.max_measured_rpm * nav->config.counts_per_rev[i] * in->dt_s / 60.0f + 2.0f;
    if (in->raw_delta[i] == INT16_MIN || fabsf((float)in->raw_delta[i]) > limit) return InvalidInput(nav, ACAR_FUSED_REASON_ENCODER);
    wheel[i] = (double)nav->config.encoder_sign[i] * in->raw_delta[i] * pi * nav->config.wheel_diameter_mm * .001 / nav->config.counts_per_rev[i];
  }
  const double left = (wheel[0] + wheel[2]) * .5, right = (wheel[1] + wheel[3]) * .5;
  const double distance = (left + right) * .5, wheel_turn = (right - left) / (nav->config.track_mm * .001);
  nav->measured_forward_mps = (float)(distance / in->dt_s); nav->measured_max_wheel_mps = 0;
  for (unsigned i = 0; i < 4U; ++i) nav->measured_max_wheel_mps = fmaxf(nav->measured_max_wheel_mps, (float)fabs(wheel[i] / in->dt_s));
  const double alpha = nav->config.fusion_tau_s / (nav->config.fusion_tau_s + in->dt_s);
  const double turn = alpha * in->gyro_ccw_rad_s * in->dt_s + (1.0 - alpha) * wheel_turn;
  const double half = turn * .5, sinc = fabs(half) < 1e-8 ? 1.0 - half * half / 6.0 : sin(half) / half;
  const double x = nav->x_m + distance * sinc * cos(nav->yaw_rad + half), y = nav->y_m + distance * sinc * sin(nav->yaw_rad + half);
  if (!isfinite(x) || !isfinite(y) || fabs(x) > 1e6 || fabs(y) > 1e6) return InvalidInput(nav, ACAR_FUSED_REASON_ENCODER);
  nav->x_m = x; nav->y_m = y; nav->yaw_rad = Wrap(nav->yaw_rad + turn);
  nav->wheel_yaw_rad = Wrap(nav->wheel_yaw_rad + wheel_turn); nav->path_m += fabs(distance);
  nav->last_gyro_sample_ms = in->gyro_sample_ms; nav->gyro_seen = true; nav->gyro_ccw_rad_s = in->gyro_ccw_rad_s; nav->valid = true;
  CompleteSupervisorRecovery(nav,in->now_ms);
  if (nav->mode == ACAR_FUSED_HEADING)
    nav->heading_error_rad = (float)Wrap(nav->heading_target_rad - nav->yaw_rad);
  else if (nav->mode==ACAR_FUSED_DISTANCE && nav->goal_distance_m > 0.0f) UpdateRelativePose(nav);
  if (nav->state == ACAR_FUSED_RUNNING) Control(nav, in->dt_s, in->now_ms, in->actuator_ready);
  else { ZeroCommands(nav); if (nav->state != ACAR_FUSED_FAULT) nav->reason = ACAR_FUSED_REASON_NONE; }
  return true;
}
