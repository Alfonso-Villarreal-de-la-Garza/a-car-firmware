#include "path_mission.h"
#include <math.h>
#include <stddef.h>

static const float pi=3.14159265358979323846f;
static void BeginTurn(PathMission *m,const PathMissionInput *in,PathMissionPhase phase,float target);
static bool Range(float value,float lower,float upper)
{return isfinite(value)&&value>=lower&&value<=upper;}
static bool Active(PathMissionPhase phase)
{return phase==PATH_MISSION_OUTBOUND||phase==PATH_MISSION_TURNAROUND||phase==PATH_MISSION_RETURN||phase==PATH_MISSION_FINAL_ALIGN;}
static void Zero(PathMission *m)
{
  m->command_speed_mps=m->command_turn_rad_s=0;
  for(unsigned w=0;w<4;w++)m->target_rpm[w]=0;
}
static bool Fail(PathMission *m,PathMissionReason reason)
{
  if(m){Zero(m);HeadingController_Reset(&m->heading_controller);PurePursuit_Stop(&m->follower);
    m->phase=PATH_MISSION_FAULT;m->reason=reason;m->tracking_stationary=false;}
  return false;
}
static bool ValidInput(const PathMission *m,const PathMissionInput *in)
{
  const float limit=m->pursuit_config.coordinate_limit_m+.5f;
  return in&&Range(in->dt_s,.001f,.03f)&&Range(in->x_m,-limit,limit)&&
    Range(in->y_m,-limit,limit)&&Range(in->yaw_rad,-pi,pi)&&
    Range(in->gyro_ccw_rad_s,-8.727f,8.727f)&&Range(in->measured_max_wheel_mps,0,5);
}
static bool LoadFail(PathMission *m,PathMissionReason reason)
{*m=(PathMission){0};return Fail(m,reason);}
static bool Stationary(const PathMissionInput *in)
{return in->measured_max_wheel_mps<=.03f&&fabsf(in->gyro_ccw_rad_s)<=.1f;}
static bool StableStationary(PathMission *m,const PathMissionInput *in)
{
  if(!Stationary(in)){m->tracking_stationary=false;return false;}
  if(!m->tracking_stationary){m->tracking_stationary=true;m->stationary_since_ms=in->now_ms;}
  return in->now_ms-m->stationary_since_ms>=500U;
}
bool PathMission_Load(PathMission *m,const PurePursuitConfig *config,
    const HeadingControllerConfig *heading,const PurePursuitPoint *points,
    unsigned count,float home_heading)
{
  if(!m)return false;
  PathMission next={0};
  if(!config||!heading||!PurePursuitConfig_Valid(config)||!HeadingController_ConfigValid(heading)||
      config->start_tolerance_m<config->goal_tolerance_m||
      heading->tolerance_rad>.008726657f||heading->release_tolerance_rad>.017453303f||
      !Range(home_heading,-pi,pi))return LoadFail(m,PATH_MISSION_REASON_CONFIG);
  next.pursuit_config=*config;next.heading_config=*heading;next.home_heading_rad=home_heading;
  if(!PurePursuit_Load(&next.follower,config,points,count))return LoadFail(m,PATH_MISSION_REASON_PATH);
  next.count=count;next.leg_length_m=next.follower.total_length_m;
  next.return_required=hypotf(points[count-1].x_m-points[0].x_m,
      points[count-1].y_m-points[0].y_m)>config->goal_tolerance_m;
  next.total_length_m=(next.return_required?2:1)*next.leg_length_m;
  if(!next.return_required){
    /* A closed taught route already comes home. Leave margin for final alignment. */
    PurePursuitConfig closed=*config;
    closed.goal_tolerance_m=fmaxf(.005f,closed.goal_tolerance_m*.5f);
    if(!PurePursuit_Load(&next.follower,&closed,points,count))
      return LoadFail(m,PATH_MISSION_REASON_PATH);
  }
  if(next.total_length_m/config->cruise_speed_mps+20>(float)PATH_MISSION_MAX_RUN_MS*.001f)
    return LoadFail(m,PATH_MISSION_REASON_CONFIG);
  for(unsigned i=0;i<count;i++)next.originalpoints[i]=points[i];
  next.home_x_m=points[0].x_m;next.home_y_m=points[0].y_m;
  next.remaining_m=next.total_length_m;next.configured=true;next.phase=PATH_MISSION_IDLE;
  next.run_limit_ms=PATH_MISSION_MAX_RUN_MS;
  *m=next;return true;
}
static uint32_t HomeReturnBudgetMs(float distance,float speed,float max_speed)
{
  if(!Range(distance,0,AC_ROUTE_MAX_DIRECT_RETURN_MM/1000.0f)||!Range(speed,.02f,max_speed))return 0;
  const double estimate=ceil(((double)distance/(double)speed*1.25+40.0)*1000.0);
  if(!isfinite(estimate)||estimate>AC_ROUTE_MAX_RUNTIME_MS)return 0;
  return estimate<AC_ROUTE_LEGACY_RUNTIME_MS?AC_ROUTE_LEGACY_RUNTIME_MS:(uint32_t)estimate;
}
uint32_t PathMission_HomeReturnBudgetMs(float distance,float speed)
{return HomeReturnBudgetMs(distance,speed,.12f);}
bool PathMission_LoadHomeReturn(PathMission *m,const PurePursuitConfig *config,
    const HeadingControllerConfig *heading,PurePursuitPoint last,PurePursuitPoint home,float home_heading)
{
  if(!m)return false;
  if(!config||!heading||!PurePursuitConfig_Valid(config)||!HeadingController_ConfigValid(heading)||
      config->start_tolerance_m<config->goal_tolerance_m||heading->tolerance_rad>.008726657f||
      heading->release_tolerance_rad>.017453303f||!Range(home_heading,-pi,pi))
    return LoadFail(m,PATH_MISSION_REASON_CONFIG);
  const float limit=config->coordinate_limit_m;
  if(!Range(last.x_m,-limit,limit)||!Range(last.y_m,-limit,limit)||
      !Range(home.x_m,-limit,limit)||!Range(home.y_m,-limit,limit))
    return LoadFail(m,PATH_MISSION_REASON_PATH);
  PathMission next={0};next.pursuit_config=*config;next.heading_config=*heading;
  next.home_heading_rad=home_heading;next.home_x_m=home.x_m;next.home_y_m=home.y_m;
  next.originalpoints[0]=last;next.originalpoints[1]=home;next.count=2;next.direct_return=true;
  next.leg_length_m=next.total_length_m=hypotf(last.x_m-home.x_m,last.y_m-home.y_m);
  if(config->limit_policy==PURE_PURSUIT_POLICY_LEGACY&&config->coordinate_limit_m==3&&config->path_length_limit_m==5){
    /* Default/bank callers retain their original 180s admission contract. */
    if(next.total_length_m/config->cruise_speed_mps+20>(float)PATH_MISSION_MAX_RUN_MS*.001f)
      return LoadFail(m,PATH_MISSION_REASON_CONFIG);
    next.run_limit_ms=PATH_MISSION_MAX_RUN_MS;
  }else next.run_limit_ms=HomeReturnBudgetMs(next.total_length_m,config->cruise_speed_mps,
      config->limit_policy==PURE_PURSUIT_POLICY_XBOX_FAST?.25f:.12f);
  if(next.total_length_m>config->path_length_limit_m||!next.run_limit_ms)
    return LoadFail(m,PATH_MISSION_REASON_CONFIG);
  if(next.total_length_m>config->goal_tolerance_m){
    PurePursuitConfig approach=*config;approach.goal_tolerance_m=fmaxf(.005f,config->goal_tolerance_m*.5f);
    if(!PurePursuit_Load(&next.follower,&approach,next.originalpoints,2))
      return LoadFail(m,PATH_MISSION_REASON_PATH);
  }
  next.remaining_m=next.total_length_m;next.configured=true;next.phase=PATH_MISSION_IDLE;
  *m=next;return true;
}
bool PathMission_Start(PathMission *m,const PathMissionInput *in)
{
  if(!m||!m->configured||m->phase!=PATH_MISSION_IDLE||
      m->run_limit_ms<AC_ROUTE_LEGACY_RUNTIME_MS||m->run_limit_ms>AC_ROUTE_MAX_RUNTIME_MS)return false;
  Zero(m);
  if(!in||!Range(in->dt_s,.001f,.03f)){m->reason=PATH_MISSION_REASON_TIMING;return false;}
  if(!ValidInput(m,in)){m->reason=PATH_MISSION_REASON_POSE;return false;}
  if(!Stationary(in)){m->reason=PATH_MISSION_REASON_ALIGNMENT;return false;}
  if(!m->direct_return&&!PurePursuit_Start(&m->follower,in->x_m,in->y_m,in->yaw_rad)){
    m->reason=PATH_MISSION_REASON_ALIGNMENT;return false;
  }
  m->phase=PATH_MISSION_OUTBOUND;m->reason=PATH_MISSION_REASON_NONE;
  m->progress_m=0;m->remaining_m=m->total_length_m;
  m->started_ms=m->last_update_ms=m->phase_started_ms=m->checkpoint_ms=in->now_ms;
  m->checkpoint_progress_m=0;m->input_seen=true;m->tracking_stationary=false;m->turn_permitted=false;
  if(m->direct_return){
    if(hypotf(in->x_m-m->originalpoints[0].x_m,in->y_m-m->originalpoints[0].y_m)>m->pursuit_config.start_tolerance_m){
      m->phase=PATH_MISSION_IDLE;m->reason=PATH_MISSION_REASON_ALIGNMENT;return false;
    }
    m->target_x_m=m->originalpoints[0].x_m;m->target_y_m=m->originalpoints[0].y_m;
    if(hypotf(in->x_m-m->home_x_m,in->y_m-m->home_y_m)<=m->pursuit_config.goal_tolerance_m){
      m->target_x_m=m->home_x_m;m->target_y_m=m->home_y_m;
      m->progress_m=m->total_length_m;m->remaining_m=0;
      BeginTurn(m,in,PATH_MISSION_FINAL_ALIGN,m->home_heading_rad);
    }else if(m->follower.count<2){m->phase=PATH_MISSION_IDLE;m->reason=PATH_MISSION_REASON_ALIGNMENT;return false;}
    else BeginTurn(m,in,PATH_MISSION_TURNAROUND,atan2f(m->home_y_m-in->y_m,m->home_x_m-in->x_m));
    HeadingController_Reset(&m->heading_controller);return true;
  }
  m->goal_distance_m=m->follower.goal_distance_m;
  m->target_x_m=m->follower.target_x_m;m->target_y_m=m->follower.target_y_m;
  HeadingController_Reset(&m->heading_controller);return true;
}
void PathMission_Stop(PathMission *m)
{
  if(!m)return;
  Zero(m);HeadingController_Reset(&m->heading_controller);PurePursuit_Stop(&m->follower);
  m->tracking_stationary=false;
  if(m->phase!=PATH_MISSION_FAULT){m->phase=PATH_MISSION_STOPPED;m->reason=PATH_MISSION_REASON_NONE;}
}
static void BeginTurn(PathMission *m,const PathMissionInput *in,PathMissionPhase phase,float target)
{
  Zero(m);HeadingController_Reset(&m->heading_controller);m->phase=phase;
  m->heading_target_rad=remainderf(target,2*pi);
  m->heading_error_rad=remainderf(m->heading_target_rad-in->yaw_rad,2*pi);
  m->phase_started_ms=m->checkpoint_ms=in->now_ms;
  m->checkpoint_angle_abs_rad=fabsf(m->heading_error_rad);
  m->turn_permitted=false;m->tracking_stationary=false;
}
static bool Follow(PathMission *m,const PathMissionInput *in)
{
  if(!PurePursuit_Step(&m->follower,in->x_m,in->y_m,in->yaw_rad,in->dt_s))
    return Fail(m,m->follower.reason==PURE_PURSUIT_REASON_ALIGNMENT?
      PATH_MISSION_REASON_ALIGNMENT:PATH_MISSION_REASON_DEVIATION);
  const bool returning=m->phase==PATH_MISSION_RETURN;
  m->progress_m=(returning&&!m->direct_return?m->leg_length_m:0)+m->follower.progress_m;
  m->remaining_m=fmaxf(0,m->total_length_m-m->progress_m);
  m->goal_distance_m=m->follower.goal_distance_m;
  m->target_x_m=m->follower.target_x_m;m->target_y_m=m->follower.target_y_m;
  m->heading_error_rad=remainderf(atan2f(m->target_y_m-in->y_m,m->target_x_m-in->x_m)-in->yaw_rad,2*pi);
  if(m->follower.state==PURE_PURSUIT_COMPLETE){
    if(returning||!m->return_required){
      m->progress_m=m->total_length_m;m->remaining_m=0;
      m->target_x_m=m->home_x_m;m->target_y_m=m->home_y_m;
      BeginTurn(m,in,PATH_MISSION_FINAL_ALIGN,m->home_heading_rad);
    }else{
      m->progress_m=m->leg_length_m;m->remaining_m=m->leg_length_m;
      const PurePursuitPoint last=m->originalpoints[m->count-1],before=m->originalpoints[m->count-2];
      m->target_x_m=last.x_m;m->target_y_m=last.y_m;
      BeginTurn(m,in,PATH_MISSION_TURNAROUND,atan2f(before.y_m-last.y_m,before.x_m-last.x_m));
    }
    return true;
  }
  if(m->follower.progress_m-m->checkpoint_progress_m>=.003f){
    m->checkpoint_progress_m=m->follower.progress_m;m->checkpoint_ms=in->now_ms;
  }else if(in->now_ms-m->checkpoint_ms>=PATH_MISSION_STALL_MS)
    return Fail(m,PATH_MISSION_REASON_STALLED);
  m->command_speed_mps=m->follower.command_speed_mps;
  m->command_turn_rad_s=m->follower.command_turn_rad_s;
  for(unsigned w=0;w<4;w++)m->target_rpm[w]=m->follower.target_rpm[w];
  return true;
}
static bool Turn(PathMission *m,const PathMissionInput *in)
{
  if(in->now_ms-m->phase_started_ms>=PATH_MISSION_TURN_TIMEOUT_MS)
    return Fail(m,PATH_MISSION_REASON_TIMEOUT);
  m->goal_distance_m=hypotf(in->x_m-m->target_x_m,in->y_m-m->target_y_m);
  /* Turning cannot intentionally correct a position error. Stop if a phase
   * wanders away instead of silently declaring the route completed. */
  if(m->goal_distance_m>m->pursuit_config.start_tolerance_m)
    return Fail(m,PATH_MISSION_REASON_POSITION);
  m->heading_error_rad=remainderf(m->heading_target_rad-in->yaw_rad,2*pi);
  if(!m->turn_permitted){
    Zero(m);
    if(StableStationary(m,in)){
      m->turn_permitted=true;m->tracking_stationary=false;m->checkpoint_ms=in->now_ms;
      m->checkpoint_angle_abs_rad=fabsf(m->heading_error_rad);
    }else if(in->now_ms-m->checkpoint_ms>=PATH_MISSION_STALL_MS)
      return Fail(m,PATH_MISSION_REASON_STALLED);
    return true;
  }
  HeadingControllerConfig heading=m->heading_config;
  const float rpm_per_mps=60/(pi*m->pursuit_config.wheel_diameter_m);
  const float half_track=m->pursuit_config.track_m*.5f;
  heading.max_rate_rad_s=fminf(heading.max_rate_rad_s,m->pursuit_config.max_turn_rad_s);
  heading.max_rate_rad_s=fminf(heading.max_rate_rad_s,m->pursuit_config.max_wheel_rpm/(rpm_per_mps*half_track));
  float turn=0;
  if(!HeadingController_Step(&heading,&m->heading_controller,m->heading_target_rad,
      in->yaw_rad,in->gyro_ccw_rad_s,in->dt_s,in->actuator_ready,&turn))
    return Fail(m,PATH_MISSION_REASON_CONFIG);
  m->command_speed_mps=0;m->command_turn_rad_s=turn;
  const float rpm=fmaxf(-m->pursuit_config.max_wheel_rpm,
    fminf(m->pursuit_config.max_wheel_rpm,turn*half_track*rpm_per_mps));
  m->target_rpm[0]=m->target_rpm[2]=-rpm;m->target_rpm[1]=m->target_rpm[3]=rpm;
  const float error=fabsf(m->heading_error_rad);
  if(m->heading_controller.holding){
    /* Keep the requested acquisition/release hysteresis: finishing allows
     * the acquired state to settle inside its configured release band. */
    if(StableStationary(m,in)){
      if(m->phase==PATH_MISSION_FINAL_ALIGN){
        if(error>m->heading_config.release_tolerance_rad ||
            m->goal_distance_m>m->pursuit_config.goal_tolerance_m)
          return Fail(m,PATH_MISSION_REASON_POSITION);
        Zero(m);m->phase=PATH_MISSION_COMPLETE;m->reason=PATH_MISSION_REASON_NONE;
        return true;
      }
      PurePursuitPoint reverse[PURE_PURSUIT_MAX_POINTS];
      for(unsigned i=0;i<m->count;i++)reverse[i]=m->originalpoints[m->direct_return?i:m->count-1-i];
      PurePursuitConfig returning=m->pursuit_config;
      /* Leave a position margin for the final in-place orientation change. */
      returning.goal_tolerance_m=fmaxf(.005f,returning.goal_tolerance_m*.5f);
      if(!PurePursuit_Load(&m->follower,&returning,reverse,m->count)||
          !PurePursuit_Start(&m->follower,in->x_m,in->y_m,in->yaw_rad))
        return Fail(m,PATH_MISSION_REASON_ALIGNMENT);
      Zero(m);HeadingController_Reset(&m->heading_controller);m->phase=PATH_MISSION_RETURN;
      m->phase_started_ms=m->checkpoint_ms=in->now_ms;m->checkpoint_progress_m=0;
      m->tracking_stationary=false;return true;
    }
  }else m->tracking_stationary=false;
  if(m->checkpoint_angle_abs_rad-error>=.008726646f){
    m->checkpoint_angle_abs_rad=error;m->checkpoint_ms=in->now_ms;
  }else if(in->now_ms-m->checkpoint_ms>=PATH_MISSION_STALL_MS)
    return Fail(m,PATH_MISSION_REASON_STALLED);
  return true;
}
bool PathMission_Step(PathMission *m,const PathMissionInput *in)
{
  if(!m)return false;
  if(!Active(m->phase)){Zero(m);return false;}
  if(!m->configured||!PurePursuitConfig_Valid(&m->pursuit_config)||!HeadingController_ConfigValid(&m->heading_config)||
      m->run_limit_ms<AC_ROUTE_LEGACY_RUNTIME_MS||m->run_limit_ms>AC_ROUTE_MAX_RUNTIME_MS)
    return Fail(m,PATH_MISSION_REASON_CONFIG);
  if(!in||!Range(in->dt_s,.001f,.03f))return Fail(m,PATH_MISSION_REASON_TIMING);
  if(!ValidInput(m,in))return Fail(m,PATH_MISSION_REASON_POSE);
  const uint32_t gap=in->now_ms-m->last_update_ms;
  if(m->input_seen&&(gap==0||gap>30U||fabsf(gap*.001f-in->dt_s)>.003f))
    return Fail(m,PATH_MISSION_REASON_TIMING);
  m->last_update_ms=in->now_ms;m->input_seen=true;
  if(in->now_ms-m->started_ms>=m->run_limit_ms)
    return Fail(m,PATH_MISSION_REASON_TIMEOUT);
  if(m->phase==PATH_MISSION_OUTBOUND||m->phase==PATH_MISSION_RETURN)return Follow(m,in);
  return Turn(m,in);
}
