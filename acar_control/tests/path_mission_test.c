#include "../path_mission.h"
#include "../xbox_home_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float pi=3.14159265358979323846f;
static const PurePursuitPoint line[]={{0,0},{1,0}};
static HeadingControllerConfig Heading(void)
{
  return (HeadingControllerConfig){.kp=1.5f,.ki=0,.kd=.15f,.max_rate_rad_s=.6f,
    .max_accel_rad_s2=1.2f,.tolerance_rad=pi/360,.release_tolerance_rad=pi/180};
}
static PathMissionInput Input(uint32_t now)
{return (PathMissionInput){.now_ms=now,.dt_s=.01f,.actuator_ready=true};}
static PathMission Ready(const PurePursuitPoint *points,unsigned count,float home_heading)
{
  PathMission m;PurePursuitConfig c=PurePursuitConfig_Default();HeadingControllerConfig h=Heading();
  assert(PathMission_Load(&m,&c,&h,points,count,home_heading));return m;
}
static void Zero(const PathMission *m)
{
  assert(m->command_speed_mps==0&&m->command_turn_rad_s==0);
  for(unsigned w=0;w<4;w++)assert(m->target_rpm[w]==0);
}
static void Bounded(const PathMission *m)
{
  assert(fabsf(m->command_speed_mps)<=m->pursuit_config.cruise_speed_mps+.000001f);
  assert(fabsf(m->command_turn_rad_s)<=m->pursuit_config.max_turn_rad_s+.000001f);
  for(unsigned w=0;w<4;w++)assert(isfinite(m->target_rpm[w])&&fabsf(m->target_rpm[w])<=m->pursuit_config.max_wheel_rpm);
  if(m->phase==PATH_MISSION_OUTBOUND||m->phase==PATH_MISSION_RETURN)
    for(unsigned w=0;w<4;w++)assert(m->target_rpm[w]>=0);
}
static void LoadStartAndStop(void)
{
  PathMission m;PurePursuitConfig c=PurePursuitConfig_Default();HeadingControllerConfig h=Heading();
  assert(!PathMission_Load(NULL,&c,&h,line,2,0));
  assert(!PathMission_Load(&m,NULL,&h,line,2,0)&&m.phase==PATH_MISSION_FAULT);Zero(&m);
  assert(!PathMission_Load(&m,&c,NULL,line,2,0));
  assert(!PathMission_Load(&m,&c,&h,line,2,NAN));
  assert(!PathMission_Load(&m,&c,&h,line,1,0));
  h.release_tolerance_rad=pi/90;assert(!PathMission_Load(&m,&c,&h,line,2,0));h=Heading();
  c.start_tolerance_m=.01f;assert(!PathMission_Load(&m,&c,&h,line,2,0));c=PurePursuitConfig_Default();
  const PurePursuitPoint long_path[]={{0,0},{2,0}};c.cruise_speed_mps=.02f;
  assert(!PathMission_Load(&m,&c,&h,long_path,2,0));c=PurePursuitConfig_Default();
  m=Ready(line,2,0);PathMissionInput in=Input(100);
  assert(m.phase==PATH_MISSION_IDLE&&m.total_length_m==2&&m.home_heading_rad==0);
  in.x_m=.151f;assert(!PathMission_Start(&m,&in)&&m.phase==PATH_MISSION_IDLE);Zero(&m);
  in=Input(100);in.gyro_ccw_rad_s=.11f;assert(!PathMission_Start(&m,&in));
  in=Input(100);assert(PathMission_Start(&m,&in));assert(!PathMission_Start(&m,&in));
  in=Input(110);assert(PathMission_Step(&m,&in));assert(m.command_speed_mps>0);
  PathMission_Stop(&m);assert(m.phase==PATH_MISSION_STOPPED);Zero(&m);
  assert(!PathMission_Start(&m,&in)); /* An explicit reload is required. */
  assert(PathMission_Load(&m,&m.pursuit_config,&m.heading_config,m.originalpoints,m.count,m.home_heading_rad));
  assert(m.phase==PATH_MISSION_IDLE&&m.originalpoints[1].x_m==1);
  assert(PathMission_Start(&m,&in));
}
static void InvalidInputAndFaultLatch(void)
{
  for(unsigned failure=0;failure<10;failure++){
    PathMission m=Ready(line,2,0);PathMissionInput in=Input(100);assert(PathMission_Start(&m,&in));in=Input(110);
    if(failure==0)in.x_m=NAN;
    if(failure==1)in.yaw_rad=INFINITY;
    if(failure==2)in.gyro_ccw_rad_s=NAN;
    if(failure==3)in.measured_max_wheel_mps=-1;
    if(failure==4)in.dt_s=.031f;
    if(failure==5)in.now_ms=100;
    if(failure==6)in.now_ms=99;
    if(failure==7)in.now_ms=140;
    if(failure==8)in.dt_s=.02f;
    if(failure==9)m.configured=false;
    assert(!PathMission_Step(&m,&in)&&m.phase==PATH_MISSION_FAULT);Zero(&m);
    PathMissionReason reason=m.reason;PathMission_Stop(&m);assert(m.phase==PATH_MISSION_FAULT&&m.reason==reason);
    in=Input(120);assert(!PathMission_Step(&m,&in));assert(!PathMission_Start(&m,&in));Zero(&m);
  }
  PathMission m=Ready(line,2,0);PathMissionInput in=Input(100);assert(PathMission_Start(&m,&in));
  in=Input(110);in.y_m=.2f;assert(!PathMission_Step(&m,&in)&&m.reason==PATH_MISSION_REASON_DEVIATION);Zero(&m);
}
static void Tick(PathMission *m,PathMissionInput *in)
{in->now_ms+=10;assert(PathMission_Step(m,in));Bounded(m);}
static void ToTurnaround(PathMission *m,PathMissionInput *in)
{
  *m=Ready(line,2,0);*in=Input(100);assert(PathMission_Start(m,in));
  in->x_m=.975f;Tick(m,in);assert(m->phase==PATH_MISSION_TURNAROUND);Zero(m);
  assert(m->home_heading_rad==0&&m->heading_target_rad==pi);
}
static void ObserveTurnWait(PathMission *m,PathMissionInput *in)
{
  in->measured_max_wheel_mps=.1f;
  for(unsigned i=0;i<40;i++){Tick(m,in);assert(!m->turn_permitted);Zero(m);}
  in->measured_max_wheel_mps=0;
  for(unsigned i=0;i<50;i++){Tick(m,in);assert(!m->turn_permitted);Zero(m);}
  Tick(m,in);assert(m->turn_permitted);Zero(m);
}
static void FullPhaseBoundaries(bool final_position_bad)
{
  PathMission m;PathMissionInput in;ToTurnaround(&m,&in);ObserveTurnWait(&m,&in);
  Tick(&m,&in);assert(m.command_turn_rad_s>0&&m.target_rpm[0]<0&&m.target_rpm[1]>0);
  in.yaw_rad=pi;in.measured_max_wheel_mps=.1f;
  for(unsigned i=0;i<100;i++){Tick(&m,&in);assert(m.phase==PATH_MISSION_TURNAROUND);Zero(&m);}
  in.measured_max_wheel_mps=0;
  for(unsigned i=0;i<50;i++){Tick(&m,&in);assert(m.phase==PATH_MISSION_TURNAROUND);}
  Tick(&m,&in);assert(m.phase==PATH_MISSION_RETURN);Zero(&m);
  assert(m.follower.points[0].x_m==1&&m.follower.points[1].x_m==0);
  assert(m.originalpoints[0].x_m==0&&m.originalpoints[1].x_m==1);
  assert(m.follower.config.goal_tolerance_m==.015f&&m.pursuit_config.goal_tolerance_m==.03f);
  Tick(&m,&in);assert(m.command_speed_mps>0&&m.target_rpm[0]>=0&&m.target_rpm[1]>=0);
  in.x_m=.01f;Tick(&m,&in);assert(m.phase==PATH_MISSION_FINAL_ALIGN&&m.remaining_m==0);Zero(&m);
  assert(m.heading_target_rad==0&&m.home_heading_rad==0);
  ObserveTurnWait(&m,&in);Tick(&m,&in);assert(m.command_turn_rad_s<0&&m.target_rpm[0]>0&&m.target_rpm[1]<0);
  in.yaw_rad=.4f*pi/180;Tick(&m,&in);assert(m.heading_controller.holding);
  in.yaw_rad=.8f*pi/180; /* Acquired state may settle inside the 1-degree release band. */
  if(final_position_bad)in.x_m=.04f;
  for(unsigned i=0;i<60&&m.phase==PATH_MISSION_FINAL_ALIGN;i++){
    in.now_ms+=10;
    const bool ok=PathMission_Step(&m,&in);
    if(!ok)break;
  }
  if(final_position_bad){assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_POSITION);}
  else {assert(m.phase==PATH_MISSION_COMPLETE&&fabsf(m.heading_error_rad)<pi/180);assert(!PathMission_Start(&m,&in));}
  Zero(&m);
}
static void StallsTimeoutAndClockWrap(void)
{
  PathMission m=Ready(line,2,0);PathMissionInput in=Input(100);assert(PathMission_Start(&m,&in));
  for(unsigned i=0;i<400;i++){in.now_ms+=10;if(!PathMission_Step(&m,&in))break;}
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_STALLED);Zero(&m);
  ToTurnaround(&m,&in);ObserveTurnWait(&m,&in);
  for(unsigned i=0;i<400;i++){in.now_ms+=10;if(!PathMission_Step(&m,&in))break;}
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_STALLED);Zero(&m);
  ToTurnaround(&m,&in);ObserveTurnWait(&m,&in);
  for(unsigned i=0;i<2100&&m.phase==PATH_MISSION_TURNAROUND;i++){
    in.now_ms+=10;in.yaw_rad+=.00003f;in.gyro_ccw_rad_s=.003f;in.measured_max_wheel_mps=.0003f;
    if(!PathMission_Step(&m,&in))break;
  }
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_TIMEOUT);Zero(&m);
  const PurePursuitPoint long_path[]={{-2,0},{3,0}};
  m=Ready(long_path,2,0);in=Input(100);in.x_m=-2;assert(PathMission_Start(&m,&in));
  for(unsigned i=0;i<18000;i++){
    in.now_ms+=10;in.x_m+=.0002f;in.measured_max_wheel_mps=.02f;
    if(!PathMission_Step(&m,&in))break;
  }
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_TIMEOUT);Zero(&m);
  m=Ready(line,2,0);in=Input(UINT32_MAX-500U);assert(PathMission_Start(&m,&in));
  in.x_m=.975f;Tick(&m,&in);
  for(unsigned i=0;i<51;i++)Tick(&m,&in);
  assert(m.phase==PATH_MISSION_TURNAROUND&&m.turn_permitted&&in.now_ms<100U);
}
static void Synthetic(const PurePursuitPoint *points,unsigned count,float initial_heading,const char *label)
{
  PathMission m=Ready(points,count,initial_heading);PathMissionInput in=Input(100);
  in.x_m=points[0].x_m;in.y_m=points[0].y_m;in.yaw_rad=initial_heading;
  assert(PathMission_Start(&m,&in));
  float left=0,right=0;bool phases[8]={0};bool outbound_acquired=false,final_acquired=false;
  unsigned step=0;
  for(;step<18000&&m.phase!=PATH_MISSION_COMPLETE&&m.phase!=PATH_MISSION_FAULT;step++){
    const float old_progress=m.progress_m;
    in.now_ms+=10;in.gyro_ccw_rad_s=(right-left)/m.pursuit_config.track_m;
    in.measured_max_wheel_mps=fmaxf(fabsf(left),fabsf(right));
    assert(PathMission_Step(&m,&in));Bounded(&m);assert(m.progress_m+.000001f>=old_progress);
    phases[m.phase]=true;
    if(m.phase==PATH_MISSION_TURNAROUND&&m.heading_controller.holding)outbound_acquired=true;
    if(m.phase==PATH_MISSION_FINAL_ALIGN&&m.heading_controller.holding)final_acquired=true;
    if(m.phase==PATH_MISSION_COMPLETE)break;
    const float scale=pi*m.pursuit_config.wheel_diameter_m/60;
    left+=(m.target_rpm[0]*scale*.95f-left)*(.01f/.12f);
    right+=(m.target_rpm[1]*scale-right)*(.01f/.12f);
    const float speed=(left+right)*.5f,rate=(right-left)/m.pursuit_config.track_m;
    in.x_m+=speed*cosf(in.yaw_rad+rate*.005f)*.01f;
    in.y_m+=speed*sinf(in.yaw_rad+rate*.005f)*.01f;
    in.yaw_rad=remainderf(in.yaw_rad+rate*.01f,2*pi);
  }
  if(m.phase!=PATH_MISSION_COMPLETE)printf("failed phase%d reason%d pose%.3f %.3f %.2fdeg\n",m.phase,m.reason,in.x_m,in.y_m,in.yaw_rad*180/pi);
  assert(m.phase==PATH_MISSION_COMPLETE);Zero(&m);
  assert(phases[PATH_MISSION_OUTBOUND]&&phases[PATH_MISSION_FINAL_ALIGN]);
  assert(phases[PATH_MISSION_TURNAROUND]==m.return_required&&phases[PATH_MISSION_RETURN]==m.return_required);
  assert((!m.return_required||outbound_acquired)&&final_acquired);
  const float position_error=hypotf(in.x_m-points[0].x_m,in.y_m-points[0].y_m);
  const float heading_error=fabsf(remainderf(initial_heading-in.yaw_rad,2*pi));
  assert(position_error<=m.pursuit_config.goal_tolerance_m&&heading_error<=m.heading_config.release_tolerance_rad);
  printf("path mission synthetic %s: home error%.3fm heading%.3fdeg time%.2fs; not physical validation\n",label,position_error,heading_error*180/pi,step*.01);
}
static void DirectHomeReturn(void)
{
  PathMission m;PurePursuitConfig c=PurePursuitConfig_Default();HeadingControllerConfig h=Heading();
  PurePursuitPoint last={.6f,.2f},home={0,0};
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,.25f));
  assert(m.direct_return&&m.count==2&&fabsf(m.total_length_m-hypotf(.6f,.2f))<.000001f);
  PathMissionInput in=Input(100);in.x_m=.6f;in.y_m=.2f;in.yaw_rad=.6f;
  assert(PathMission_Start(&m,&in)&&m.phase==PATH_MISSION_TURNAROUND);
  float left=0,right=0;bool followed=false;unsigned step;
  for(step=0;step<10000&&m.phase!=PATH_MISSION_COMPLETE;step++){
    in.now_ms+=10;in.gyro_ccw_rad_s=(right-left)/.2f;
    in.measured_max_wheel_mps=fmaxf(fabsf(left),fabsf(right));
    assert(PathMission_Step(&m,&in));Bounded(&m);
    if(m.phase==PATH_MISSION_RETURN)followed=true;
    assert(m.phase!=PATH_MISSION_OUTBOUND);
    float scale=pi*.068f/60;
    left+=(m.target_rpm[0]*scale*.95f-left)*(.01f/.12f);
    right+=(m.target_rpm[1]*scale-right)*(.01f/.12f);
    float speed=(left+right)*.5f,rate=(right-left)/.2f;
    in.x_m+=speed*cosf(in.yaw_rad+rate*.005f)*.01f;
    in.y_m+=speed*sinf(in.yaw_rad+rate*.005f)*.01f;
    in.yaw_rad=remainderf(in.yaw_rad+rate*.01f,2*pi);
  }
  assert(m.phase==PATH_MISSION_COMPLETE&&followed);Zero(&m);
  assert(hypotf(in.x_m,in.y_m)<=.03f&&fabsf(remainderf(in.yaw_rad-.25f,2*pi))<=pi/180);
  printf("direct Xbox home return synthetic: home%.3fm heading%.3fdeg %.2fs; not physical validation\n",hypotf(in.x_m,in.y_m),fabsf(remainderf(in.yaw_rad-.25f,2*pi))*180/pi,step*.01);
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,.25f));
  in=Input(100);assert(!PathMission_Start(&m,&in)); /* Home is too far from last checkpoint to re-run. */
  last=(PurePursuitPoint){.01f,0};assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));
  in=Input(100);in.x_m=.01f;assert(PathMission_Start(&m,&in)&&m.phase==PATH_MISSION_FINAL_ALIGN);
  for(unsigned i=0;i<120&&m.phase!=PATH_MISSION_COMPLETE;i++)Tick(&m,&in);
  assert(m.phase==PATH_MISSION_COMPLETE);Zero(&m);
}
static void LongReturnBudgetsAndAdmission(void)
{
  assert(PathMission_HomeReturnBudgetMs(0,.08f)==180000);
  assert(PathMission_HomeReturnBudgetMs(5,.08f)==180000);
  const uint32_t budget10=PathMission_HomeReturnBudgetMs(10,.08f);
  const uint32_t budget50=PathMission_HomeReturnBudgetMs(50,.08f);
  const uint32_t budget100=PathMission_HomeReturnBudgetMs(100,.08f);
  assert(budget10>=196250&&budget10<=196251);
  assert(budget50>=821250&&budget50<=821251);
  assert(budget100>=1602500&&budget100<=1602501);
  assert(PathMission_HomeReturnBudgetMs(100.001f,.08f)==0);
  assert(PathMission_HomeReturnBudgetMs(100,.02f)==0); /* Infeasible under 30min. */
  assert(PathMission_HomeReturnBudgetMs(NAN,.08f)==0);
  assert(PathMission_HomeReturnBudgetMs(50,INFINITY)==0);
  assert(PathMission_HomeReturnBudgetMs(50,0)==0);
  PathMission m;PurePursuitConfig c=PurePursuitConfig_Default();HeadingControllerConfig h=Heading();
  const PurePursuitPoint last={50,0},home={0,0};
  assert(!PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));Zero(&m);
  c.coordinate_limit_m=100;c.path_length_limit_m=100;
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0)&&m.run_limit_ms==budget50);
  PathMissionInput in=Input(100);in.x_m=50;in.yaw_rad=pi;
  assert(PathMission_Start(&m,&in));
  in=Input(110);in.x_m=100.501f;
  assert(!PathMission_Step(&m,&in)&&m.reason==PATH_MISSION_REASON_POSE);Zero(&m);
  assert(!PathMission_LoadHomeReturn(&m,&c,&h,(PurePursuitPoint){-60,0},(PurePursuitPoint){60,0},0));Zero(&m);
  assert(PathMission_LoadHomeReturn(&m,&c,&h,(PurePursuitPoint){100,0},home,0));
  c.cruise_speed_mps=.02f;
  assert(!PathMission_LoadHomeReturn(&m,&c,&h,(PurePursuitPoint){100,0},home,0));Zero(&m);
  c.cruise_speed_mps=.08f;
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));
  in=Input(100);in.x_m=50;in.yaw_rad=pi;assert(PathMission_Start(&m,&in));
  m.run_limit_ms=AC_ROUTE_MAX_RUNTIME_MS+1;
  in.now_ms=110;assert(!PathMission_Step(&m,&in)&&m.reason==PATH_MISSION_REASON_CONFIG);Zero(&m);
  /* Increasing the route timeout does not relax the 4s no-motion monitor. */
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));
  in=Input(100);in.x_m=50;in.yaw_rad=0;assert(PathMission_Start(&m,&in));
  for(unsigned i=0;i<500&&m.phase!=PATH_MISSION_FAULT;i++){in.now_ms+=10;(void)PathMission_Step(&m,&in);}
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_STALLED);Zero(&m);
}
static void DefaultHomeReturnBudgetCompatibility(void)
{
  PathMission m;PurePursuitConfig c=PurePursuitConfig_Default();HeadingControllerConfig h=Heading();
  c.cruise_speed_mps=.02f;
  const PurePursuitPoint last={2.5f,0},home={0,0},far_home={-2.5f,0};
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));
  assert(m.run_limit_ms==180000&&m.total_length_m==2.5f);Zero(&m);
  assert(!PathMission_LoadHomeReturn(&m,&c,&h,last,far_home,0));
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_CONFIG);Zero(&m);
  /* A deliberately expanded domain opts into the larger time budget. */
  c.coordinate_limit_m=100;c.path_length_limit_m=100;
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));
  assert(m.run_limit_ms>=196250&&m.run_limit_ms<=196251);Zero(&m);
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,far_home,0));
  assert(m.run_limit_ms>=352500&&m.run_limit_ms<=352501);Zero(&m);
}
static void XboxFastBudget(void)
{
  PathMission m;PurePursuitConfig c=ACarXboxHomeConfig();HeadingControllerConfig h=Heading();
  const PurePursuitPoint last={100,0},home={0,0};
  assert(PathMission_HomeReturnBudgetMs(100,.25f)==0); /* Public legacy helper stays bounded. */
  assert(PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));
  assert(m.run_limit_ms>=547000&&m.run_limit_ms<=548000&&m.pursuit_config.max_wheel_rpm==ACAR_XBOX_MAX_WHEEL_RPM);Zero(&m);
  c.limit_policy=PURE_PURSUIT_POLICY_LEGACY;
  assert(!PathMission_LoadHomeReturn(&m,&c,&h,last,home,0));Zero(&m);
  c=ACarXboxHomeConfig();assert(PathMission_LoadHomeReturn(&m,&c,&h,(PurePursuitPoint){10,0},home,0));
  assert(m.run_limit_ms>=187000&&m.run_limit_ms<=188000);Zero(&m);
}
static PathMission CircuitReady(const PurePursuitPoint *points,unsigned count,float home_heading)
{
  PathMission m;PurePursuitConfig c=ACarXboxCircuitConfig();HeadingControllerConfig h=Heading();
  assert(PathMission_LoadClosedCircuit(&m,&c,&h,points,count,home_heading));return m;
}
static void CircuitAdmissionAndGates(void)
{
  const PurePursuitPoint triangle[]={{0,0},{.6f,0},{.3f,.4f}};
  PathMission m=CircuitReady(triangle,3,.2f);PathMissionInput in=Input(100);
  const float taught=.6f+.5f,closure=.5f;
  assert(m.circuit_mode&&m.count==3&&fabsf(m.total_length_m-taught-2*closure)<.000001f);
  assert(m.run_limit_ms>=190000&&m.run_limit_ms<=200000&&m.home_heading_rad==.2f);
  assert(!PathMission_Start(&m,&in)); /* It starts at the last point, never an inferred nearest branch. */
  in.x_m=.3f;in.y_m=.4f;in.yaw_rad=atan2f(-.4f,-.3f);
  assert(PathMission_Start(&m,&in));assert(m.circuit_leg==0&&m.circuit_target==0&&m.circuit_visited==0);
  while(m.phase==PATH_MISSION_TURNAROUND)Tick(&m,&in);
  assert(m.phase==PATH_MISSION_RETURN&&m.follower.count==2);
  in.x_m=in.y_m=0;Tick(&m,&in);assert(m.circuit_leg_arrived&&m.circuit_visited==0);
  in.measured_max_wheel_mps=.1f;
  for(unsigned i=0;i<60;i++){Tick(&m,&in);assert(m.circuit_leg==0&&m.circuit_visited==0);Zero(&m);}
  in.measured_max_wheel_mps=0;
  for(unsigned i=0;i<50;i++){Tick(&m,&in);assert(m.circuit_leg==0);}
  Tick(&m,&in);assert(m.circuit_leg==1&&m.circuit_visited==1&&m.circuit_target==1);
  assert(m.phase==PATH_MISSION_TURNAROUND&&m.circuit_stage==PATH_CIRCUIT_ORDERED);Zero(&m);
  const PathMission saved=m;PathMission_Stop(&m);assert(m.phase==PATH_MISSION_STOPPED);
  assert(m.count==saved.count&&memcmp(m.originalpoints,saved.originalpoints,sizeof(m.originalpoints))==0);
  assert(!PathMission_Start(&m,&in)&&!PathMission_Step(&m,&in));Zero(&m);
  m=CircuitReady(triangle,3,0);in=Input(100);in.x_m=.3f;in.y_m=.4f;
  assert(PathMission_Start(&m,&in));
  for(unsigned i=0;i<500&&m.phase!=PATH_MISSION_FAULT;i++){in.now_ms+=10;(void)PathMission_Step(&m,&in);}
  assert(m.phase==PATH_MISSION_FAULT&&m.reason==PATH_MISSION_REASON_STALLED);Zero(&m);
  m=CircuitReady(triangle,3,0);in=Input(100);in.x_m=.3f;in.y_m=.4f;
  assert(PathMission_Start(&m,&in));in.now_ms+=40;
  assert(!PathMission_Step(&m,&in)&&m.reason==PATH_MISSION_REASON_TIMING);Zero(&m);
  const PurePursuitPoint collinear[]={{0,0},{.5f,0},{1,0}};
  m=CircuitReady(collinear,3,0);in=Input(100);in.x_m=1;in.yaw_rad=pi;
  assert(PathMission_Start(&m,&in));while(m.phase==PATH_MISSION_TURNAROUND)Tick(&m,&in);
  in.x_m=-.1f;in.now_ms+=10;
  assert(!PathMission_Step(&m,&in)&&m.phase==PATH_MISSION_FAULT&&m.circuit_visited==0);Zero(&m);
  PurePursuitConfig c=ACarXboxCircuitConfig();HeadingControllerConfig h=Heading();
  const PurePursuitPoint taught200[]={{0,0},{100,0},{0,0}};
  assert(PathMission_LoadClosedCircuit(&m,&c,&h,taught200,3,0)&&m.total_length_m==200&&m.run_limit_ms>1064000&&m.run_limit_ms<=AC_ROUTE_MAX_RUNTIME_MS);
  const PurePursuitPoint segment120[]={{-60,0},{60,0},{0,0}};
  assert(PathMission_LoadClosedCircuit(&m,&c,&h,segment120,3,0)&&m.total_length_m==300&&m.run_limit_ms>1564000&&m.run_limit_ms<=AC_ROUTE_MAX_RUNTIME_MS);
  const PurePursuitPoint too_long[]={{0,0},{100,0},{0,0},{.001f,0}};
  assert(!PathMission_LoadClosedCircuit(&m,&c,&h,too_long,4,0)&&m.reason==PATH_MISSION_REASON_PATH);Zero(&m);
  const PurePursuitPoint too_far[]={{-60,0},{60,0}};
  assert(!PathMission_LoadClosedCircuit(&m,&c,&h,too_far,2,0)&&m.reason==PATH_MISSION_REASON_PATH);
  const PurePursuitPoint too_slow[]={{-100,0},{50,0},{0,0}};
  assert(!PathMission_LoadClosedCircuit(&m,&c,&h,too_slow,3,0)&&m.reason==PATH_MISSION_REASON_CONFIG);
  const PurePursuitPoint duplicate[]={{0,0},{0,0}};
  assert(!PathMission_LoadClosedCircuit(&m,&c,&h,duplicate,2,0));
  const PurePursuitPoint outside[]={{0,0},{100.001f,0}};
  assert(!PathMission_LoadClosedCircuit(&m,&c,&h,outside,2,0));
  PurePursuitPoint points[32];for(unsigned i=0;i<32;i++)points[i]=(PurePursuitPoint){i*.001f,0};
  assert(PathMission_LoadClosedCircuit(&m,&c,&h,points,32,0)&&m.count==32&&m.run_limit_ms>=296000);
  assert(!PathMission_LoadClosedCircuit(&m,&c,&h,points,33,0));
}
static void SyntheticCircuit(const PurePursuitPoint *points,unsigned count,const char *label)
{
  PathMission m=CircuitReady(points,count,.2f);PathMissionInput in=Input(100);
  in.x_m=points[count-1].x_m;in.y_m=points[count-1].y_m;in.yaw_rad=.4f;
  assert(PathMission_Start(&m,&in));
  float left=0,right=0;unsigned step,visited=0,leg=0;bool entry=false,ordered=false,closing=false;
  for(step=0;step<m.run_limit_ms/10&&m.phase!=PATH_MISSION_COMPLETE;step++){
    const float previous=m.progress_m;
    in.now_ms+=10;in.gyro_ccw_rad_s=(right-left)/.2f;
    in.measured_max_wheel_mps=fmaxf(fabsf(left),fabsf(right));
    const bool ok=PathMission_Step(&m,&in);
    if(!ok)printf("circuit failure %s phase%d reason%d leg%u visited%u at%.3f %.3f %.2fdeg\n",label,m.phase,m.reason,m.circuit_leg,m.circuit_visited,in.x_m,in.y_m,in.yaw_rad*180/pi);
    assert(ok);Bounded(&m);assert(m.progress_m+.000001f>=previous);
    assert(m.circuit_leg==leg||m.circuit_leg==leg+1);leg=m.circuit_leg;
    if(m.circuit_visited!=visited){
      assert(m.circuit_visited==visited+1);visited=m.circuit_visited;
      assert(hypotf(in.x_m-points[visited-1].x_m,in.y_m-points[visited-1].y_m)<=.03f);
    }
    if(m.phase==PATH_MISSION_RETURN){entry=true;assert(m.circuit_leg==0);}
    if(m.phase==PATH_MISSION_OUTBOUND){ordered=true;assert(m.circuit_leg>=1);}
    if(m.circuit_stage==PATH_CIRCUIT_CLOSURE)closing=true;
    if(m.phase==PATH_MISSION_FINAL_ALIGN||m.phase==PATH_MISSION_COMPLETE)assert(visited==count&&leg==count);
    const float scale=pi*.068f/60;
    left+=(m.target_rpm[0]*scale*.95f-left)*(.01f/.12f);
    right+=(m.target_rpm[1]*scale-right)*(.01f/.12f);
    const float speed=(left+right)*.5f,rate=(right-left)/.2f;
    in.x_m+=speed*cosf(in.yaw_rad+rate*.005f)*.01f;in.y_m+=speed*sinf(in.yaw_rad+rate*.005f)*.01f;
    in.yaw_rad=remainderf(in.yaw_rad+rate*.01f,2*pi);
  }
  assert(m.phase==PATH_MISSION_COMPLETE&&visited==count&&entry&&ordered&&closing);Zero(&m);
  assert(m.circuit_stage==PATH_CIRCUIT_FINISHED&&m.circuit_leg==count);
  assert(hypotf(in.x_m-points[0].x_m,in.y_m-points[0].y_m)<=.03f);
  assert(fabsf(remainderf(in.yaw_rad-.2f,2*pi))<=pi/180);
  assert(!PathMission_Start(&m,&in));
  printf("ordered circuit synthetic %s: %u checkpoints in order, %.2fs; not physical validation\n",label,count,step*.01);
}
int main(void)
{
  LoadStartAndStop();InvalidInputAndFaultLatch();FullPhaseBoundaries(false);FullPhaseBoundaries(true);StallsTimeoutAndClockWrap();DirectHomeReturn();LongReturnBudgetsAndAdmission();DefaultHomeReturnBudgetCompatibility();XboxFastBudget();
  CircuitAdmissionAndGates();
  const PurePursuitPoint triangle[]={{0,0},{.6f,0},{.35f,.45f}};
  SyntheticCircuit(triangle,3,"triangle");
  const PurePursuitPoint quadrilateral[]={{0,0},{.7f,.1f},{.5f,.65f},{-.1f,.4f}};
  SyntheticCircuit(quadrilateral,4,"irregular quadrilateral");
  const PurePursuitPoint already_closed[]={{0,0},{.4f,0},{.3f,.4f},{0,0}};
  SyntheticCircuit(already_closed,4,"already closed, no early completion");
  const PurePursuitPoint tiny[]={{0,0},{.001f,0},{.002f,0}};
  SyntheticCircuit(tiny,3,"short points confirmed in tolerance");
  const PurePursuitPoint crossing[]={{0,0},{.6f,.5f},{0,.5f},{.6f,0}};
  SyntheticCircuit(crossing,4,"crossing route keeps checkpoint order");
  Synthetic(line,2,0,"straight out/back");
  PurePursuitPoint arc[9];for(unsigned i=0;i<9;i++){float a=i*pi/16;arc[i]=(PurePursuitPoint){.6f*sinf(a),.6f*(1-cosf(a))};}
  Synthetic(arc,9,0,"curve out/back");
  const float heading=179*pi/180;PurePursuitPoint rotated[]={{0,0},{.5f*cosf(heading),.5f*sinf(heading)}};
  Synthetic(rotated,2,heading,"heading wrap");
  PurePursuitPoint closed[25];for(unsigned i=0;i<25;i++){float a=i*pi/12;closed[i]=(PurePursuitPoint){.4f*sinf(a),.4f*(1-cosf(a))};}
  Synthetic(closed,25,0,"closed loop without redundant return");
  PathMission admission;PurePursuitConfig slow=PurePursuitConfig_Default();HeadingControllerConfig heading_config=Heading();
  slow.cruise_speed_mps=.02f;
  assert(PathMission_Load(&admission,&slow,&heading_config,closed,25,0));
  assert(!admission.return_required&&fabsf(admission.total_length_m-admission.leg_length_m)<.000001f);
  puts("path mission phase, standstill, reverse-route, final pose, timeout and fault tests passed");return 0;
}
