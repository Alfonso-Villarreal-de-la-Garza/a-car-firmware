#include "../fused_navigation.h"
#include "../xbox_home_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double pi=3.14159265358979323846;
static const PurePursuitPoint line[]={{0,0},{1,0}};
static ACarFusedNavigationInput Input(uint32_t now)
{
  return (ACarFusedNavigationInput){.now_ms=now,.gyro_sample_ms=now,.dt_s=.01f,
    .encoders_valid=true,.gyro_valid=true,.gyro_calibrated=true,
    .supervisor_ok=true,.actuator_ready=true};
}
static void Zero(const ACarFusedNavigation *n)
{
  assert(n->command_speed_mps==0&&n->command_turn_rad_s==0);
  for(unsigned w=0;w<4;w++)assert(n->target_rpm[w]==0);
}
static ACarFusedNavigation Ready(uint32_t now)
{
  ACarFusedNavigation n;assert(ACarFusedNavigation_Init(&n,NULL));
  ACarFusedNavigationInput in=Input(now);assert(ACarFusedNavigation_Step(&n,&in));return n;
}
static void Load(ACarFusedNavigation *n,const PurePursuitPoint *p,unsigned count,float home)
{
  PurePursuitConfig c=PurePursuitConfig_Default();
  assert(ACarFusedNavigation_LoadPath(n,&c,p,count,home));Zero(n);
}
static ACarFusedNavigation Started(uint32_t now)
{ACarFusedNavigation n=Ready(now);Load(&n,line,2,0);assert(ACarFusedNavigation_StartPath(&n,now));return n;}
static void ConfigurationAndFreshPose(void)
{
  ACarFusedNavigation n;assert(ACarFusedNavigation_Init(&n,NULL));Load(&n,line,2,0);
  assert(!ACarFusedNavigation_StartPath(&n,100));
  n=Ready(100);PurePursuitConfig c=PurePursuitConfig_Default(),bad=c;
  bad.track_m=.21f;assert(!ACarFusedNavigation_LoadPath(&n,&bad,line,2,0));
  bad=c;bad.wheel_diameter_m=.07f;assert(!ACarFusedNavigation_LoadPath(&n,&bad,line,2,0));
  bad=c;bad.max_wheel_rpm=46;assert(!ACarFusedNavigation_LoadPath(&n,&bad,line,2,0));
  bad=c;bad.max_turn_rad_s=.7f;assert(!ACarFusedNavigation_LoadPath(&n,&bad,line,2,0));
  const PurePursuitPoint duplicate[]={{0,0},{0,0}};
  assert(!ACarFusedNavigation_LoadPath(&n,&c,duplicate,2,0));
  assert(n.state!=ACAR_FUSED_RUNNING);Zero(&n);
  n=Ready(100);Load(&n,line,2,0);assert(!ACarFusedNavigation_StartPath(&n,131));
  n=Ready(100);Load(&n,line,2,0);n.last_gyro_sample_ms=69;
  assert(!ACarFusedNavigation_StartPath(&n,100));
  n=Ready(100);Load(&n,line,2,0);n.supervisor_ok=false;
  assert(!ACarFusedNavigation_StartPath(&n,100));
  n=Ready(100);Load(&n,line,2,0);n.measured_max_wheel_mps=.031f;
  assert(!ACarFusedNavigation_StartPath(&n,100));
  n=Ready(100);assert(ACarFusedNavigation_ResetPose(&n,1,-.5,.2));
  ACarFusedNavigationInput in=Input(110);assert(ACarFusedNavigation_Step(&n,&in));
  const PurePursuitPoint translated[]={{1,-.5f},{1.5f,-.4f}};
  Load(&n,translated,2,.2f);
  double x=n.x_m,y=n.y_m,yaw=n.yaw_rad,path=n.path_m;
  assert(ACarFusedNavigation_StartPath(&n,110));
  assert(n.x_m==x&&n.y_m==y&&n.yaw_rad==yaw&&n.path_m==path);
  assert(n.mission.home_heading_rad==.2f&&n.mode==ACAR_FUSED_PATH);Zero(&n);
  assert(!ACarFusedNavigation_LoadPath(&n,&c,translated,2,.2f));
  assert(ACarFusedNavigation_ResetPose(&n,0,0,0));
  assert(!n.mission.configured&&!ACarFusedNavigation_StartPath(&n,110));Zero(&n);
}
static void XboxPolicyIsExplicit(void)
{
  ACarFusedNavigation n=Ready(100);
  PurePursuitConfig fast=ACarXboxHomeConfig();
  assert(!ACarFusedNavigation_LoadPath(&n,&fast,line,2,0));
  assert(ACarFusedNavigation_LoadHomeReturn(&n,&fast,line[1],line[0],0));
  assert(n.config.max_target_rpm==45 && n.mission.pursuit_config.max_wheel_rpm==ACAR_XBOX_MAX_WHEEL_RPM);
  assert(n.mission.pursuit_config.cruise_speed_mps==ACAR_XBOX_CRUISE_SPEED_MPS);
  fast.limit_policy=PURE_PURSUIT_POLICY_LEGACY;
  assert(!ACarFusedNavigation_LoadHomeReturn(&n,&fast,line[1],line[0],0));
  Zero(&n);
}
static void FailStopsAndLease(void)
{
  for(unsigned failure=0;failure<9;failure++){
    ACarFusedNavigation n=Started(100);ACarFusedNavigationInput in=Input(110);
    if(failure==0)in.encoders_valid=false;
    if(failure==1)in.gyro_calibrated=false;
    if(failure==2)in.gyro_valid=false;
    if(failure==3)in.gyro_ccw_rad_s=NAN;
    if(failure==4)in.raw_delta[0]=INT16_MIN;
    if(failure==5)in.dt_s=.031f;
    if(failure==6)in.supervisor_ok=false;
    if(failure==7)in.gyro_sample_ms=79;
    if(failure==8)in.now_ms=in.gyro_sample_ms=100;
    (void)ACarFusedNavigation_Step(&n,&in);
    assert(n.state==ACAR_FUSED_FAULT);Zero(&n);
    ACarFusedNavigationReason reason=n.reason;
    in=Input(in.now_ms+10);assert(ACarFusedNavigation_Step(&n,&in));
    assert(n.state==ACAR_FUSED_FAULT&&n.reason==reason);Zero(&n);
    assert(!ACarFusedNavigation_StartPath(&n,in.now_ms));
  }
  ACarFusedNavigation n=Started(100);
  for(uint32_t now=110;now<=400;now+=10){ACarFusedNavigationInput in=Input(now);assert(ACarFusedNavigation_Step(&n,&in));}
  assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_LEASE);Zero(&n);
  assert(!ACarFusedNavigation_Heartbeat(&n,401));
  n=Started(100);assert(!ACarFusedNavigation_Heartbeat(&n,400));
  assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_LEASE);Zero(&n);
  n=Started(UINT32_MAX-100);
  for(unsigned step=1;step<30;step++){
    uint32_t now=UINT32_MAX-100+10*step;
    if(step%10==0)assert(ACarFusedNavigation_Heartbeat(&n,now));
    ACarFusedNavigationInput in=Input(now);assert(ACarFusedNavigation_Step(&n,&in));
  }
  assert(n.state==ACAR_FUSED_RUNNING);ACarFusedNavigation_Stop(&n,ACAR_FUSED_REASON_REQUESTED);
  assert(!ACarFusedNavigation_StartPath(&n,n.last_update_ms));Zero(&n);
}
static void ExplicitLeaseRecovery(void)
{
  ACarFusedNavigation n=Started(100);assert(!ACarFusedNavigation_Heartbeat(&n,400));
  assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_LEASE);
  for(uint32_t now=110;now<=400;now+=10){ACarFusedNavigationInput in=Input(now);assert(ACarFusedNavigation_Step(&n,&in));}
  assert(n.state==ACAR_FUSED_FAULT); /* Fresh sensor data never rearms itself. */
  n.x_m=.4;n.y_m=-.2;n.yaw_rad=.3;n.path_m=1.2;
  double x=n.x_m,y=n.y_m,yaw=n.yaw_rad,path=n.path_m;
  assert(!ACarFusedNavigation_RecoverLease(&n,431));
  n.reason=ACAR_FUSED_REASON_IMU;assert(!ACarFusedNavigation_RecoverLease(&n,400));n.reason=ACAR_FUSED_REASON_LEASE;
  n.measured_max_wheel_mps=.031f;assert(!ACarFusedNavigation_RecoverLease(&n,400));n.measured_max_wheel_mps=0;
  n.supervisor_ok=false;assert(!ACarFusedNavigation_RecoverLease(&n,400));n.supervisor_ok=true;
  n.gyro_ccw_rad_s=.11f;assert(!ACarFusedNavigation_RecoverLease(&n,400));n.gyro_ccw_rad_s=0;
  assert(ACarFusedNavigation_RecoverLease(&n,400));Zero(&n);
  assert(n.state==ACAR_FUSED_STOPPED&&n.reason==ACAR_FUSED_REASON_REQUESTED);
  assert(n.x_m==x&&n.y_m==y&&n.yaw_rad==yaw&&n.path_m==path);
  assert(!ACarFusedNavigation_RecoverLease(&n,400));
  assert(!ACarFusedNavigation_StartPath(&n,400)); /* Recovery alone cannot restart an old stopped mission. */
}
static void PathUsesItsOwnRuntime(void)
{
  ACarFusedNavigation n=Started(100);double residual=0;
  unsigned step;
  for(step=1;step<=18000;step++){
    uint32_t now=100+10*step;if(step%10==0)assert(ACarFusedNavigation_Heartbeat(&n,now));
    ACarFusedNavigationInput in=Input(now);
    residual+=.003*.01/(pi*.068)*n.config.counts_per_rev[0];
    int count=(int)lround(residual);residual-=count;
    for(unsigned w=0;w<4;w++)in.raw_delta[w]=(int16_t)(count*n.config.encoder_sign[w]);
    assert(ACarFusedNavigation_Step(&n,&in));
    if(step==2500)assert(n.state==ACAR_FUSED_RUNNING&&n.mode==ACAR_FUSED_PATH);
    if(n.state==ACAR_FUSED_FAULT)break;
  }
  assert(step==18000&&n.reason==ACAR_FUSED_REASON_TIMEOUT);Zero(&n);
}
static ACarFusedNavigation SupervisorFault(void)
{
  ACarFusedNavigation n=Started(100);ACarFusedNavigationInput in=Input(110);in.supervisor_ok=false;
  assert(ACarFusedNavigation_Step(&n,&in));
  assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_SUPERVISOR&&n.valid);Zero(&n);
  return n;
}
static void ExplicitSupervisorRecovery(void)
{
  ACarFusedNavigation n=SupervisorFault();
  n.x_m=.4;n.y_m=-.2;n.yaw_rad=.3;n.path_m=1.2;
  const double x=n.x_m,y=n.y_m,yaw=n.yaw_rad,path=n.path_m;
  const PathMission mission=n.mission;
  assert(ACarFusedNavigation_RequestSupervisorRecovery(&n,110));
  assert(n.supervisor_recovery_pending&&n.state==ACAR_FUSED_FAULT);Zero(&n);
  ACarFusedNavigationInput in=Input(120);assert(ACarFusedNavigation_Step(&n,&in));
  assert(!n.supervisor_recovery_pending&&n.state==ACAR_FUSED_STOPPED&&n.reason==ACAR_FUSED_REASON_NONE);
  assert(n.x_m==x&&n.y_m==y&&n.yaw_rad==yaw&&n.path_m==path);
  assert(memcmp(&n.mission,&mission,sizeof(mission))==0); /* Route/configuration/heading retained. */
  assert(!ACarFusedNavigation_StartPath(&n,120));Zero(&n); /* No reload, arm or implicit restart. */
  in=Input(130);assert(ACarFusedNavigation_Step(&n,&in));assert(n.state==ACAR_FUSED_STOPPED);Zero(&n);
  for(unsigned reason=0;reason<=ACAR_FUSED_REASON_STALLED;reason++){
    if(reason==ACAR_FUSED_REASON_SUPERVISOR)continue;
    n=SupervisorFault();n.reason=(ACarFusedNavigationReason)reason;
    assert(!ACarFusedNavigation_RequestSupervisorRecovery(&n,110));
    assert(n.state==ACAR_FUSED_FAULT&&n.reason==(ACarFusedNavigationReason)reason);Zero(&n);
  }
  n=SupervisorFault();assert(!ACarFusedNavigation_RequestSupervisorRecovery(&n,141));
  n=SupervisorFault();n.valid=false;assert(!ACarFusedNavigation_RequestSupervisorRecovery(&n,110));
  n=SupervisorFault();n.last_gyro_sample_ms=79;assert(!ACarFusedNavigation_RequestSupervisorRecovery(&n,110));
  for(unsigned failure=0;failure<8;failure++){
    n=SupervisorFault();assert(ACarFusedNavigation_RequestSupervisorRecovery(&n,110));in=Input(120);
    if(failure==0)in.encoders_valid=false;
    if(failure==1)in.gyro_calibrated=false;
    if(failure==2)in.gyro_sample_ms=89;
    if(failure==3)in.supervisor_ok=false;
    if(failure==4)in.gyro_ccw_rad_s=.11f;
    if(failure==5)for(unsigned w=0;w<4;w++)in.raw_delta[w]=(int16_t)(5*n.config.encoder_sign[w]);
    if(failure==6)in.dt_s=.04f;
    if(failure==7)in.now_ms=in.gyro_sample_ms=220; /* No timely follow-up sample. */
    (void)ACarFusedNavigation_Step(&n,&in);
    assert(!n.supervisor_recovery_pending&&n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_SUPERVISOR);Zero(&n);
    in=Input(in.now_ms+10);assert(ACarFusedNavigation_Step(&n,&in));
    assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_SUPERVISOR);Zero(&n); /* No delayed retry. */
  }
  n=SupervisorFault();assert(ACarFusedNavigation_RequestSupervisorRecovery(&n,110));
  ACarFusedNavigation_Stop(&n,ACAR_FUSED_REASON_REQUESTED);
  in=Input(120);assert(ACarFusedNavigation_Step(&n,&in));
  assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_SUPERVISOR);Zero(&n);
}
static void SyntheticRoundTrip(const PurePursuitPoint *points,unsigned count,double heading,const char *label,
    bool direct,const PurePursuitConfig *direct_config)
{
  ACarFusedNavigation n=Ready(100);assert(ACarFusedNavigation_ResetPose(&n,points[0].x_m,points[0].y_m,heading));
  ACarFusedNavigationInput in=Input(110);assert(ACarFusedNavigation_Step(&n,&in));
  const double final_heading=direct?.25:heading;
  if(direct){
    PurePursuitConfig c=direct_config?*direct_config:PurePursuitConfig_Default();
    c.coordinate_limit_m=100;c.path_length_limit_m=100;
    assert(ACarFusedNavigation_LoadHomeReturn(&n,&c,points[0],points[1],(float)final_heading));
  }
  else Load(&n,points,count,(float)heading);
  assert(ACarFusedNavigation_StartPath(&n,110));
  double rpm[4]={0},residual[4]={0},true_x=n.x_m,true_y=n.y_m,true_yaw=heading;
  bool phases[8]={0};unsigned step;float peak_speed=0;
  const unsigned max_steps=direct?n.mission.run_limit_ms/10:18000;
  for(step=1;step<max_steps;step++){
    uint32_t now=110+10*step;
    if(step%10==0)assert(ACarFusedNavigation_Heartbeat(&n,now));
    in=Input(now);double wheel[4];
    for(unsigned w=0;w<4;w++){
      assert(isfinite(n.target_rpm[w])&&fabsf(n.target_rpm[w])<=n.mission.pursuit_config.max_wheel_rpm+.00001f);
      const double efficiency=w==0||w==2?.95:1;
      rpm[w]+=(n.target_rpm[w]*efficiency-rpm[w])*(.01/.12);
      wheel[w]=rpm[w]*(.01/60)*pi*.068;
      residual[w]+=wheel[w]/(pi*.068)*n.config.counts_per_rev[w];
      int counts=(int)lround(residual[w]);residual[w]-=counts;
      in.raw_delta[w]=(int16_t)(counts*n.config.encoder_sign[w]);
    }
    double left=(wheel[0]+wheel[2])*.5,right=(wheel[1]+wheel[3])*.5;
    double ds=(left+right)*.5,turn=(right-left)/.2;
    true_x+=ds*cos(true_yaw+turn*.5);true_y+=ds*sin(true_yaw+turn*.5);true_yaw=remainder(true_yaw+turn,2*pi);
    in.gyro_ccw_rad_s=(float)(turn/.01);assert(ACarFusedNavigation_Step(&n,&in));
    assert(fabsf(n.command_speed_mps)<=n.mission.pursuit_config.cruise_speed_mps+.000001f);
    assert(fabsf(n.command_turn_rad_s)<=n.mission.pursuit_config.max_turn_rad_s+.000001f);
    peak_speed=fmaxf(peak_speed,fabsf(n.command_speed_mps));
    phases[n.mission.phase]=true;
    if(direct&&n.mission.total_length_m>=50&&step==18000)
      assert(n.state==ACAR_FUSED_RUNNING&&n.mission.run_limit_ms>180000&&n.progress_m>10);
    if(n.state==ACAR_FUSED_COMPLETE||n.state==ACAR_FUSED_FAULT)break;
  }
  if(n.state!=ACAR_FUSED_COMPLETE)printf("fused path failed state%d reason%d mission%d/%d at%.3f %.3f %.2fdeg step%u\n",n.state,n.reason,n.mission.phase,n.mission.reason,n.x_m,n.y_m,n.yaw_rad*180/pi,step);
  assert(n.state==ACAR_FUSED_COMPLETE&&n.mission.phase==PATH_MISSION_COMPLETE);Zero(&n);
  if(direct_config){assert(n.mission.pursuit_config.cruise_speed_mps==ACAR_XBOX_CRUISE_SPEED_MPS&&peak_speed>.24f);}
  const PurePursuitPoint home=points[direct?1:0];
  assert((direct||phases[PATH_MISSION_OUTBOUND])&&phases[PATH_MISSION_FINAL_ALIGN]);
  assert(phases[PATH_MISSION_RETURN]==(direct||n.mission.return_required));
  assert(hypot(n.x_m-home.x_m,n.y_m-home.y_m)<=.03);
  assert(fabs(remainder(n.yaw_rad-final_heading,2*pi))<=pi/180);
  assert(hypot(n.x_m-true_x,n.y_m-true_y)<.003);
  float progress=n.progress_m,remaining=n.remaining_m;
  assert(!ACarFusedNavigation_StartPath(&n,n.last_update_ms));
  for(unsigned i=0;i<20;i++){
    in=Input(n.last_update_ms+10);assert(ACarFusedNavigation_Step(&n,&in));
    assert(n.state==ACAR_FUSED_COMPLETE&&n.progress_m==progress&&n.remaining_m==remaining);Zero(&n);
  }
  printf("fused path synthetic %s: home%.3fm, heading%.3fdeg, %.2fs; not physical validation\n",label,
    hypot(n.x_m-home.x_m,n.y_m-home.y_m),fabs(remainder(n.yaw_rad-final_heading,2*pi))*180/pi,step*.01);
}
static ACarFusedNavigation StartedCircuit(const PurePursuitPoint *points,unsigned count)
{
  ACarFusedNavigation n=Ready(100);
  assert(ACarFusedNavigation_ResetPose(&n,points[count-1].x_m,points[count-1].y_m,.4));
  ACarFusedNavigationInput in=Input(110);assert(ACarFusedNavigation_Step(&n,&in));
  PurePursuitConfig c=ACarXboxCircuitConfig();
  const double x=n.x_m,y=n.y_m,yaw=n.yaw_rad;
  assert(ACarFusedNavigation_LoadClosedCircuit(&n,&c,points,count,.2f));
  assert(ACarFusedNavigation_StartPath(&n,110));
  assert(n.x_m==x&&n.y_m==y&&n.yaw_rad==yaw);Zero(&n);return n;
}
static void CircuitFusedGuards(void)
{
  const PurePursuitPoint points[]={{0,0},{.6f,0},{.2f,.4f}};
  for(unsigned failure=0;failure<6;failure++){
    ACarFusedNavigation n=StartedCircuit(points,3);ACarFusedNavigationInput in=Input(120);
    if(failure==0)in.encoders_valid=false;
    if(failure==1)in.gyro_calibrated=false;
    if(failure==2)in.supervisor_ok=false;
    if(failure==3)in.gyro_sample_ms=89;
    if(failure==4)in.now_ms=in.gyro_sample_ms=150;
    if(failure==5)in.raw_delta[0]=INT16_MIN;
    (void)ACarFusedNavigation_Step(&n,&in);assert(n.state==ACAR_FUSED_FAULT);Zero(&n);
    const ACarFusedNavigationReason reason=n.reason;
    in=Input(in.now_ms+10);assert(ACarFusedNavigation_Step(&n,&in));
    assert(n.state==ACAR_FUSED_FAULT&&n.reason==reason&&n.mission.count==3);Zero(&n);
    assert(!ACarFusedNavigation_StartPath(&n,in.now_ms));
  }
  ACarFusedNavigation n=StartedCircuit(points,3);
  for(unsigned i=1;i<=30;i++){ACarFusedNavigationInput in=Input(110+i*10);assert(ACarFusedNavigation_Step(&n,&in));}
  assert(n.state==ACAR_FUSED_FAULT&&n.reason==ACAR_FUSED_REASON_LEASE);Zero(&n);
  n=Ready(100);PurePursuitConfig c=ACarXboxCircuitConfig(),bad=c;bad.track_m=.21f;
  assert(!ACarFusedNavigation_LoadClosedCircuit(&n,&bad,points,3,0));
  assert(ACarFusedNavigation_LoadClosedCircuit(&n,&c,points,3,0));
  assert(!ACarFusedNavigation_StartPath(&n,131)); /* Route loading does not manufacture a fresh pose. */
}
static void SyntheticFusedCircuit(const PurePursuitPoint *points,unsigned count,const char *label)
{
  ACarFusedNavigation n=StartedCircuit(points,count);
  double rpm[4]={0},residual[4]={0},true_x=n.x_m,true_y=n.y_m,true_yaw=n.yaw_rad;
  unsigned visited=0,leg=0,step;bool saw_entry=false,saw_loop=false;
  for(step=1;step<n.mission.run_limit_ms/10;step++){
    const uint32_t now=110+10*step;if(step%10==0)assert(ACarFusedNavigation_Heartbeat(&n,now));
    ACarFusedNavigationInput in=Input(now);double wheel[4];
    for(unsigned w=0;w<4;w++){
      assert(isfinite(n.target_rpm[w])&&fabsf(n.target_rpm[w])<=ACAR_XBOX_MAX_WHEEL_RPM+.00001f);
      const double efficiency=w==0||w==2?.95:1;
      rpm[w]+=(n.target_rpm[w]*efficiency-rpm[w])*(.01/.12);
      wheel[w]=rpm[w]*(.01/60)*pi*.068;
      residual[w]+=wheel[w]/(pi*.068)*n.config.counts_per_rev[w];
      const int counts=(int)lround(residual[w]);residual[w]-=counts;
      in.raw_delta[w]=(int16_t)(counts*n.config.encoder_sign[w]);
    }
    const double left=(wheel[0]+wheel[2])*.5,right=(wheel[1]+wheel[3])*.5;
    const double ds=(left+right)*.5,turn=(right-left)/.2;
    true_x+=ds*cos(true_yaw+turn*.5);true_y+=ds*sin(true_yaw+turn*.5);true_yaw=remainder(true_yaw+turn,2*pi);
    in.gyro_ccw_rad_s=(float)(turn/.01);assert(ACarFusedNavigation_Step(&n,&in));
    if(n.state==ACAR_FUSED_FAULT)printf("fused circuit failure %s reason%d mission%d/%d leg%u pose%.3f %.3f\n",label,n.reason,n.mission.phase,n.mission.reason,n.mission.circuit_leg,n.x_m,n.y_m);
    assert(n.state!=ACAR_FUSED_FAULT);
    assert(n.mission.circuit_leg==leg||n.mission.circuit_leg==leg+1);leg=n.mission.circuit_leg;
    if(n.mission.circuit_visited!=visited){
      assert(n.mission.circuit_visited==visited+1);visited=n.mission.circuit_visited;
      assert(hypot(n.x_m-points[visited-1].x_m,n.y_m-points[visited-1].y_m)<=.03);
    }
    if(n.mission.phase==PATH_MISSION_RETURN){saw_entry=true;assert(leg==0);}
    if(n.mission.phase==PATH_MISSION_OUTBOUND){saw_loop=true;assert(leg>=1);}
    if(n.state==ACAR_FUSED_COMPLETE)break;
  }
  assert(n.state==ACAR_FUSED_COMPLETE&&visited==count&&leg==count&&saw_entry&&saw_loop);Zero(&n);
  assert(hypot(n.x_m-points[0].x_m,n.y_m-points[0].y_m)<=.03);
  assert(fabs(remainder(n.yaw_rad-.2,2*pi))<=pi/180);
  assert(hypot(n.x_m-true_x,n.y_m-true_y)<.005);
  assert(!ACarFusedNavigation_StartPath(&n,n.last_update_ms));
  for(unsigned i=0;i<30;i++){
    ACarFusedNavigationInput in=Input(n.last_update_ms+10);assert(ACarFusedNavigation_Step(&n,&in));
    assert(n.state==ACAR_FUSED_COMPLETE);Zero(&n);
  }
  printf("fused ordered circuit synthetic %s: %u checkpoints, %.2fs; not physical validation\n",label,count,step*.01);
}
int main(void)
{
  ConfigurationAndFreshPose();XboxPolicyIsExplicit();FailStopsAndLease();ExplicitLeaseRecovery();ExplicitSupervisorRecovery();PathUsesItsOwnRuntime();
  CircuitFusedGuards();
  const PurePursuitPoint circuit_triangle[]={{0,0},{.6f,0},{.35f,.45f}};
  SyntheticFusedCircuit(circuit_triangle,3,"triangle from last checkpoint");
  const PurePursuitPoint circuit_closed[]={{0,0},{.6f,.1f},{.4f,.55f},{0,0}};
  SyntheticFusedCircuit(circuit_closed,4,"closed polygon still visits full loop");
  const PurePursuitConfig xbox=ACarXboxHomeConfig(),legacy=PurePursuitConfig_Default();
  assert(PurePursuitConfig_Valid(&xbox)&&xbox.cruise_speed_mps==ACAR_XBOX_CRUISE_SPEED_MPS&&legacy.cruise_speed_mps==.08f);
  assert(xbox.max_wheel_rpm==ACAR_XBOX_MAX_WHEEL_RPM&&legacy.max_wheel_rpm==45&&xbox.max_turn_rad_s==ACAR_XBOX_TURN_RATE_RAD_S&&legacy.max_turn_rad_s==.6f);
  assert(xbox.linear_accel_mps2==legacy.linear_accel_mps2&&xbox.angular_accel_rad_s2==ACAR_XBOX_TURN_ACCEL_RAD_S2&&legacy.angular_accel_rad_s2==1.2f);
  assert(xbox.goal_tolerance_m==legacy.goal_tolerance_m&&xbox.lookahead_m==legacy.lookahead_m);
  SyntheticRoundTrip(line,2,0,"straight",false,NULL);
  PurePursuitPoint arc[9];for(unsigned i=0;i<9;i++){double a=i*pi/16;arc[i]=(PurePursuitPoint){(float)(.6*sin(a)),(float)(.6*(1-cos(a)))};}
  SyntheticRoundTrip(arc,9,0,"curve",false,NULL);
  PurePursuitPoint closed[25];for(unsigned i=0;i<25;i++){double a=i*pi/12;closed[i]=(PurePursuitPoint){(float)(.4*sin(a)),(float)(.4*(1-cos(a)))};}
  SyntheticRoundTrip(closed,25,0,"closed route, one traversal",false,NULL);
  const PurePursuitPoint direct[]={{.6f,.2f},{0,0}};
  SyntheticRoundTrip(direct,2,.6,"Xbox direct last-to-first closure",true,NULL);
  const PurePursuitPoint long_return[]={{50,0},{0,0}};
  SyntheticRoundTrip(long_return,2,pi,"50m Xbox direct return",true,NULL);
  const PurePursuitPoint fast_return[]={{10,0},{0,0}};
  SyntheticRoundTrip(fast_return,2,pi,"10m Xbox return with adaptive 80-percent profile",true,&xbox);
  puts("fused path guards, fresh pose, lease, fault latch, runtime and full mission tests passed");return 0;
}
