#include "../pure_pursuit.h"
#include "../xbox_home_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float pi=3.14159265358979323846f;
static const PurePursuitPoint line[]={{0,0},{1,0}};
static void Zero(const PurePursuit *p)
{
  assert(p->command_speed_mps==0&&p->command_turn_rad_s==0);
  for(unsigned w=0;w<4;w++)assert(p->target_rpm[w]==0);
}
static PurePursuit Ready(const PurePursuitPoint *points,unsigned count)
{
  PurePursuit p;assert(PurePursuit_Load(&p,NULL,points,count));return p;
}
static void Limits(const PurePursuit *p)
{
  assert(p->command_speed_mps>=0&&p->command_speed_mps<=p->config.cruise_speed_mps+.000001f);
  assert(fabsf(p->command_turn_rad_s)<=p->config.max_turn_rad_s+.000001f);
  for(unsigned w=0;w<4;w++)assert(isfinite(p->target_rpm[w])&&p->target_rpm[w]>=0&&p->target_rpm[w]<=p->config.max_wheel_rpm);
  assert(p->target_rpm[0]==p->target_rpm[2]&&p->target_rpm[1]==p->target_rpm[3]);
}
static void ConfigAndPathValidation(void)
{
  const PurePursuitConfig good=PurePursuitConfig_Default();assert(PurePursuitConfig_Valid(&good));
  assert(good.cruise_speed_mps==.08f&&good.lookahead_m==.2f&&good.max_wheel_rpm==45);
  for(unsigned bad=0;bad<13;bad++){
    PurePursuitConfig c=good;
    if(bad==0)c.cruise_speed_mps=NAN;
    if(bad==1)c.cruise_speed_mps=.121f;
    if(bad==2)c.lookahead_m=.09f;
    if(bad==3)c.track_m=0;
    if(bad==4)c.wheel_diameter_m=INFINITY;
    if(bad==5)c.max_wheel_rpm=46;
    if(bad==6)c.max_turn_rad_s=.61f;
    if(bad==7)c.linear_accel_mps2=0;
    if(bad==8)c.angular_accel_rad_s2=0;
    if(bad==9)c.goal_tolerance_m=.001f;
    if(bad==10)c.max_cross_track_m=.31f;
    if(bad==11)c.start_tolerance_m=.151f;
    if(bad==12)c.max_start_heading_rad=pi/2;
    PurePursuit p;assert(!PurePursuit_Load(&p,&c,line,2));assert(p.state==PURE_PURSUIT_FAULT);Zero(&p);
  }
  PurePursuit p;assert(!PurePursuit_Load(NULL,NULL,line,2));
  assert(!PurePursuit_Load(&p,NULL,NULL,2));assert(!PurePursuit_Load(&p,NULL,line,1));
  assert(!PurePursuit_Load(&p,NULL,line,33));
  PurePursuitPoint bad_points[2]={{0,0},{0,0}};
  assert(!PurePursuit_Load(&p,NULL,bad_points,2));
  bad_points[1].x_m=.0008f;assert(!PurePursuit_Load(&p,NULL,bad_points,2));
  bad_points[1].x_m=.059f;assert(!PurePursuit_Load(&p,NULL,bad_points,2));
  bad_points[1].x_m=.06f;assert(PurePursuit_Load(&p,NULL,bad_points,2));
  bad_points[1].x_m=NAN;assert(!PurePursuit_Load(&p,NULL,bad_points,2));
  bad_points[1].x_m=3.001f;assert(!PurePursuit_Load(&p,NULL,bad_points,2));
  bad_points[0]=(PurePursuitPoint){-2,0};bad_points[1]=(PurePursuitPoint){3,0};
  assert(PurePursuit_Load(&p,NULL,bad_points,2)&&p.total_length_m==5);
  bad_points[0].x_m=-2.001f;assert(!PurePursuit_Load(&p,NULL,bad_points,2));
  p=Ready(line,2);
  assert(PurePursuit_Load(&p,&p.config,p.points,p.count)); /* Caller-owned aliases are safe. */
  assert(p.count==2&&p.points[1].x_m==1&&p.state==PURE_PURSUIT_READY);Zero(&p);
  PurePursuitPoint dense[32];for(unsigned i=0;i<32;i++)dense[i]=(PurePursuitPoint){i*.002f,0};
  assert(PurePursuit_Load(&p,NULL,dense,32)&&p.count==32);
  assert(PurePursuit_Start(&p,0,0,0));assert(PurePursuit_Step(&p,.01f,0,0,.01f));
  assert(p.segment>=4&&p.segment<=5&&fabsf(p.progress_m-.01f)<.000001f);
}
static void StartStopAndInvalidInput(void)
{
  PurePursuit p=Ready(line,2);
  assert(!PurePursuit_Start(&p,NAN,0,0)&&p.state==PURE_PURSUIT_READY);
  assert(!PurePursuit_Start(&p,.151f,0,0));
  assert(!PurePursuit_Start(&p,0,0,pi/2)&&p.reason==PURE_PURSUIT_REASON_ALIGNMENT);
  assert(PurePursuit_Start(&p,0,0,0));assert(!PurePursuit_Start(&p,0,0,0));
  assert(PurePursuit_Step(&p,0,0,0,.01f));assert(p.command_speed_mps>0);
  PurePursuit_Stop(&p);assert(p.state==PURE_PURSUIT_STOPPED);Zero(&p);
  assert(!PurePursuit_Step(&p,0,0,0,.01f));assert(PurePursuit_Start(&p,0,0,0));
  assert(!PurePursuit_Step(&p,0,0,0,.031f));assert(p.state==PURE_PURSUIT_FAULT);Zero(&p);
  PurePursuit_Stop(&p);assert(p.state==PURE_PURSUIT_FAULT&&p.reason==PURE_PURSUIT_REASON_TIMING);
  assert(!PurePursuit_Start(&p,0,0,0));
  for(unsigned failure=0;failure<5;failure++){
    p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
    float x=0,y=0,yaw=0,dt=.01f;
    if(failure==0)x=NAN;if(failure==1)y=INFINITY;if(failure==2)yaw=4;
    if(failure==3)dt=0;if(failure==4)dt=NAN;
    assert(!PurePursuit_Step(&p,x,y,yaw,dt));Zero(&p);
  }
  p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
  assert(!PurePursuit_Step(&p,0,.16f,0,.01f)&&p.reason==PURE_PURSUIT_REASON_DEVIATION);Zero(&p);
  p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
  assert(!PurePursuit_Step(&p,0,0,pi,.01f)&&p.reason==PURE_PURSUIT_REASON_ALIGNMENT);Zero(&p);
}
static void GeometrySignAndAcceleration(void)
{
  PurePursuit p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
  assert(PurePursuit_Step(&p,0,.1f,0,.01f));
  assert(p.cross_track_m>0&&p.curvature<0&&p.command_turn_rad_s<0);
  assert(p.target_rpm[0]>p.target_rpm[1]);
  assert(fabsf(hypotf(p.target_x_m,p.target_y_m-.1f)-.2f)<.00001f);
  const PurePursuitPoint rotated[]={{0,0},{0,1}};p=Ready(rotated,2);
  assert(PurePursuit_Start(&p,0,0,pi/2));assert(PurePursuit_Step(&p,-.05f,0,pi/2,.01f));
  assert(p.curvature<0&&p.cross_track_m>0);
  p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
  for(unsigned tick=0;tick<150;tick++){
    const float v=p.command_speed_mps,w=p.command_turn_rad_s;
    const float lateral=tick%40<20?.12f:-.12f;
    assert(PurePursuit_Step(&p,tick*.003f,lateral,0,.01f));Limits(&p);
    assert(fabsf(p.command_speed_mps-v)<=p.config.linear_accel_mps2*.01f+.000001f);
    assert(fabsf(p.command_turn_rad_s-w)<=p.config.angular_accel_rad_s2*.01f+.000001f);
  }
  PurePursuitConfig limited=PurePursuitConfig_Default();limited.max_wheel_rpm=5;
  assert(PurePursuit_Load(&p,&limited,line,2));assert(PurePursuit_Start(&p,0,0,0));
  for(unsigned i=0;i<100;i++){assert(PurePursuit_Step(&p,0,.12f,0,.01f));Limits(&p);}
}
static void FinishAndPathOrder(void)
{
  PurePursuit p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
  assert(PurePursuit_Step(&p,.99f,.1f,0,.01f));assert(p.state==PURE_PURSUIT_RUNNING);
  assert(!PurePursuit_Step(&p,1.01f,.1f,0,.01f));assert(p.reason==PURE_PURSUIT_REASON_OVERSHOOT);Zero(&p);
  p=Ready(line,2);assert(PurePursuit_Start(&p,0,0,0));
  assert(PurePursuit_Step(&p,.975f,0,0,.01f));assert(p.state==PURE_PURSUIT_COMPLETE);Zero(&p);
  const PurePursuitPoint loop[]={{0,0},{.8f,0},{.8f,.6f},{0,.6f},{0,.001f}};
  p=Ready(loop,5);assert(PurePursuit_Start(&p,0,0,0));
  assert(PurePursuit_Step(&p,0,0,0,.01f));assert(p.state==PURE_PURSUIT_RUNNING&&p.segment==0&&p.progress_m==0);
  assert(p.goal_distance_m<.03f&&p.remaining_m>2);
  const PurePursuitPoint crossing[]={{0,0},{1,0},{.5f,.5f},{.5f,-.5f},{1.2f,-.5f}};
  p=Ready(crossing,5);assert(PurePursuit_Start(&p,0,0,0));
  assert(PurePursuit_Step(&p,.5f,0,0,.01f));assert(p.segment==0&&fabsf(p.progress_m-.5f)<.000001f);
  assert(p.target_x_m>.5f&&fabsf(p.target_y_m)<.000001f);
  const float progress=p.progress_m;assert(PurePursuit_Step(&p,.49f,0,0,.01f));assert(p.progress_m==progress);
  const PurePursuitPoint hairpin[]={{0,0},{.2f,0},{0,0}};
  p=Ready(hairpin,3);assert(PurePursuit_Start(&p,0,0,0));
  assert(!PurePursuit_Step(&p,.19f,0,0,.01f));assert(p.reason==PURE_PURSUIT_REASON_ALIGNMENT);Zero(&p);
}
static void Synthetic(const PurePursuitPoint *points,unsigned count,const char *label)
{
  PurePursuit p=Ready(points,count);float x=points[0].x_m,y=points[0].y_m,yaw=0;
  assert(PurePursuit_Start(&p,x,y,yaw));float left=0,right=0;unsigned steps=0;
  for(;steps<8000&&p.state==PURE_PURSUIT_RUNNING;steps++){
    const float old_progress=p.progress_m;
    assert(PurePursuit_Step(&p,x,y,yaw,.01f));Limits(&p);assert(p.progress_m>=old_progress);
    if(p.state==PURE_PURSUIT_COMPLETE)break;
    const float metres_per_rpm=pi*p.config.wheel_diameter_m/60;
    left+=(p.target_rpm[0]*metres_per_rpm*.95f-left)*(.01f/.12f);
    right+=(p.target_rpm[1]*metres_per_rpm-right)*(.01f/.12f);
    const float velocity=(left+right)*.5f,rate=(right-left)/p.config.track_m;
    x+=velocity*cosf(yaw+rate*.005f)*.01f;y+=velocity*sinf(yaw+rate*.005f)*.01f;
    yaw=remainderf(yaw+rate*.01f,2*pi);
  }
  assert(p.state==PURE_PURSUIT_COMPLETE);Zero(&p);
  const float error=hypotf(x-points[count-1].x_m,y-points[count-1].y_m);
  assert(error<=p.config.goal_tolerance_m+.000001f);
  printf("pure pursuit synthetic %s: final(%.3f,%.3f)m error%.3fm time%.2fs; not physical validation\n",label,x,y,error,steps*.01);
}
static void LongSegmentPrecisionAndBounds(void)
{
  PurePursuit p;PurePursuitConfig c=PurePursuitConfig_Default();
  const PurePursuitPoint points[]={{0,0},{100,0}};
  assert(!PurePursuit_Load(&p,&c,points,2)); /* Legacy geometry remains bounded. */
  c.coordinate_limit_m=100;c.path_length_limit_m=100;
  assert(PurePursuit_Load(&p,&c,points,2)&&PurePursuit_Start(&p,0,0,0));
  for(unsigned i=0;i<1000;i++){
    const float x=i*.1f;
    assert(PurePursuit_Step(&p,x,.1f,0,.01f));Limits(&p);
    if(x<99.8f)assert(fabsf(hypotf(p.target_x_m-x,p.target_y_m-.1f)-.2f)<.00002f);
    assert(p.command_turn_rad_s<=0&&p.progress_m>=x-.00001f);
  }
  PurePursuitPoint boundary[]={{100,0},{99,0}};
  assert(PurePursuit_Load(&p,&c,boundary,2)&&PurePursuit_Start(&p,100,0,pi));
  assert(!PurePursuit_Step(&p,100.501f,0,pi,.01f)&&p.reason==PURE_PURSUIT_REASON_POSE);Zero(&p);
  boundary[0].x_m=100.001f;assert(!PurePursuit_Load(&p,&c,boundary,2));
  c.coordinate_limit_m=100.001f;assert(!PurePursuitConfig_Valid(&c));
  c.coordinate_limit_m=100;c.path_length_limit_m=200.001f;assert(!PurePursuitConfig_Valid(&c));
  c.path_length_limit_m=NAN;assert(!PurePursuitConfig_Valid(&c));
}
static void XboxFastPolicy(void)
{
  const PurePursuitConfig legacy=PurePursuitConfig_Default();PurePursuitConfig fast=ACarXboxHomeConfig();
  assert(legacy.limit_policy==PURE_PURSUIT_POLICY_LEGACY&&legacy.cruise_speed_mps==.08f&&legacy.max_wheel_rpm==45);
  assert(!legacy.adaptive_speed&&legacy.lookahead_time_s==0&&legacy.max_lookahead_m==0&&
    legacy.approach_distance_m==0&&legacy.approach_speed_mps==0&&legacy.brake_margin_m==0);
  assert(fast.limit_policy==PURE_PURSUIT_POLICY_XBOX_FAST&&fast.adaptive_speed&&
    fast.cruise_speed_mps==ACAR_XBOX_CRUISE_SPEED_MPS&&fast.max_wheel_rpm==264);
  assert(fast.cruise_speed_mps>.93f&&fast.cruise_speed_mps<.95f);
  assert(PurePursuitConfig_Valid(&fast));
  PurePursuitConfig bad=fast;bad.limit_policy=PURE_PURSUIT_POLICY_LEGACY;assert(!PurePursuitConfig_Valid(&bad));
  bad=legacy;bad.max_wheel_rpm=46;assert(!PurePursuitConfig_Valid(&bad));
  bad=legacy;bad.cruise_speed_mps=.121f;assert(!PurePursuitConfig_Valid(&bad));
  bad=fast;bad.cruise_speed_mps=ACAR_XBOX_CRUISE_SPEED_MPS+.0001f;assert(!PurePursuitConfig_Valid(&bad));
  bad=fast;bad.max_wheel_rpm=264.001f;assert(!PurePursuitConfig_Valid(&bad));
  bad=fast;bad.limit_policy=(PurePursuitLimitPolicy)2;assert(!PurePursuitConfig_Valid(&bad));
  for(unsigned invalid=0;invalid<8;invalid++){
    bad=fast;
    if(invalid==0)bad.lookahead_time_s=NAN;
    if(invalid==1)bad.max_lookahead_m=INFINITY;
    if(invalid==2)bad.max_lookahead_m=.19f;
    if(invalid==3)bad.approach_distance_m=.19f;
    if(invalid==4)bad.approach_speed_mps=.2501f;
    if(invalid==5)bad.brake_margin_m=0;
    if(invalid==6)bad.adaptive_speed=false;
    if(invalid==7)bad.lookahead_time_s=2.001f;
    assert(!PurePursuitConfig_Valid(&bad));
  }
  bad=legacy;bad.lookahead_time_s=NAN;assert(!PurePursuitConfig_Valid(&bad));
  bad=fast;bad.adaptive_speed=false;bad.lookahead_time_s=bad.max_lookahead_m=0;
  bad.approach_distance_m=bad.approach_speed_mps=bad.brake_margin_m=0;
  bad.cruise_speed_mps=.25f;assert(PurePursuitConfig_Valid(&bad));
  assert(fast.max_turn_rad_s==.3f&&fast.linear_accel_mps2==legacy.linear_accel_mps2);
  assert(fast.angular_accel_rad_s2==.6f&&fast.goal_tolerance_m==legacy.goal_tolerance_m);
}
static void XboxLongAndShortBraking(void)
{
  const PurePursuitConfig c=ACarXboxHomeConfig();
  const float lengths[]={10,.3f};
  for(unsigned route=0;route<2;route++){
    const PurePursuitPoint points[]={{0,0},{lengths[route],0}};PurePursuit p;
    assert(PurePursuit_Load(&p,&c,points,2)&&PurePursuit_Start(&p,0,0,0));
    float x=0,peak_rpm=0,largest_lookahead=0,braking_remaining=0;
    for(unsigned tick=0;tick<6000&&p.state==PURE_PURSUIT_RUNNING;tick++){
      const float previous=p.command_speed_mps;
      assert(PurePursuit_Step(&p,x,0,0,.01f));Limits(&p);
      if(p.state==PURE_PURSUIT_COMPLETE)break;
      if(fabsf(p.command_speed_mps-previous)>c.linear_accel_mps2*.01f+.00002f)
        fprintf(stderr,"Xbox slew: route=%u remaining=%g previous=%g command=%g\n",route,
          (double)p.remaining_m,(double)previous,(double)p.command_speed_mps);
      assert(fabsf(p.command_speed_mps-previous)<=c.linear_accel_mps2*.01f+.00002f);
      const float lookahead=hypotf(p.target_x_m-x,p.target_y_m);
      largest_lookahead=fmaxf(largest_lookahead,lookahead);
      assert(lookahead<=c.max_lookahead_m+.00001f);
      peak_rpm=fmaxf(peak_rpm,p.target_rpm[0]);
      if(previous>.9f&&p.command_speed_mps<previous-.00001f&&braking_remaining==0)
        braking_remaining=p.remaining_m;
      if(p.remaining_m<=.4f){
        assert(p.command_speed_mps<=.250001f);
        assert(lookahead<=.200001f);
      }
      if(p.remaining_m<.06f)assert(p.command_speed_mps<=.020001f);
      x+=p.command_speed_mps*.01f;
    }
    assert(p.state==PURE_PURSUIT_COMPLETE&&fabsf(x-lengths[route])<=c.goal_tolerance_m);Zero(&p);
    if(route==0){
      assert(peak_rpm>250&&peak_rpm<=264);
      assert(largest_lookahead>.79f);
      assert(braking_remaining>2&&braking_remaining<2.5f);
    }else{
      assert(peak_rpm<.25f*60/(pi*c.wheel_diameter_m));
      assert(largest_lookahead<=.200001f);
    }
  }
}
static void XboxCornerAndHeadingLimits(void)
{
  const PurePursuitConfig c=ACarXboxCircuitConfig();
  /* Total remaining distance must not hide the end of the current leg. */
  const PurePursuitPoint corner[]={{0,0},{5,0},{5,5}};PurePursuit p;
  assert(PurePursuit_Load(&p,&c,corner,3)&&PurePursuit_Start(&p,0,0,0));
  float x=0;bool slowed=false;
  for(unsigned tick=0;tick<2500&&x<4.7f;tick++){
    assert(PurePursuit_Step(&p,x,0,0,.01f));Limits(&p);
    if(x>=4.6f){assert(p.remaining_m>5);assert(p.command_speed_mps<=.250001f);slowed=true;}
    x+=p.command_speed_mps*.01f;
  }
  assert(slowed);
  const PurePursuitPoint long_line[]={{0,0},{10,0}};
  assert(PurePursuit_Load(&p,&c,long_line,2)&&PurePursuit_Start(&p,0,0,0));
  for(unsigned tick=0;tick<500;tick++)assert(PurePursuit_Step(&p,1,0,0,.01f));
  assert(p.command_speed_mps>.93f);
  /* An unexpected large heading correction cannot retain a fast reference
   * while angular acceleration waits to catch up. Feedback guards remain the
   * caller's responsibility; this tests the commanded geometric envelope. */
  assert(PurePursuit_Step(&p,1,0,.4f,.01f));Limits(&p);
  assert(p.command_speed_mps<=.250001f);
  assert(hypotf(p.target_x_m-1,p.target_y_m)<=.200001f);
  assert(p.command_speed_mps*p.command_speed_mps*fabsf(p.curvature)<=.150001f);
}
int main(void)
{
  ConfigAndPathValidation();StartStopAndInvalidInput();GeometrySignAndAcceleration();FinishAndPathOrder();LongSegmentPrecisionAndBounds();XboxFastPolicy();
  XboxLongAndShortBraking();XboxCornerAndHeadingLimits();
  Synthetic(line,2,"straight");
  PurePursuitPoint arc[9];for(unsigned i=0;i<9;i++){float a=i*pi/16;arc[i]=(PurePursuitPoint){.6f*sinf(a),.6f*(1-cosf(a))};}
  Synthetic(arc,9,"quarter circle");
  const PurePursuitPoint s_curve[]={{0,0},{.4f,.1f},{.8f,-.1f},{1.2f,0}};
  Synthetic(s_curve,4,"S curve");
  puts("pure pursuit bounds, sign, ordered progress, arrival and synthetic tests passed");return 0;
}
