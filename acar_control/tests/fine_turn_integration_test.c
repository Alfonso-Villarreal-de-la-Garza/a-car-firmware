/* Synthetic integration only: stiction/inertia below are assumptions, not
 * identified motor parameters. No hardware, electrical or physical claim. */
#include "../fused_navigation.h"
#include "../autonomy_motor.h"
#include "../xbox_home_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double pi=3.14159265358979323846;
static const PurePursuitPoint route[]={{0,0},{.720f,-.112f},{.804f,.432f},{.350f,.540f}};
static const float observed_duty[]={.107f,.091f,.116f,.134f};
typedef struct {
  ACarFusedNavigation nav;
  MotorSupervisor motor;
  MotorSupervisorConfig config;
  double x,y,yaw,residual[4];
  float rpm[4];
  float running_bias;
  uint32_t now;
  bool seeded,entry_seen,ordered_seen,quantized_pid;
  unsigned sleeps,visits;
  float peak_duty,peak_reference,acquired_error_deg;
} Simulation;
static Simulation *current;
static void Sleep(void){assert(current&&current->motor.enabled);current->sleeps++;}
static void OutputsZero(const Simulation *s){
  assert(!s->motor.enabled);
  for(unsigned w=0;w<4;w++)assert(s->motor.duty[w]==0&&s->nav.target_rpm[w]==0);
}
static MotorSupervisorConfig MotorConfig(bool recovery){
  MotorSupervisorConfig c={.ramp_rpm_per_second=200,
    .response={.enabled=true,.min_target_rpm=8,.min_ramped_rpm=5,.min_duty=.08f,
      .min_revolutions=.02f,.window_ms=1000}};
  for(unsigned w=0;w<4;w++){
    c.forward_phase[w]=w==0||w==2;
    c.speed[w]=(SpeedControllerConfig){.kp=.002f,.ki=.003f,.kd=0,
      .feedforward_gain=.003f,.static_feedforward=.14f,.output_limit=.45f,
      .derivative_filter_seconds=.03f};
    if(recovery){c.speed[w].integral_recovery_max_target_rpm=5;
      c.speed[w].integral_recovery_quiet_rpm=.1f;c.speed[w].integral_recovery_seconds=.2f;}
  }
  return c;
}
static void StopMotor(Simulation *s){
  if(s->motor.status!=MOTOR_FAULT)MotorSupervisor_Stop(&s->motor);
}
static void Plant(Simulation *s){
  for(unsigned w=0;w<4;w++){
    /* Assumed static breakaway14.2%, running offset14%, gain300RPM/duty,
     * first-order inertia120ms. PID measurement is ideal model RPM; only
     * fused odometry encoders are quantized. Supply/current are not modeled. */
    const float duty=s->motor.enabled?s->motor.duty[w]:0;
    float magnitude=300*fmaxf(0,duty-s->running_bias);
    if(fabsf(s->rpm[w])<.02f&&duty<.142f)magnitude=0;
    const float demand=magnitude*(s->motor.direction[w]<0?-1:1);
    s->rpm[w]+=(demand-s->rpm[w])*(.01f/.12f);
  }
  const double scale=pi*.068/60;
  const double left=(s->rpm[0]+s->rpm[2])*.5*scale,right=(s->rpm[1]+s->rpm[3])*.5*scale;
  const double speed=(left+right)*.5,rate=(right-left)/.2;
  s->x+=speed*cos(s->yaw+rate*.005)*.01;s->y+=speed*sin(s->yaw+rate*.005)*.01;
  s->yaw=remainder(s->yaw+rate*.01,2*pi);
}
static void Tick(Simulation *s,bool heartbeat,bool sensor_valid,uint8_t drivers){
  s->now+=10;Plant(s);current=s;
  bool valid[4]={true,true,true,true};
  ACarFusedNavigationInput in={.now_ms=s->now,.gyro_sample_ms=s->now,.dt_s=.01f,
    .encoders_valid=true,.gyro_valid=sensor_valid,.gyro_calibrated=sensor_valid};
  const double scale=pi*.068/60;
  in.gyro_ccw_rad_s=(float)(((s->rpm[1]+s->rpm[3])-(s->rpm[0]+s->rpm[2]))*.5*scale/.2);
  float measured_rpm[4];
  for(unsigned w=0;w<4;w++){
    s->residual[w]+=s->rpm[w]*.01/60*1132.1;
    int counts=(int)trunc(s->residual[w]);s->residual[w]-=counts;
    in.raw_delta[w]=(int16_t)(counts*s->nav.config.encoder_sign[w]);
    measured_rpm[w]=s->quantized_pid?(float)(counts*60/(1132.1*.01)):s->rpm[w];
  }
  MotorSupervisor_Update(&s->motor,measured_rpm,valid,drivers,s->now,.01f);
  in.supervisor_ok=s->motor.faults==0;
  in.actuator_ready=s->motor.enabled&&s->now-s->motor.armed_ms>=2;
  if(heartbeat&&s->nav.state==ACAR_FUSED_RUNNING)assert(ACarFusedNavigation_Heartbeat(&s->nav,s->now));
  (void)ACarFusedNavigation_Step(&s->nav,&in);
  if(s->nav.state==ACAR_FUSED_RUNNING){
    if(!AutonomyMotor_ApplyXboxHome(&s->motor,&s->config,s->nav.target_rpm,s->now,Sleep))
      ACarFusedNavigation_Stop(&s->nav,ACAR_FUSED_REASON_SUPERVISOR);
    if(s->motor.enabled&&!s->seeded){
      /* The wire does not expose integral state. Seed its effective value
       * from the final observed0.847RPM/0RPM duty samples, once at firstArm. */
      for(unsigned w=0;w<4;w++)s->motor.controller[w].integral=observed_duty[w]-(.14f+(.003f+.002f)*.847f);
      s->seeded=true;
    }
  }
  if(s->nav.state!=ACAR_FUSED_RUNNING)StopMotor(s);
  if(s->nav.mission.phase==PATH_MISSION_RETURN&&!s->entry_seen){
    s->entry_seen=true;s->acquired_error_deg=fabsf(s->nav.mission.heading_error_rad)*180/(float)pi;
  }
  if(s->nav.mission.phase==PATH_MISSION_OUTBOUND)s->ordered_seen=true;
  s->visits=s->nav.mission.circuit_visited;
  for(unsigned w=0;w<4;w++){
    assert(isfinite(s->motor.duty[w])&&s->motor.duty[w]>=0&&s->motor.duty[w]<=.450001f);
    assert(isfinite(s->nav.target_rpm[w])&&fabsf(s->nav.target_rpm[w])<=90.00001f);
    s->peak_duty=fmaxf(s->peak_duty,s->motor.duty[w]);
    s->peak_reference=fmaxf(s->peak_reference,fabsf(s->nav.target_rpm[w]));
  }
}
static Simulation ReadyWithBias(bool recovery,float bias){
  Simulation s={0};s.x=.350;s.y=.540;s.yaw=-124.105*pi/180;s.config=MotorConfig(recovery);s.running_bias=bias;
  assert(ACarFusedNavigation_Init(&s.nav,NULL));MotorSupervisor_Init(&s.motor);
  assert(ACarFusedNavigation_ResetPose(&s.nav,s.x,s.y,s.yaw));
  for(unsigned i=0;i<60;i++)Tick(&s,true,true,0);
  /* Retain the previous low-speed policy as an independent regression fixture.
   * The speed80 suite exercises the newly selected production Xbox policy. */
  PurePursuitConfig config=PurePursuitConfig_Default();
  config.limit_policy=PURE_PURSUIT_POLICY_XBOX_FAST;
  config.cruise_speed_mps=.25f;config.max_wheel_rpm=90;
  config.coordinate_limit_m=AC_ROUTE_MAX_COORD_MM/1000.0f;
  config.path_length_limit_m=AC_ROUTE_MAX_TAUGHT_LENGTH_MM/1000.0f;
  assert(ACarFusedNavigation_LoadClosedCircuit(&s.nav,&config,route,4,.006f*(float)pi/180));
  assert(ACarFusedNavigation_StartPath(&s.nav,s.now));
  return s;
}
static Simulation Ready(bool recovery){return ReadyWithBias(recovery,.14f);}
static void QuietWindowAndDuty(void){
  SpeedControllerConfig c=MotorConfig(true).speed[0];SpeedControllerState state={.integral=-.04f};
  float output=0;unsigned recovery_sample=0;
  for(unsigned sample=1;sample<=203;sample++){
    assert(SpeedController_Step(&c,&state,.847f,0,.001f,&output));
    if(state.integral>=0&&!recovery_sample)recovery_sample=sample;
    if(sample<201)assert(state.integral<0);
    assert(output>=0&&output<=.45f);
  }
  assert(recovery_sample>=201&&recovery_sample<=202);
  assert(output>.144f&&output<.145f);
  printf("fine-turn quiet window: recovery sample%u at1ms, duty%.6f; synthetic input only\n",recovery_sample,output);
}
static void StictionComparison(void){
  Simulation old=Ready(false);
  for(unsigned i=0;i<3000&&old.nav.state==ACAR_FUSED_RUNNING;i++)Tick(&old,true,true,0);
  assert(old.seeded&&old.nav.state==ACAR_FUSED_FAULT&&old.nav.reason==ACAR_FUSED_REASON_STALLED);
  assert(!old.entry_seen&&!old.ordered_seen&&old.visits==0);OutputsZero(&old);
  Simulation fixed=Ready(true);
  unsigned steps=0;
  while(steps++<25000&&fixed.nav.state==ACAR_FUSED_RUNNING)Tick(&fixed,true,true,0);
  if(fixed.nav.state!=ACAR_FUSED_COMPLETE)printf("synthetic fixed failure: state%d reason%d phase%d leg%u visits%u xy%.4f %.4f yaw%.3f\n",fixed.nav.state,fixed.nav.reason,fixed.nav.mission.phase,fixed.nav.mission.circuit_leg,fixed.visits,fixed.nav.x_m,fixed.nav.y_m,fixed.nav.yaw_rad*180/pi);
  assert(fixed.seeded&&fixed.entry_seen&&fixed.ordered_seen&&fixed.visits==4);
  assert(fixed.nav.state==ACAR_FUSED_COMPLETE&&fixed.nav.mission.phase==PATH_MISSION_COMPLETE);
  assert(fixed.acquired_error_deg<=.5001f);
  assert(hypot(fixed.nav.x_m,fixed.nav.y_m)<=.03);
  assert(fabs(remainder(fixed.nav.yaw_rad-.006*pi/180,2*pi))<=pi/180);
  OutputsZero(&fixed);
  printf("fine-turn full pipeline synthetic: baselineSTALL; recoveryCOMPLETE after%.2fs, visits4, modelXYerror%.5fm modelheading%.4fdeg cap%.4f; not physical validation\n",steps*.01,hypot(fixed.nav.x_m,fixed.nav.y_m),remainder(fixed.nav.yaw_rad-.006*pi/180,2*pi)*180/pi,fixed.peak_duty);
}
static void StopsSensorsAndLease(void){
  Simulation stop=Ready(true);for(unsigned i=0;i<120;i++)Tick(&stop,true,true,0);
  ACarFusedNavigation_Stop(&stop.nav,ACAR_FUSED_REASON_REQUESTED);StopMotor(&stop);OutputsZero(&stop);
  assert(!ACarFusedNavigation_Heartbeat(&stop.nav,stop.now));
  Simulation lease=Ready(true);for(unsigned i=0;i<40&&lease.nav.state==ACAR_FUSED_RUNNING;i++)Tick(&lease,false,true,0);
  assert(lease.nav.state==ACAR_FUSED_FAULT&&lease.nav.reason==ACAR_FUSED_REASON_LEASE);OutputsZero(&lease);
  Simulation sensor=Ready(true);Tick(&sensor,true,false,0);
  assert(sensor.nav.state==ACAR_FUSED_FAULT&&sensor.nav.reason==ACAR_FUSED_REASON_IMU);OutputsZero(&sensor);
  Simulation driver=Ready(true);Tick(&driver,true,true,1);
  assert(driver.nav.state==ACAR_FUSED_FAULT&&driver.nav.reason==ACAR_FUSED_REASON_SUPERVISOR);
  assert(driver.motor.faults&MOTOR_FAULT_DRIVER);OutputsZero(&driver);
}
static void FrictionSensitivity(void){
  /* Keep the static threshold/inertia/gain/geometry/gains fixed. These
   * alternative running losses intentionally are not tuned for success. */
  const float biases[]={.08f,.04f};
  for(unsigned case_index=0;case_index<2;case_index++){
    Simulation s=ReadyWithBias(true,biases[case_index]);unsigned steps=0;
    while(steps++<25000&&s.nav.state==ACAR_FUSED_RUNNING)Tick(&s,true,true,0);
    assert(s.nav.state==ACAR_FUSED_COMPLETE&&s.visits==4);
    assert(hypot(s.nav.x_m,s.nav.y_m)<=.03);
    assert(fabs(remainder(s.nav.yaw_rad-.006*pi/180,2*pi))<=pi/180);
    OutputsZero(&s);
    printf("fine-turn sensitivity ASSUMED runningbias%.3f: state%d reason%d phase%d leg%u visits%u time%.2fs peakduty%.4f; not measured and not a robustness guarantee\n",biases[case_index],s.nav.state,s.nav.reason,s.nav.mission.phase,s.nav.mission.circuit_leg,s.visits,steps*.01,s.peak_duty);
  }
  Simulation quantized=Ready(true);quantized.quantized_pid=true;unsigned steps=0;
  while(steps++<25000&&quantized.nav.state==ACAR_FUSED_RUNNING)Tick(&quantized,true,true,0);
  assert(quantized.nav.state==ACAR_FUSED_COMPLETE&&quantized.visits==4);
  assert(hypot(quantized.nav.x_m,quantized.nav.y_m)<=.03);
  assert(fabs(remainder(quantized.nav.yaw_rad-.006*pi/180,2*pi))<=pi/180);
  OutputsZero(&quantized);
  printf("fine-turn quantized PID1count/10ms ASSUMED runningbias.140: state%d reason%d phase%d leg%u visits%u time%.2fs peakduty%.4f; coarse encoder feedback, not measured robustness\n",quantized.nav.state,quantized.nav.reason,quantized.nav.mission.phase,quantized.nav.mission.circuit_leg,quantized.visits,steps*.01,quantized.peak_duty);
}
int main(void){
  QuietWindowAndDuty();StictionComparison();StopsSensorsAndLease();FrictionSensitivity();
  puts("fine-turn integration: existing acquisition/release bands, gains, cap, sensor, lease and fault gates retained; plant assumptions only");
  return 0;
}
