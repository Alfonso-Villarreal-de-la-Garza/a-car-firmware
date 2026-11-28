#include "../fused_navigation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double pi = 3.14159265358979323846;
static ACarFusedNavigationInput Input(uint32_t now)
{
  ACarFusedNavigationInput in = {.now_ms = now, .gyro_sample_ms = now, .dt_s = .01f,
    .encoders_valid = true, .gyro_valid = true, .gyro_calibrated = true, .supervisor_ok = true,
    .actuator_ready = true};
  return in;
}
static ACarFusedNavigation Ready(uint32_t now)
{
  ACarFusedNavigation nav; assert(ACarFusedNavigation_Init(&nav, NULL));
  ACarFusedNavigationInput in = Input(now); assert(ACarFusedNavigation_Step(&nav, &in));
  assert(nav.valid && nav.state == ACAR_FUSED_IDLE); return nav;
}
static void OutputsZero(const ACarFusedNavigation *nav)
{
  for (unsigned i = 0; i < 4; ++i) assert(nav->target_rpm[i] == 0);
  assert(nav->command_speed_mps == 0 && nav->command_turn_rad_s == 0);
}
static void ConfigurationAndStart(void)
{
  ACarFusedNavigation nav; assert(ACarFusedNavigation_Init(&nav, NULL));
  assert(!ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  const ACarFusedNavigationConfig good = ACarFusedNavigation_DefaultConfig();
  assert(fabsf(good.heading_pid.tolerance_rad-(float)(.5*pi/180))<1e-8f);
  assert(fabsf(good.heading_pid.release_tolerance_rad-(float)(pi/180))<1e-8f);
  assert(good.heading_pid.kp==1.5f && good.heading_pid.ki==0 && good.heading_pid.kd==.15f);
  assert(good.heading_kp==1.5f && good.heading_kd==.15f);
  assert(good.lease_ms==300U && good.timeout_ms==20000U && good.stall_ms==1500U);
  ACarFusedNavigationConfig bad = good; bad.fusion_tau_s = NAN; assert(!ACarFusedNavigation_Init(&nav, &bad));
  OutputsZero(&nav); assert(nav.state == ACAR_FUSED_FAULT);
  bad = good; bad.encoder_sign[2] = 0; assert(!ACarFusedNavigation_Init(&nav, &bad));
  bad = good; bad.max_target_rpm = 46; assert(!ACarFusedNavigation_Init(&nav, &bad));
  bad = good; bad.heading_pid.ki = 3.01f; assert(!ACarFusedNavigation_Init(&nav, &bad));
  nav = Ready(100); assert(!ACarFusedNavigation_StartDistance(&nav, 100, 1001));
  assert(!ACarFusedNavigation_StartDistance(&nav, 100, 0)); assert(!ACarFusedNavigation_StartDistance(&nav, 131, 1000));
  assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000)); assert(!ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  ACarFusedNavigation_Stop(&nav, ACAR_FUSED_REASON_REQUESTED); OutputsZero(&nav);
  assert(nav.state == ACAR_FUSED_STOPPED);
  assert(ACarFusedNavigation_ResetPose(&nav, 2, -1, .4));
  assert(nav.x_m == 2 && nav.y_m == -1 && fabs(nav.yaw_rad - .4) < 1e-12);
  assert(!nav.valid && !ACarFusedNavigation_StartDistance(&nav, 100, 1000));
}

static void OneMetrePlant(void)
{
  /* Pure plant simulation, not a physical distance/accuracy validation. The
   * left motor's response is 8% weaker and both motors have a 120-ms lag. */
  ACarFusedNavigation nav = Ready(100);
  assert(ACarFusedNavigation_ResetPose(&nav, 2, -1, .4));
  ACarFusedNavigationInput initial = Input(100); assert(ACarFusedNavigation_Step(&nav, &initial));
  assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  double rpm[4] = {0}, residual[4] = {0}, true_x = 2, true_y = -1, true_yaw = .4, actual_path = 0;
  unsigned finished_step = 0; uint32_t now = 100;
  for (unsigned step = 1; step <= 1900; ++step) {
    now += 10U;
    if (nav.state == ACAR_FUSED_RUNNING && step % 10U == 0U) assert(ACarFusedNavigation_Heartbeat(&nav, now));
    ACarFusedNavigationInput in = Input(now); double wheel[4];
    for (unsigned i = 0; i < 4; ++i) {
      assert(isfinite(nav.target_rpm[i]) && nav.target_rpm[i] >= 0 && nav.target_rpm[i] <= 45.00001f);
      const double efficiency = (i == 0 || i == 2) ? .92 : 1;
      rpm[i] += ((double)nav.target_rpm[i] * efficiency - rpm[i]) * (.01 / .12);
      wheel[i] = rpm[i] * (.01 / 60) * pi * .068;
      residual[i] += wheel[i] / (pi * .068) * nav.config.counts_per_rev[i];
      const int count = (int)lround(residual[i]); residual[i] -= count;
      in.raw_delta[i] = (int16_t)(count * nav.config.encoder_sign[i]);
    }
    const double left = (wheel[0] + wheel[2]) * .5, right = (wheel[1] + wheel[3]) * .5;
    const double ds = (left + right) * .5, turn = (right - left) / .2;
    true_x += ds * cos(true_yaw + turn * .5); true_y += ds * sin(true_yaw + turn * .5); true_yaw += turn; actual_path += ds;
    in.gyro_ccw_rad_s = (float)(turn / .01);
    assert(ACarFusedNavigation_Step(&nav, &in));
    assert(nav.state != ACAR_FUSED_FAULT);
    if (nav.state == ACAR_FUSED_COMPLETE && !finished_step) { finished_step = step; OutputsZero(&nav); }
    if (finished_step && step > finished_step + 80U) break;
  }
  assert(finished_step > 500U && finished_step < 1900U);
  assert(nav.progress_m >= .992f && nav.progress_m <= 1.02f);
  assert(actual_path > .98 && actual_path < 1.03);
  assert(hypot(nav.x_m - true_x, nav.y_m - true_y) < .003);
  assert(fabs(nav.yaw_rad - true_yaw) < .004);
  assert(fabs(nav.lateral_error_m) < .03f && nav.x_m > 2.8 && nav.y_m > -.7);
  printf("1m synthetic plant: %.3fm actual path, %.3fm fused progress, %.2fs completion\n", actual_path, nav.progress_m, finished_step * .01);
}

static void TurnSignAndWrap(void)
{
  assert(fabs(ACarFusedNavigation_GyroCwDpsToCcwRadS(90) + pi * .5) < 1e-6);
  ACarFusedNavigation nav = Ready(100);
  assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  ACarFusedNavigationInput in = Input(110); in.gyro_ccw_rad_s = 3;
  assert(ACarFusedNavigation_Step(&nav, &in));
  assert(nav.yaw_rad > 0 && nav.heading_error_rad < 0 && nav.command_turn_rad_s < 0);
  assert(nav.target_rpm[0] > nav.target_rpm[1]);
  assert(ACarFusedNavigation_ResetPose(&nav, 0, 0, pi - .001));
  in = Input(120); in.raw_delta[0] = in.raw_delta[1] = in.raw_delta[2] = in.raw_delta[3] = 5;
  in.gyro_ccw_rad_s = (float)(10 * pi * .068 / 1132.1 / .2 / .01);
  assert(ACarFusedNavigation_Step(&nav, &in));
  assert(fabs(nav.x_m) < 1e-10 && fabs(nav.y_m) < 1e-10 && nav.yaw_rad < -3.1 && nav.yaw_rad >= -pi);
}

static void WheelBiasDoesNotBecomeGyroHeading(void)
{
  ACarFusedNavigation nav = Ready(100); double residual[4] = {0};
  for (unsigned step = 1; step <= 1000; ++step) {
    ACarFusedNavigationInput in = Input(100 + 10 * step);
    for (unsigned i = 0; i < 4; ++i) {
      const double bias = i == 0 || i == 2 ? 1.1 : 1;
      residual[i] += .001 * bias / (pi * .068) * nav.config.counts_per_rev[i];
      const int count = (int)lround(residual[i]); residual[i] -= count;
      in.raw_delta[i] = (int16_t)(count * nav.config.encoder_sign[i]);
    }
    assert(ACarFusedNavigation_Step(&nav, &in));
  }
  assert(fabs(nav.wheel_yaw_rad) > .45 && fabs(nav.yaw_rad) < .005);
  /* A gyro cannot repair longitudinal wheel slip/calibration error: this
   * simulated 1m true travel deliberately still reads approximately1.05m. */
  assert(nav.x_m > 1.045 && nav.x_m < 1.055);
  OutputsZero(&nav);
}

static void SensorAndSupervisorStops(void)
{
  for (unsigned failure = 0; failure < 9; ++failure) {
    ACarFusedNavigation nav = Ready(100); assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
    ACarFusedNavigationInput in = Input(110);
    if (failure == 0) in.encoders_valid = false;
    if (failure == 1) in.gyro_calibrated = false;
    if (failure == 2) in.gyro_sample_ms = 79;
    if (failure == 3) in.gyro_ccw_rad_s = NAN;
    if (failure == 4) in.raw_delta[2] = INT16_MIN;
    if (failure == 5) in.dt_s = .031f;
    if (failure == 6) in.supervisor_ok = false;
    if (failure == 7) in.now_ms = in.gyro_sample_ms = 100; /* Replayed control timestamp. */
    if (failure == 8) in.gyro_sample_ms = 90; /* Older gyro, even though age<30ms. */
    (void)ACarFusedNavigation_Step(&nav, &in);
    assert(nav.state == ACAR_FUSED_FAULT); OutputsZero(&nav);
    ACarFusedNavigationInput recovered = Input(in.now_ms + 10U);
    assert(ACarFusedNavigation_Step(&nav, &recovered));
    assert(nav.state == ACAR_FUSED_FAULT); OutputsZero(&nav); /* No automatic resume. */
  }
  ACarFusedNavigation nav = Ready(100); ACarFusedNavigationInput moving = Input(110);
  moving.raw_delta[0] = moving.raw_delta[2] = -10; moving.raw_delta[1] = moving.raw_delta[3] = 10;
  assert(ACarFusedNavigation_Step(&nav, &moving)); assert(!ACarFusedNavigation_StartDistance(&nav, 110, 1000));
}

static void LeasesTimeoutStallAndTickWrap(void)
{
  ACarFusedNavigation nav = Ready(100); assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  for (uint32_t now = 110; now <= 400; now += 10) { ACarFusedNavigationInput in = Input(now); assert(ACarFusedNavigation_Step(&nav, &in)); }
  assert(nav.state == ACAR_FUSED_FAULT && nav.reason == ACAR_FUSED_REASON_LEASE); OutputsZero(&nav);
  assert(!ACarFusedNavigation_Heartbeat(&nav, 401));
  nav = Ready(100); assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  assert(!ACarFusedNavigation_Heartbeat(&nav, 400)); assert(nav.reason == ACAR_FUSED_REASON_LEASE);
  nav = Ready(100); assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  for (uint32_t now = 110; now <= 1600; now += 10) {
    if (now % 100U == 0) assert(ACarFusedNavigation_Heartbeat(&nav, now));
    ACarFusedNavigationInput in = Input(now); assert(ACarFusedNavigation_Step(&nav, &in));
  }
  assert(nav.reason == ACAR_FUSED_REASON_STALLED); OutputsZero(&nav);
  ACarFusedNavigationConfig config = ACarFusedNavigation_DefaultConfig(); config.timeout_ms = 1000;
  assert(ACarFusedNavigation_Init(&nav, &config)); ACarFusedNavigationInput in = Input(100); assert(ACarFusedNavigation_Step(&nav, &in));
  assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
  for (uint32_t now = 110; now <= 1100; now += 10) {
    if (now % 100U == 0) assert(ACarFusedNavigation_Heartbeat(&nav, now));
    in = Input(now); assert(ACarFusedNavigation_Step(&nav, &in));
  }
  assert(nav.reason == ACAR_FUSED_REASON_TIMEOUT); OutputsZero(&nav);
  nav = Ready(UINT32_MAX - 14U); assert(ACarFusedNavigation_StartDistance(&nav, UINT32_MAX - 14U, 1000));
  in = Input(UINT32_MAX - 4U); assert(ACarFusedNavigation_Step(&nav, &in));
  in = Input(5); assert(ACarFusedNavigation_Step(&nav, &in)); assert(nav.state == ACAR_FUSED_RUNNING);
  assert(ACarFusedNavigation_Heartbeat(&nav, 5));
}

static void DeviationAndRateLimits(void)
{
  for (unsigned kind = 0; kind < 2; ++kind) {
    ACarFusedNavigation nav = Ready(100); assert(ACarFusedNavigation_StartDistance(&nav, 100, 1000));
    for (unsigned tick = 1; tick < 700U && nav.state == ACAR_FUSED_RUNNING; ++tick) {
      const uint32_t now = 100 + tick * 10U;
      if (tick % 10U == 0U) assert(ACarFusedNavigation_Heartbeat(&nav, now));
      ACarFusedNavigationInput in = Input(now);
      if (kind == 0 || tick <= 5U) in.gyro_ccw_rad_s = 6;
      else { in.raw_delta[0] = in.raw_delta[2] = -5; in.raw_delta[1] = in.raw_delta[3] = 5; }
      assert(ACarFusedNavigation_Step(&nav, &in));
      assert(fabsf(nav.command_turn_rad_s) <= .600001f);
    }
    assert(nav.state == ACAR_FUSED_FAULT && nav.reason == ACAR_FUSED_REASON_DEVIATION); OutputsZero(&nav);
    if (kind == 1) assert(fabsf(nav.lateral_error_m) > .1f && fabsf(nav.heading_error_rad) < .52f);
  }
  ACarFusedNavigation nav; assert(ACarFusedNavigation_Init(&nav, NULL));
  ACarFusedNavigationInput invalid = Input(UINT32_MAX - 24U); invalid.gyro_calibrated = false;
  assert(!ACarFusedNavigation_Step(&nav, &invalid));
  ACarFusedNavigationInput good = Input(UINT32_MAX - 14U); assert(ACarFusedNavigation_Step(&nav, &good));
}

static void HeadingStartWrapAndHold(void)
{
  ACarFusedNavigation nav=Ready(100);
  assert(ACarFusedNavigation_ResetPose(&nav,2,-1,pi/2));
  ACarFusedNavigationInput in=Input(110);assert(ACarFusedNavigation_Step(&nav,&in));
  assert(!ACarFusedNavigation_StartHeading(&nav,110,NAN));
  assert(!ACarFusedNavigation_StartHeading(&nav,141,0));
  assert(ACarFusedNavigation_StartHeading(&nav,110,0));
  assert(nav.mode==ACAR_FUSED_HEADING && fabs(nav.yaw_rad-pi/2)<1e-12);
  assert(nav.x_m==2 && nav.y_m==-1 && nav.heading_target_rad==0);
  in=Input(120);assert(ACarFusedNavigation_Step(&nav,&in));
  assert(nav.heading_error_rad<0 && nav.command_turn_rad_s<0 && nav.command_speed_mps==0);
  assert(nav.target_rpm[0]>0 && nav.target_rpm[1]<0);
  assert(nav.target_rpm[0]==nav.target_rpm[2] && nav.target_rpm[1]==nav.target_rpm[3]);
  assert(fabsf(nav.target_rpm[0])<45);
  ACarFusedNavigation_Stop(&nav,ACAR_FUSED_REASON_REQUESTED);OutputsZero(&nav);
  in=Input(130);assert(ACarFusedNavigation_Step(&nav,&in));assert(nav.state==ACAR_FUSED_STOPPED);
  nav.config.heading_pid.tolerance_rad=.005f;nav.config.heading_pid.release_tolerance_rad=.01f;
  assert(ACarFusedNavigation_ResetPose(&nav,0,0,179*pi/180));
  in=Input(140);assert(ACarFusedNavigation_Step(&nav,&in));
  assert(ACarFusedNavigation_StartHeading(&nav,140,(float)(-179*pi/180)));
  in=Input(150);assert(ACarFusedNavigation_Step(&nav,&in));
  assert(nav.command_turn_rad_s>0 && fabsf(nav.heading_error_rad-(float)(2*pi/180))<1e-6f);

  nav=Ready(100);assert(ACarFusedNavigation_StartHeading(&nav,100,0));
  for(uint32_t now=110;now<=30100;now+=10){
    if(now%100==0)assert(ACarFusedNavigation_Heartbeat(&nav,now));
    in=Input(now);assert(ACarFusedNavigation_Step(&nav,&in));
    assert(nav.state==ACAR_FUSED_RUNNING && nav.heading_controller.holding);OutputsZero(&nav);
  }
  in=Input(30110);in.gyro_ccw_rad_s=8;
  assert(ACarFusedNavigation_Step(&nav,&in));
  assert(!nav.heading_controller.holding && nav.command_turn_rad_s<0);
  assert(nav.state==ACAR_FUSED_RUNNING); /* A disturbance after 30s re-corrects. */
}

static void HeadingStopsAndReadiness(void)
{
  for(unsigned failure=0;failure<9;failure++){
    ACarFusedNavigation nav=Ready(100);assert(ACarFusedNavigation_StartHeading(&nav,100,1));
    ACarFusedNavigationInput in=Input(110);
    if(failure==0)in.encoders_valid=false;
    if(failure==1)in.gyro_calibrated=false;
    if(failure==2)in.gyro_sample_ms=79;
    if(failure==3)in.gyro_ccw_rad_s=NAN;
    if(failure==4)in.raw_delta[0]=INT16_MIN;
    if(failure==5)in.dt_s=.031f;
    if(failure==6)in.supervisor_ok=false;
    if(failure==7)in.now_ms=in.gyro_sample_ms=100;
    if(failure==8)in.gyro_sample_ms=90;
    (void)ACarFusedNavigation_Step(&nav,&in);assert(nav.state==ACAR_FUSED_FAULT);OutputsZero(&nav);
    in=Input(in.now_ms+10);assert(ACarFusedNavigation_Step(&nav,&in));
    assert(nav.state==ACAR_FUSED_FAULT);OutputsZero(&nav);
  }
  ACarFusedNavigation nav=Ready(100);assert(ACarFusedNavigation_StartHeading(&nav,100,1));
  for(uint32_t now=110;now<=400;now+=10){ACarFusedNavigationInput in=Input(now);assert(ACarFusedNavigation_Step(&nav,&in));}
  assert(nav.reason==ACAR_FUSED_REASON_LEASE && nav.state==ACAR_FUSED_FAULT);OutputsZero(&nav);
  assert(!ACarFusedNavigation_Heartbeat(&nav,401));
  nav=Ready(100);assert(ACarFusedNavigation_StartHeading(&nav,100,1));
  for(uint32_t now=110;now<=4100;now+=10){
    if(now%100==0)assert(ACarFusedNavigation_Heartbeat(&nav,now));
    ACarFusedNavigationInput in=Input(now);assert(ACarFusedNavigation_Step(&nav,&in));
  }
  assert(nav.reason==ACAR_FUSED_REASON_STALLED);OutputsZero(&nav);
  ACarFusedNavigationConfig c=ACarFusedNavigation_DefaultConfig();c.timeout_ms=1000;
  assert(ACarFusedNavigation_Init(&nav,&c));ACarFusedNavigationInput in=Input(100);
  assert(ACarFusedNavigation_Step(&nav,&in));assert(ACarFusedNavigation_StartHeading(&nav,100,1));
  for(uint32_t now=110;now<=1100;now+=10){
    if(now%100==0)assert(ACarFusedNavigation_Heartbeat(&nav,now));
    in=Input(now);assert(ACarFusedNavigation_Step(&nav,&in));
  }
  assert(nav.reason==ACAR_FUSED_REASON_TIMEOUT);OutputsZero(&nav);
  nav=Ready(UINT32_MAX-14U);assert(ACarFusedNavigation_StartHeading(&nav,UINT32_MAX-14U,1));
  in=Input(UINT32_MAX-4U);assert(ACarFusedNavigation_Step(&nav,&in));
  in=Input(5);assert(ACarFusedNavigation_Step(&nav,&in));assert(nav.state==ACAR_FUSED_RUNNING);
  assert(ACarFusedNavigation_Heartbeat(&nav,5));
}

static void HeadingSyntheticPlant(void)
{
  ACarFusedNavigation nav=Ready(100);assert(ACarFusedNavigation_ResetPose(&nav,1,2,pi/2));
  ACarFusedNavigationInput in=Input(110);assert(ACarFusedNavigation_Step(&nav,&in));
  assert(ACarFusedNavigation_StartHeading(&nav,110,0));
  double rate=0,residual[4]={0};bool settled=false;
  for(unsigned step=1;step<=1500;step++){
    const uint32_t now=110+step*10;
    if(step%10==0)assert(ACarFusedNavigation_Heartbeat(&nav,now));
    rate+=(nav.command_turn_rad_s-rate)*(.01/.12);
    in=Input(now);in.gyro_ccw_rad_s=(float)rate;
    for(unsigned wheel=0;wheel<4;wheel++){
      const double distance=(wheel==0||wheel==2?-1:1)*rate*.1*.01;
      residual[wheel]+=distance/(pi*.068)*nav.config.counts_per_rev[wheel];
      const int count=(int)lround(residual[wheel]);residual[wheel]-=count;
      in.raw_delta[wheel]=(int16_t)(count*nav.config.encoder_sign[wheel]);
    }
    assert(ACarFusedNavigation_Step(&nav,&in));assert(nav.state==ACAR_FUSED_RUNNING);
    assert(nav.command_speed_mps==0 && fabsf(nav.command_turn_rad_s)<=.600001f);
    for(unsigned wheel=0;wheel<4;wheel++)assert(fabsf(nav.target_rpm[wheel])<=45);
    if(nav.heading_controller.holding)settled=true;
  }
  assert(settled && fabs(nav.yaw_rad)<pi/180);
  assert(hypot(nav.x_m-1,nav.y_m-2)<.001);
  assert(nav.heading_controller.holding);OutputsZero(&nav);
  printf("heading synthetic plant: %.2fdeg, hold active after15s (not physical validation)\n",nav.yaw_rad*180/pi);
}

int main(void)
{
  ConfigurationAndStart(); OneMetrePlant(); TurnSignAndWrap(); WheelBiasDoesNotBecomeGyroHeading();
  SensorAndSupervisorStops(); LeasesTimeoutStallAndTickWrap(); DeviationAndRateLimits();
  HeadingStartWrapAndHold();HeadingStopsAndReadiness();HeadingSyntheticPlant();
  puts("fused navigation tests passed"); return 0;
}
