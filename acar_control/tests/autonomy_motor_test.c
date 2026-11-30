#include "../autonomy_motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static MotorSupervisor motor;
static unsigned sleeps;
static void Sleep(void) { assert(motor.enabled); ++sleeps; }
static MotorSupervisorConfig Config(void)
{
  MotorSupervisorConfig c = {.ramp_rpm_per_second=200};
  for (unsigned w=0;w<4;w++) {
    c.speed[w]=(SpeedControllerConfig){.kp=.002f,.ki=.003f,.feedforward_gain=.003f,
      .output_limit=.25f,.derivative_filter_seconds=.05f};
    c.forward_phase[w]=w==0||w==2;
  }
  return c;
}
static void Feedback(uint32_t now, float rpm)
{
  float speeds[4]={rpm,rpm,rpm,rpm}; bool valid[4]={true,true,true,true};
  MotorSupervisor_Update(&motor,speeds,valid,0,now,.01f);
}
static void XboxPolicy(void)
{
  MotorSupervisorConfig legacy=Config(),fast=legacy;
  for(unsigned w=0;w<4;w++)fast.speed[w].output_limit=ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT;
  const float high[4]={264.0f,240.0f,264.0f,240.0f},zero[4]={0};
  MotorSupervisor_Init(&motor);sleeps=0;
  assert(!AutonomyMotor_Apply(&motor,&legacy,high,0,Sleep));
  assert(!AutonomyMotor_Apply(&motor,&fast,zero,0,Sleep));
  for(uint32_t t=10;t<=510;t+=10)Feedback(t,0);
  assert(AutonomyMotor_ApplyXboxHome(&motor,&fast,high,510,Sleep)&&motor.enabled);
  for(unsigned w=0;w<4;w++)assert(motor.config.speed[w].output_limit==ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT);
  /* A new legacy config cannot reuse an armed fast controller or its ramp. */
  assert(!AutonomyMotor_Apply(&motor,&legacy,zero,520,Sleep));
  MotorSupervisor saved=motor;
  for(unsigned w=0;w<4;w++)motor.config.speed[w].output_limit=.25f;
  assert(!AutonomyMotor_Apply(&motor,&legacy,zero,520,Sleep));
  for(unsigned w=0;w<4;w++)motor.targets[w]=0;
  motor.ramped_target[0]=46;
  assert(!AutonomyMotor_Apply(&motor,&legacy,zero,520,Sleep));
  motor=saved;
  assert(AutonomyMotor_ApplyXboxHome(&motor,&fast,zero,520,Sleep));
  Feedback(520,0);for(unsigned w=0;w<4;w++)assert(motor.duty[w]==0);
  MotorSupervisor_Stop(&motor);
  for(uint32_t t=530;t<=1030;t+=10)Feedback(t,0);
  assert(AutonomyMotor_Apply(&motor,&legacy,zero,1030,Sleep)&&!motor.enabled);
  float invalid[4]={264.001f,0,0,0};
  assert(!AutonomyMotor_ApplyXboxHome(&motor,&fast,invalid,1040,Sleep));
  invalid[0]=NAN;assert(!AutonomyMotor_ApplyXboxHome(&motor,&fast,invalid,1040,Sleep));
  fast.speed[0].output_limit=.85001f;
  assert(!AutonomyMotor_ApplyXboxHome(&motor,&fast,zero,1040,Sleep));
  fast.speed[0].output_limit=NAN;
  assert(!AutonomyMotor_ApplyXboxHome(&motor,&fast,zero,1040,Sleep));
  fast=legacy;
  for(unsigned w=0;w<4;w++)fast.speed[w].output_limit=ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT;
  motor.faults=MOTOR_FAULT_DRIVER;motor.status=MOTOR_FAULT;
  assert(!AutonomyMotor_ApplyXboxHome(&motor,&fast,high,1040,Sleep));
  assert(motor.faults==MOTOR_FAULT_DRIVER&&motor.status==MOTOR_FAULT);
  MotorSupervisor_Init(&motor);
  for(unsigned w=0;w<4;w++)fast.speed[w].output_limit=.20f;
  for(uint32_t t=10;t<=510;t+=10)Feedback(t,0);
  assert(AutonomyMotor_ApplyXboxHome(&motor,&fast,high,510,Sleep)&&motor.enabled);
  for(unsigned w=0;w<4;w++)assert(motor.config.speed[w].output_limit==.20f);
}
int main(void)
{
  MotorSupervisorConfig config=Config(); MotorSupervisor_Init(&motor);
  const float left_turn[4]={-15,15,-15,15}, right_turn[4]={15,-15,15,-15},zero[4]={0};
  for(uint32_t t=10;t<=510;t+=10)Feedback(t,0);
  assert(AutonomyMotor_Apply(&motor,&config,left_turn,510,Sleep));
  assert(motor.enabled&&motor.direction[0]==-1&&motor.direction[1]==1&&sleeps==0);
  Feedback(520,0);
  assert(AutonomyMotor_Apply(&motor,&config,right_turn,520,Sleep));
  assert(sleeps==1&&!motor.enabled&&motor.status==MOTOR_DISARMED);
  for(uint32_t t=530;t<=700;t+=10){Feedback(t,20);assert(AutonomyMotor_Apply(&motor,&config,right_turn,t,Sleep));assert(!motor.enabled);}
  for(uint32_t t=710;t<1210;t+=10){Feedback(t,0);assert(AutonomyMotor_Apply(&motor,&config,right_turn,t,Sleep));assert(!motor.enabled);}
  Feedback(1210,0);assert(AutonomyMotor_Apply(&motor,&config,right_turn,1210,Sleep));
  assert(motor.enabled&&motor.direction[0]==1&&motor.direction[1]==-1&&sleeps==1);
  assert(AutonomyMotor_Apply(&motor,&config,zero,1220,Sleep));
  Feedback(1220,0);for(unsigned w=0;w<4;w++)assert(motor.duty[w]==0);
  motor.faults=MOTOR_FAULT_DRIVER;motor.status=MOTOR_FAULT;motor.enabled=false;
  assert(!AutonomyMotor_Apply(&motor,&config,right_turn,1230,Sleep));
  assert(motor.faults==MOTOR_FAULT_DRIVER&&sleeps==1);
  MotorSupervisor_Init(&motor);
  float bad[4]={NAN,0,0,0};assert(!AutonomyMotor_Apply(&motor,&config,bad,0,Sleep));
  bad[0]=45.01f;assert(!AutonomyMotor_Apply(&motor,&config,bad,0,Sleep));
  assert(AutonomyMotor_Apply(&motor,&config,zero,0,Sleep)&&!motor.enabled);
  for(uint32_t t=UINT32_MAX-510U;t!=UINT32_MAX-10U;t+=10U)Feedback(t,0);
  Feedback(0,0);assert(AutonomyMotor_Apply(&motor,&config,left_turn,0,Sleep)&&motor.enabled);
  XboxPolicy();
  puts("Autonomous signed directions, physical sleep, standstill rearm and fault preservation passed");
  return 0;
}
