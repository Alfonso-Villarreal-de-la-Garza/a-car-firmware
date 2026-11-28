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
  puts("Autonomous signed directions, physical sleep, standstill rearm and fault preservation passed");
  return 0;
}
