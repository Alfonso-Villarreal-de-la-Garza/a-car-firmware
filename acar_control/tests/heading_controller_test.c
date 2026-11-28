#include "../heading_controller.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float pi = 3.14159265358979323846f;
static HeadingControllerConfig Config(void)
{
  return (HeadingControllerConfig){.kp=1.5f,.ki=0,.kd=.15f,.max_rate_rad_s=.6f,
    .max_accel_rad_s2=1.2f,.tolerance_rad=.5f*pi/180,.release_tolerance_rad=pi/180};
}
static void WrappedDirectionAndDerivative(void)
{
  HeadingControllerConfig c=Config(); c.tolerance_rad=.005f;c.release_tolerance_rad=.01f;
  HeadingControllerState s={0}; float out;
  assert(HeadingController_Step(&c,&s,-179*pi/180,179*pi/180,0,.01f,true,&out));
  assert(out>0 && fabsf(s.error_rad-2*pi/180)<1e-6f);
  HeadingController_Reset(&s);
  assert(HeadingController_Step(&c,&s,179*pi/180,-179*pi/180,0,.01f,true,&out));
  assert(out<0 && fabsf(s.error_rad+2*pi/180)<1e-6f);
  c.kp=.001f;c.ki=0;c.kd=1;c.max_accel_rad_s2=5;
  HeadingController_Reset(&s);
  assert(HeadingController_Step(&c,&s,1,0,.1f,.01f,true,&out));
  assert(fabsf(out+.05f)<1e-6f);
  assert(HeadingController_Step(&c,&s,-1,0,.1f,.01f,true,&out));
  assert(fabsf(out+.1f)<1e-6f); /* No derivative of the changed reference. */
}
static void SaturationSlewAndIntegral(void)
{
  HeadingControllerConfig c=Config();c.kp=10;c.ki=1;c.kd=0;
  for(unsigned sign=0;sign<2;sign++){
    HeadingControllerState s={0};float out=0,previous=0;
    for(unsigned tick=0;tick<100;tick++){
      assert(HeadingController_Step(&c,&s,sign?-1:1,0,0,.01f,true,&out));
      assert(fabsf(out-previous)<=.012001f && fabsf(out)<=.600001f);
      assert(s.integral==0); previous=out;
    }
    assert(fabsf(fabsf(out)-.6f)<1e-6f);
  }
  c.kp=.001f;c.ki=.1f;HeadingControllerState s={0};float out;
  for(unsigned tick=0;tick<100;tick++) assert(HeadingController_Step(&c,&s,1,0,0,.01f,true,&out));
  assert(fabsf(s.integral-.1f)<1e-6f);
  const float saved=s.integral;
  for(unsigned tick=0;tick<100;tick++) assert(HeadingController_Step(&c,&s,1,0,0,.01f,false,&out));
  assert(s.integral==saved); /* Reversal/driver wake cannot accumulate I. */
  c.ki=0;assert(HeadingController_Step(&c,&s,1,0,0,.01f,true,&out));assert(s.integral==0);
}
static void HoldingAndRelease(void)
{
  HeadingControllerConfig c=Config();c.ki=.1f;
  for(unsigned side=0;side<2;side++){
    const float sign=side?-1:1;
    HeadingControllerState s={0};float out;
    /* An unacquired target just outside 0.5 degrees must still correct. */
    assert(HeadingController_Step(&c,&s,0,sign*.51f*pi/180,0,.01f,true,&out));
    assert(!s.holding && out*sign<0);
    s.integral=.2f;
    assert(HeadingController_Step(&c,&s,0,sign*.49f*pi/180,0,.01f,true,&out));
    assert(s.holding && out==0 && s.integral==0);
    assert(HeadingController_Step(&c,&s,0,sign*.8f*pi/180,0,.01f,true,&out));
    assert(s.holding && out==0 && s.integral==0);
    /* Release is strictly beyond 1 degree, not at the configured boundary. */
    assert(HeadingController_Step(&c,&s,0,sign*c.release_tolerance_rad,0,.01f,true,&out));
    assert(s.holding && out==0);
    assert(HeadingController_Step(&c,&s,0,sign*1.01f*pi/180,0,.01f,true,&out));
    assert(!s.holding && out*sign<0);
    assert(HeadingController_Step(&c,&s,0,sign*.8f*pi/180,0,.01f,true,&out));
    assert(!s.holding && out*sign<0); /* Reacquisition still requires 0.5 degrees. */
    HeadingController_Reset(&s);
    assert(HeadingController_Step(&c,&s,0,sign*c.tolerance_rad,0,.01f,true,&out));
    assert(s.holding && out==0); /* The acquisition boundary is inclusive. */
    HeadingController_Reset(&s);
    assert(HeadingController_Step(&c,&s,0,sign*.49f*pi/180,.1f,.01f,true,&out));
    assert(!s.holding); /* A moving platform does not claim settled. */
  }
}
static void InvalidInputsReset(void)
{
  const HeadingControllerConfig good=Config();HeadingControllerConfig c=good;
  for(unsigned fault=0;fault<12;fault++){
    c=good;
    if(fault==0)c.kp=NAN;
    if(fault==1)c.kp=10.01f;
    if(fault==2)c.ki=3.01f;
    if(fault==3)c.kd=-1;
    if(fault==4)c.max_rate_rad_s=0;
    if(fault==5)c.max_accel_rad_s2=0;
    if(fault==6)c.tolerance_rad=0;
    if(fault==7)c.release_tolerance_rad=c.tolerance_rad/2;
    if(fault==8){c.kp=0;c.ki=.1f;c.kd=0;} /* Pure I cannot bootstrap disarmed outputs. */
    if(fault==9){c.kp=0;c.ki=0;c.kd=1;} /* Pure D cannot correct a stationary offset. */
    if(fault==10)c.kp=.000999f;
    if(fault==11)c.kp=-.001f;
    assert(!HeadingController_ConfigValid(&c));
  }
  c=good;c.kp=.001f;assert(HeadingController_ConfigValid(&c));
  for(unsigned fault=0;fault<7;fault++){
    HeadingControllerState s={.error_rad=1,.integral=.2f,.output=.3f,.initialized=true};
    float target=1, measured=0,rate=0,dt=.01f,out=1;
    if(fault==0)target=NAN;
    if(fault==1)measured=INFINITY;
    if(fault==2)rate=NAN;
    if(fault==3)dt=0;
    if(fault==4)dt=.051f;
    if(fault==5)target=pi+.01f;
    if(fault==6)s.integral=INFINITY;
    assert(!HeadingController_Step(&good,&s,target,measured,rate,dt,true,&out));
    assert(out==0 && !s.initialized && s.integral==0 && s.output==0);
  }
  HeadingControllerState s={.integral=1};
  assert(!HeadingController_Step(&good,&s,0,0,0,.01f,true,NULL)); assert(s.integral==0);
  float out=1;assert(!HeadingController_Step(&good,NULL,0,0,0,.01f,true,&out));assert(out==0);
}
int main(void)
{
  WrappedDirectionAndDerivative();SaturationSlewAndIntegral();HoldingAndRelease();InvalidInputsReset();
  puts("heading controller wrap, anti-windup, slew, holding and validity tests passed");return 0;
}
