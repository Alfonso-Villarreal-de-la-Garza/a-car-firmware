#include "../odometry.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double pi=3.14159265358979323846;
static Odometry Ready(float diameter,float track)
{
  Odometry state; const float cpr[4]={1000,1000,1000,1000};
  Odometry_Init(&state); assert(Odometry_Configure(&state,diameter,track,cpr));
  assert(!state.valid); assert(Odometry_Zero(&state,100)); return state;
}
static void Near(double actual,double expected) { assert(fabs(actual-expected)<1e-7); }
static void StraightAndReverse(void)
{
  Odometry s=Ready(68,200); const int16_t forward[4]={-1000,1000,-1000,1000};
  Odometry_Step(&s,forward,15,0.01f,110);
  assert(s.valid); Near(s.x_mm,pi*68); Near(s.y_mm,0); Near(s.heading_rad,0);
  const int16_t reverse[4]={1000,-1000,1000,-1000}; Odometry_Step(&s,reverse,15,0.01f,120);
  Near(s.x_mm,0); Near(s.y_mm,0);
  AcNavigationPose p=Odometry_Snapshot(&s,55); assert(p.valid&&p.boot_id==55&&p.wheel_diameter_um==68000&&p.track_um==200000);
  assert(!Odometry_Snapshot(&s,0).valid);
}
static void RotationAndArc(void)
{
  Odometry s=Ready(100,200); const int16_t rotation[4]={500,500,500,500};
  Odometry_Step(&s,rotation,15,0.01f,110); Near(s.x_mm,0); Near(s.y_mm,0); Near(s.heading_rad,pi/2);
  assert(Odometry_Snapshot(&s,1).heading_mdeg==90000);
  s=Ready(100,200); const int16_t left_arc[4]={0,1000,0,1000};
  Odometry_Step(&s,left_arc,15,0.01f,110); Near(s.x_mm,100); Near(s.y_mm,100); Near(s.heading_rad,pi/2);
  s=Ready(100,200); const int16_t right_arc[4]={-1000,0,-1000,0};
  Odometry_Step(&s,right_arc,15,0.01f,110); Near(s.x_mm,100); Near(s.y_mm,-100); Near(s.heading_rad,-pi/2);
  const int16_t opposite[4]={-500,-500,-500,-500}; Odometry_Step(&s,opposite,15,0.01f,120);
  assert(s.valid); assert(s.heading_rad>=-pi&&s.heading_rad<=pi);
}
static void InvalidLatches(void)
{
  const int16_t good[4]={-10,10,-10,10};
  for(unsigned failure=0;failure<7;failure++) {
    Odometry s=Ready(68,200); Odometry_Step(&s,good,15,0.01f,110); double x=s.x_mm;
    int16_t ambiguous[4]={INT16_MIN,0,0,0};
    Odometry_Step(&s,failure==0?NULL:failure==1?ambiguous:good,failure==2?7:15,
      failure==3?NAN:failure==4?0:failure==5?0.051f:0.01f,failure==6?200:120);
    assert(!s.valid); Near(s.x_mm,x); uint32_t seq=s.seq;
    Odometry_Step(&s,good,15,0.01f,s.time_ms+10); assert(!s.valid&&s.seq==seq+1); Near(s.x_mm,x);
    uint32_t frame=s.frame_seq; assert(Odometry_Zero(&s,s.time_ms)); assert(s.frame_seq!=frame&&s.valid); Near(s.x_mm,0);
  }
  Odometry s=Ready(68,200); Odometry_Step(&s,good,15,0.01f,100); assert(!s.valid);
}
static void ConfigurationAndWrap(void)
{
  Odometry s; Odometry_Init(&s); assert(!s.valid&&!s.configured&&!Odometry_Zero(&s,0));
  const int16_t good[4]={-1,1,-1,1}; Odometry_Step(&s,good,15,0.01f,10); assert(!s.valid&&s.seq==1);
  const float cpr[4]={1132.1f,1132.1f,1132.1f,1132.1f};
  assert(!Odometry_Configure(&s,0,0,cpr)); assert(!Odometry_Configure(&s,NAN,200,cpr));
  assert(!Odometry_Configure(&s,68,3001,cpr)); assert(!Odometry_Configure(&s,1001,200,cpr));
  assert(!Odometry_Configure(&s,68,200,NULL));
  float bad[4]={1132,1132,0,1132}; assert(!Odometry_Configure(&s,68,200,bad));
  assert(Odometry_Configure(&s,68,200,cpr)); uint32_t frame=s.frame_seq;
  assert(Odometry_Zero(&s,UINT32_MAX-4U)); Odometry_Step(&s,good,15,0.01f,5);
  assert(s.valid&&s.frame_seq!=frame); AcNavigationPose pose=Odometry_Snapshot(&s,1); assert(AcNavigation_ValidPose(&pose));
  frame=s.frame_seq; assert(Odometry_Configure(&s,68,200,cpr)); assert(!s.valid&&s.frame_seq!=frame);
}
static void PerWheelCalibration(void)
{
  Odometry s; const float cpr[4]={1000,2000,500,1000}; Odometry_Init(&s);
  assert(Odometry_Configure(&s,68,200,cpr)); assert(Odometry_Zero(&s,0));
  const int16_t deltas[4]={-1000,2000,-500,1000}; Odometry_Step(&s,deltas,15,0.05f,50);
  assert(s.valid); Near(s.x_mm,68*pi); Near(s.y_mm,0); Near(s.heading_rad,0);
}
int main(void)
{
  StraightAndReverse(); RotationAndArc(); InvalidLatches(); ConfigurationAndWrap(); PerWheelCalibration();
  puts("odometry tests passed"); return 0;
}
