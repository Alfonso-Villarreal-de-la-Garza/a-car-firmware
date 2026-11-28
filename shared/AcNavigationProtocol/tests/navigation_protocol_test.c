#include "../src/AcNavigationProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static AcNavigationPose Pose(void)
{
  AcNavigationPose p; memset(&p,0,sizeof(p));
  p.boot_id=UINT32_MAX; p.frame_seq=UINT32_MAX; p.seq=UINT32_MAX; p.time_ms=UINT32_MAX;
  p.valid=1; p.x_mm=-1000000000; p.y_mm=1000000000; p.heading_mdeg=-180000;
  p.wheel_diameter_um=68000; p.track_um=200000; return p;
}
static AcNavigationCapture Capture(void)
{
  AcNavigationCapture c; memset(&c,0,sizeof(c));
  c.session=UINT32_MAX; c.seq=UINT32_MAX; c.pressed_ms=UINT32_MAX; c.accepted=1;
  c.boot_id=UINT32_MAX; c.frame_seq=UINT32_MAX; c.pose_seq=UINT32_MAX; c.pose_ms=UINT32_MAX;
  c.x_mm=-1000000000; c.y_mm=1000000000; c.heading_mdeg=180000; c.pose_age_ms=150;
  return c;
}
static size_t Wire(char out[AC_NAVIGATION_FRAME_BYTES],const char *payload)
{
  int n=snprintf(out,AC_NAVIGATION_FRAME_BYTES,"@%s*%04X\n",payload,(unsigned)AcNavigation_Crc16(payload,strlen(payload)));
  assert(n>0&&(unsigned)n<AC_NAVIGATION_FRAME_BYTES); return (size_t)n;
}
static void PoseRoundTrip(void)
{
  AcNavigationPose p=Pose(),parsed; char wire[AC_NAVIGATION_FRAME_BYTES],other[AC_NAVIGATION_FRAME_BYTES];
  size_t n=AcNavigation_FormatPose(wire,sizeof(wire),&p); assert(n>0&&n<sizeof(wire));
  assert(AcNavigation_ParsePose(wire,n,&parsed));
  assert(AcNavigation_FormatPose(other,sizeof(other),&parsed)==n&&!strcmp(wire,other));
  for(size_t cap=0;cap<=n;cap++){char bounded[AC_NAVIGATION_FRAME_BYTES];memset(bounded,'x',sizeof(bounded));assert(AcNavigation_FormatPose(bounded,cap,&p)==0);assert(bounded[cap]=='x');}
  assert(AcNavigation_FormatPose(other,n+1,&p)==n);
  wire[n-1]='\r';wire[n]='\n';assert(AcNavigation_ParsePose(wire,n+1,&parsed));
  p.valid=0;p.boot_id=0;p.frame_seq=0;p.wheel_diameter_um=0;p.track_um=0;
  assert(AcNavigation_ValidPose(&p));n=AcNavigation_FormatPose(wire,sizeof(wire),&p);assert(AcNavigation_ParsePose(wire,n,&parsed));assert(!parsed.valid);
}
static void CaptureRoundTrip(void)
{
  AcNavigationCapture c=Capture(),parsed;char wire[AC_NAVIGATION_FRAME_BYTES],other[AC_NAVIGATION_FRAME_BYTES];
  size_t n=AcNavigation_FormatCapture(wire,sizeof(wire),&c);assert(n>0&&n<sizeof(wire));
  assert(AcNavigation_ParseCapture(wire,n,&parsed));
  assert(AcNavigation_FormatCapture(other,sizeof(other),&parsed)==n&&!strcmp(wire,other));
  for(size_t cap=0;cap<=n;cap++){char bounded[AC_NAVIGATION_FRAME_BYTES];memset(bounded,'x',sizeof(bounded));assert(AcNavigation_FormatCapture(bounded,cap,&c)==0);assert(bounded[cap]=='x');}
  for(unsigned reason=1;reason<=AC_NAV_CAPTURE_LENGTH_LIMIT;reason++){
    c=Capture();c.accepted=0;c.reason=(uint8_t)reason;c.x_mm=0;c.y_mm=0;c.heading_mdeg=0;c.pose_age_ms=UINT32_MAX;
    assert(AcNavigation_ValidCapture(&c));n=AcNavigation_FormatCapture(wire,sizeof(wire),&c);assert(AcNavigation_ParseCapture(wire,n,&parsed));assert(parsed.reason==reason&&!parsed.accepted);
  }
  c.reason=AC_NAV_CAPTURE_LENGTH_LIMIT+1U;assert(!AcNavigation_ValidCapture(&c));
}
static void InvalidDomains(void)
{
  AcNavigationPose p=Pose();p.boot_id=0;assert(!AcNavigation_ValidPose(&p));p=Pose();p.frame_seq=0;assert(!AcNavigation_ValidPose(&p));
  p=Pose();p.valid=2;assert(!AcNavigation_ValidPose(&p));p=Pose();p.x_mm=1000000001;assert(!AcNavigation_ValidPose(&p));
  p=Pose();p.heading_mdeg=180001;assert(!AcNavigation_ValidPose(&p));p=Pose();p.track_um=3000001;assert(!AcNavigation_ValidPose(&p));
  p=Pose();p.wheel_diameter_um=0;assert(!AcNavigation_ValidPose(&p));
  AcNavigationCapture c=Capture();c.pose_age_ms=151;assert(!AcNavigation_ValidCapture(&c));
  c=Capture();c.session=0;assert(!AcNavigation_ValidCapture(&c));c=Capture();c.reason=1;assert(!AcNavigation_ValidCapture(&c));
  c=Capture();c.accepted=0;assert(!AcNavigation_ValidCapture(&c));c.reason=3;assert(!AcNavigation_ValidCapture(&c));
  c.x_mm=0;c.y_mm=0;c.heading_mdeg=0;assert(AcNavigation_ValidCapture(&c));
  c.reason=AC_NAV_CAPTURE_LENGTH_LIMIT+1U;assert(!AcNavigation_ValidCapture(&c));
}
static void CorruptionAndStrictNumbers(void)
{
  AcNavigationPose p=Pose(),out,before; AcNavigationCapture c=Capture(),capture_out,capture_before;
  char wire[AC_NAVIGATION_FRAME_BYTES];size_t n=AcNavigation_FormatPose(wire,sizeof(wire),&p);
  memset(&out,0x5a,sizeof(out));before=out;
  for(size_t i=0;i<n-1;i++){char old=wire[i];wire[i]=(char)(wire[i]^1);assert(!AcNavigation_ParsePose(wire,n,&out));assert(!memcmp(&out,&before,sizeof(out)));wire[i]=old;}
  for(size_t length=0;length<n-1;length++)assert(!AcNavigation_ParsePose(wire,length,&out));
  const char *invalid_pose[]={"P1,-0,1,1,10,0,0,0,0,0,0","P1,1,1,1,10,256,0,0,0,68000,200000",
    "P1,4294967296,1,1,10,1,0,0,0,68000,200000","P1,1,1,1,10,1,+1,0,0,68000,200000",
    "P1,1,1,1,10,1,0,0,0,68000,200000,0","P1,1,1,1,10,1,2147483648,0,0,68000,200000"};
  for(unsigned i=0;i<sizeof(invalid_pose)/sizeof(invalid_pose[0]);i++){n=Wire(wire,invalid_pose[i]);assert(!AcNavigation_ParsePose(wire,n,&out));assert(!memcmp(&out,&before,sizeof(out)));}
  memset(&capture_out,0x5a,sizeof(capture_out));capture_before=capture_out;
  n=AcNavigation_FormatCapture(wire,sizeof(wire),&c);wire[7]^=1;
  assert(!AcNavigation_ParseCapture(wire,n,&capture_out));assert(!memcmp(&capture_out,&capture_before,sizeof(capture_out)));
  n=Wire(wire,"W1,1,1,1,1,0,1,1,1,1,0,0,0,151");assert(!AcNavigation_ParseCapture(wire,n,&capture_out));
  n=Wire(wire,"W1,1,1,1,0,1,0,0,0,0,1,0,0,0");assert(!AcNavigation_ParseCapture(wire,n,&capture_out));
  assert(!AcNavigation_ParsePose(NULL,0,&out));assert(!AcNavigation_ParseCapture(NULL,0,&capture_out));
}
static void EmitFixtures(void)
{
  char wire[AC_NAVIGATION_FRAME_BYTES];
  AcNavigationPose p=Pose();
  p.boot_id=91;p.frame_seq=1;p.seq=10;p.time_ms=1000;p.x_mm=1500;p.y_mm=-2000;p.heading_mdeg=90000;
  assert(AcNavigation_FormatPose(wire,sizeof(wire),&p));fputs(wire,stdout);
  AcNavigationCapture c=Capture();
  c.session=71;c.seq=1;c.pressed_ms=2000;c.boot_id=91;c.frame_seq=1;c.pose_seq=10;c.pose_ms=1000;
  c.x_mm=1500;c.y_mm=-2000;c.heading_mdeg=90000;c.pose_age_ms=20;
  assert(AcNavigation_FormatCapture(wire,sizeof(wire),&c));fputs(wire,stdout);
  c.seq=2;c.pressed_ms=2010;c.accepted=0;c.reason=AC_NAV_CAPTURE_STALE;
  c.boot_id=0;c.frame_seq=0;c.pose_seq=0;c.pose_ms=0;c.x_mm=0;c.y_mm=0;c.heading_mdeg=0;c.pose_age_ms=999;
  assert(AcNavigation_FormatCapture(wire,sizeof(wire),&c));fputs(wire,stdout);
  p=Pose();p.wheel_diameter_um=1000000;p.track_um=3000000;
  assert(AcNavigation_FormatPose(wire,sizeof(wire),&p));fputs(wire,stdout);
  c=Capture();assert(AcNavigation_FormatCapture(wire,sizeof(wire),&c));fputs(wire,stdout);
  memset(&p,0,sizeof(p));assert(AcNavigation_FormatPose(wire,sizeof(wire),&p));fputs(wire,stdout);
}
int main(int argc,char **argv)
{
  if(argc==2&&!strcmp(argv[1],"--emit-fixtures")){EmitFixtures();return 0;}
  PoseRoundTrip();CaptureRoundTrip();InvalidDomains();CorruptionAndStrictNumbers();
  puts("navigation protocol tests passed");return 0;
}
