#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "AcControlProtocol.h"

static void HeadingProtocol(void) {
  AcControlHeading h = {UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,1,
      -180000,180000,-500000,-1000,1000,0,0,0,1}, parsed;
  h.kp_bits=AcControl_FloatBits(10.0f); h.ki_bits=h.kd_bits=AcControl_FloatBits(3.0f);
  char wire[AC_CONTROL_HEADING_BYTES];
  size_t n=AcControl_FormatHeading(wire,sizeof(wire),&h);
  assert(n && n<=128U && AcControl_ParseHeading(wire,n,&parsed));
  assert(memcmp(&h,&parsed,sizeof(h))==0);
  assert(!AcControl_ParseHeading(wire,n-1U-5U,&parsed));
  assert(!AcControl_ParseHeading(wire,AC_CONTROL_HEADING_BYTES,&parsed));
  assert(AcControl_FormatHeading(wire,10U,&h)==0);
  n=AcControl_FormatHeading(wire,sizeof(wire),&h); wire[5]^=1;
  assert(!AcControl_ParseHeading(wire,n,&parsed));
  AcControlHeading bad=h;
  bad.target_mdeg=-180001; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.error_mdeg=180001; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.rate_mdps=500001; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.omega_mrad_s=-1001; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.integral_mrad_s=1001; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.mode=2; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.settled=2; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.boot_id=0; assert(!AcControl_ValidHeading(&bad));
  bad=h; bad.frame_seq=0; assert(!AcControl_ValidHeading(&bad));
  const uint32_t invalid[]={UINT32_C(0x80000000),UINT32_C(0xbf800000),
      UINT32_C(0x7f800000),UINT32_C(0x7fc00001)};
  for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
    bad=h;bad.kp_bits=invalid[i];assert(!AcControl_ValidHeading(&bad));
    bad=h;bad.ki_bits=invalid[i];assert(!AcControl_ValidHeading(&bad));
    bad=h;bad.kd_bits=invalid[i];assert(!AcControl_ValidHeading(&bad));
  }
  assert(!AcControl_HeadingGainsAllowed(AcControl_FloatBits(10.001f),0,0));
  assert(!AcControl_HeadingGainsAllowed(AcControl_FloatBits(1),AcControl_FloatBits(3.001f),0));
  assert(!AcControl_HeadingGainsAllowed(AcControl_FloatBits(1),0,AcControl_FloatBits(3.001f)));
  assert(AcControl_HeadingGainsAllowed(AcControl_FloatBits(.001f),0,0));
  assert(!AcControl_HeadingGainsAllowed(AcControl_FloatBits(.000999f),0,0));
  assert(!AcControl_HeadingGainsAllowed(0,0,0));
  const uint32_t angles[]={0U,180000U,360000U};
  for(unsigned i=0;i<3;++i) {
    AcControlCommand c={1,2,3,4,5,AC_CONTROL_HEADING_START,0,angles[i],0,0}, got;
    n=AcControl_FormatCommand(wire,sizeof(wire),&c);
    assert(n && AcControl_ParseCommand(wire,n,&got));
    assert((int32_t)got.a-180000==(int32_t)angles[i]-180000);
    c.wheel=1;assert(!AcControl_ValidCommand(&c));
  }
  for(uint32_t op=AC_CONTROL_HEADING_START;op<=AC_CONTROL_HEADING_PID;++op) {
    AcControlAck a={1,2,op,AC_CONTROL_OK,4,0}, got;
    n=AcControl_FormatAck(wire,sizeof(wire),&a);
    assert(n && AcControl_ParseAck(wire,n,&got) && got.op==op);
  }
  AcControlCommand c={1,2,3,4,5,9,0,0,0,0}; assert(!AcControl_ValidCommand(&c));
}

int main(void) {
  HeadingProtocol();
  char line[AC_CONTROL_FRAME_BYTES], changed[AC_CONTROL_FRAME_BYTES];
  AcControlCommand c = {1, 2, 3, 4, UINT32_MAX, AC_CONTROL_PID, 3,
      0, UINT32_MAX, UINT32_MAX}, parsed;
  c.a = AcControl_FloatBits(0.125f);
  size_t n = AcControl_FormatCommand(line, sizeof(line), &c);
  assert(n && n < AC_CONTROL_FRAME_BYTES && AcControl_ParseCommand(line, n, &parsed));
  assert(memcmp(&c, &parsed, sizeof(c)) == 0);
  assert(AcControl_BitsFloat(parsed.a) == 0.125f);
  assert(AcControl_FiniteFloatBits(parsed.a));
  assert(!AcControl_FiniteFloatBits(UINT32_C(0x7f800000)));
  assert(!AcControl_FiniteFloatBits(UINT32_C(0x7fc00001)));
  assert(!AcControl_ParseCommand(line, n - 3U, &parsed));
  memcpy(changed, line, n); changed[5] ^= 1;
  assert(!AcControl_ParseCommand(changed, n, &parsed));
  assert(!AcControl_ParseCommand(line, AC_CONTROL_FRAME_BYTES, &parsed));
  assert(AcControl_FormatCommand(changed, 8U, &c) == 0U);
  c.client_session = 0; assert(!AcControl_ValidCommand(&c)); c.client_session = 1;
  c.wheel = 4; assert(!AcControl_ValidCommand(&c)); c.wheel = 0;
  for (uint32_t op = 2; op <= 6; ++op) {
    c.op = op; c.a = 1000; c.b = 100; c.c = 0;
    n = AcControl_FormatCommand(line, sizeof(line), &c);
    assert(n && AcControl_ParseCommand(line, n, &parsed));
  }
  assert(AcControl_SequenceNewer(0, UINT32_MAX));
  assert(!AcControl_SequenceNewer(9, 9));
  assert(!AcControl_SequenceNewer(UINT32_C(0x80000000), 0));
  AcControlAck ack = {1, 2, AC_CONTROL_STOP, AC_CONTROL_OK, UINT32_MAX, 0}, got;
  n = AcControl_FormatAck(line, sizeof(line), &ack);
  assert(n && AcControl_ParseAck(line, n, &got));
  assert(memcmp(&ack, &got, sizeof(ack)) == 0);
  AcControlAck maximum_ack={UINT32_MAX,UINT32_MAX,AC_CONTROL_HEADING_PID,255,UINT32_MAX,UINT32_MAX};
  assert(AcControl_FormatAck(changed,sizeof(changed),&maximum_ack)<=80U);
  assert(!AcControl_ParseCommand(line, n, &parsed));
  assert(!AcControl_ParseAck("@A1,1,2,3,0,4,0*0000\n", 24U, &got));
  AcControlNavigation nav = {UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,
      AC_CONTROL_NAV_RUNNING,10,63,-1000000000,1000000000,-180000,1000,
      INT32_MIN,INT32_MAX,180000,-45000,45000,INT32_MIN}, nav_got;
  char navigation[AC_CONTROL_NAVIGATION_BYTES];
  n = AcControl_FormatNavigation(navigation,sizeof(navigation),&nav);
  assert(n && n<=160U && AcControl_ParseNavigation(navigation,n,&nav_got));
  assert(memcmp(&nav,&nav_got,sizeof(nav)) == 0);
  navigation[8] ^= 1;
  assert(!AcControl_ParseNavigation(navigation,n,&nav_got));
  nav.flags = 64; assert(!AcControl_ValidNavigation(&nav)); nav.flags = 63;
  nav.left_rpm_milli = 45001; assert(!AcControl_ValidNavigation(&nav));
  puts("remote control CRC/fields/range/float-bit/sequence tests passed");
  return 0;
}
