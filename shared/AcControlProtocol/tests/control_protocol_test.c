#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "AcControlProtocol.h"

int main(void) {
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
  assert(!AcControl_ParseCommand(line, n, &parsed));
  assert(!AcControl_ParseAck("@A1,1,2,3,0,4,0*0000\n", 24U, &got));
  AcControlNavigation nav = {UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,
      AC_CONTROL_NAV_RUNNING,10,63,-1000000000,1000000000,-180000,1000,
      INT32_MIN,INT32_MAX,180000,-45000,45000,INT32_MIN}, nav_got;
  char navigation[AC_CONTROL_NAVIGATION_BYTES];
  n = AcControl_FormatNavigation(navigation,sizeof(navigation),&nav);
  assert(n && AcControl_ParseNavigation(navigation,n,&nav_got));
  assert(memcmp(&nav,&nav_got,sizeof(nav)) == 0);
  navigation[8] ^= 1;
  assert(!AcControl_ParseNavigation(navigation,n,&nav_got));
  nav.flags = 64; assert(!AcControl_ValidNavigation(&nav)); nav.flags = 63;
  nav.left_rpm_milli = 45001; assert(!AcControl_ValidNavigation(&nav));
  puts("remote control CRC/fields/range/float-bit/sequence tests passed");
  return 0;
}
