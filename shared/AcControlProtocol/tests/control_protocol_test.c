#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "AcControlProtocol.h"

static void TestPathWire(void) {
  assert(AC_ROUTE_TELEMETRY_DISTANCE_MM==400000U);
  assert(AC_ROUTE_MAX_TAUGHT_LENGTH_MM==200000U && AC_ROUTE_MAX_DIRECT_RETURN_MM==100000U);
  char line[256]; AcControlCommand parsed;
  AcControlCommand c={1,2,3,4,5,AC_CONTROL_PATH_BEGIN,0,2,99,1};
  const uint32_t args[][4]={{7,2,99,1},{8,0,6000,31},{9,120,500,99},
    {10,99,32,UINT32_MAX},{11,99,1,0},{12,360000,99,0},{13,0,0,0}};
  for (size_t i=0;i<sizeof(args)/sizeof(args[0]);++i) {
    c.op=args[i][0];c.a=args[i][1];c.b=args[i][2];c.c=args[i][3];
    size_t n=AcControl_FormatCommand(line,sizeof(line),&c);
    assert(n && AcControl_ParseCommand(line,n,&parsed));
    assert(memcmp(&c,&parsed,sizeof(c))==0);
    c.wheel=1;assert(!AcControl_ValidCommand(&c));c.wheel=0;
  }
  c.op=7;c.a=1;c.b=99;c.c=1;assert(!AcControl_ValidCommand(&c));
  c.a=33;assert(!AcControl_ValidCommand(&c));c.a=2;c.b=0;assert(!AcControl_ValidCommand(&c));
  c.b=1;c.c=0;assert(!AcControl_ValidCommand(&c));
  c.op=8;c.a=6001;c.b=0;c.c=0;assert(!AcControl_ValidCommand(&c));
  c.a=0;c.c=32;assert(!AcControl_ValidCommand(&c));
  c.op=9;c.a=19;c.b=100;c.c=1;assert(!AcControl_ValidCommand(&c));
  c.a=121;assert(!AcControl_ValidCommand(&c));c.a=250;assert(!AcControl_ValidCommand(&c));
  c.a=20;c.b=99;assert(!AcControl_ValidCommand(&c));
  c.b=501;assert(!AcControl_ValidCommand(&c));c.b=100;c.c=0;assert(!AcControl_ValidCommand(&c));
  c.op=11;c.a=c.b=1;c.c=1;assert(!AcControl_ValidCommand(&c));
  c.op=12;c.a=360001;c.b=1;c.c=0;assert(!AcControl_ValidCommand(&c));
  c.op=13;c.a=1;c.b=c.c=0;assert(!AcControl_ValidCommand(&c));
  uint32_t hash=AcControl_PathChecksumBegin(1,99,2,80,200,0);
  hash=AcControl_PathChecksumPoint(hash,0,0);hash=AcControl_PathChecksumPoint(hash,1000,0);
  assert(hash==UINT32_C(1383491156));
  assert(AcControl_PathChecksumBegin(1,99,2,80,200,-180000)!=
      AcControl_PathChecksumBegin(1,99,2,80,200,0));
  AcControlPath q={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,2,UINT32_MAX,32,31,
      -AC_ROUTE_MAX_COORD_MM,-AC_ROUTE_MAX_COORD_MM,-1000000,
      AC_ROUTE_TELEMETRY_DISTANCE_MM,AC_ROUTE_TELEMETRY_DISTANCE_MM,AC_ROUTE_TELEMETRY_DISTANCE_MM,UINT32_MAX,2,7,-180000}, got;
  size_t n=AcControl_FormatPath(line,sizeof(line),&q);
  assert(n && n<=AC_CONTROL_PATH_WIRE_BOUND && AcControl_ParsePath(line,n,&got));
  assert(memcmp(&q,&got,sizeof(q))==0);
  printf("Q1 worst valid frame: %zu bytes (bound %u)\n",n,AC_CONTROL_PATH_WIRE_BOUND);
  assert(AcControl_FormatPath(line,12,&q)==0);
  n=AcControl_FormatPath(line,sizeof(line),&q);line[10]^=1;
  assert(!AcControl_ParsePath(line,n,&got));
  q.home_heading_mdeg=-180001;assert(!AcControl_ValidPath(&q));q.home_heading_mdeg=180000;
  q.phase=8;assert(!AcControl_ValidPath(&q));q.phase=7;
  q.owner=3;assert(!AcControl_ValidPath(&q));q.owner=1;
  q.mode=1;assert(!AcControl_ValidPath(&q));q.owner=0;assert(AcControl_ValidPath(&q));
  q.progress_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM+1U;assert(!AcControl_ValidPath(&q));q.progress_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM;
  q.target_x_mm=AC_ROUTE_MAX_COORD_MM+1;assert(!AcControl_ValidPath(&q));q.target_x_mm=-AC_ROUTE_MAX_COORD_MM;
  q.target_y_mm=-AC_ROUTE_MAX_COORD_MM-1;assert(!AcControl_ValidPath(&q));q.target_y_mm=AC_ROUTE_MAX_COORD_MM;
  q.curvature_milli=1000001;assert(!AcControl_ValidPath(&q));
}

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
      AC_CONTROL_NAV_RUNNING,10,63,-1000000000,1000000000,-180000,AC_ROUTE_TELEMETRY_DISTANCE_MM,
      -(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM,(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM,180000,-264000,264000,
      -(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM}, nav_got;
  char navigation[AC_CONTROL_NAVIGATION_BYTES];
  n = AcControl_FormatNavigation(navigation,sizeof(navigation),&nav);
  assert(n && AcControl_ParseNavigation(navigation,n,&nav_got));
  assert(n<=160U);printf("N1 worst valid frame: %zu bytes (bound 160)\n",n);
  assert(memcmp(&nav,&nav_got,sizeof(nav)) == 0);
  nav.goal_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM+1U;assert(!AcControl_ValidNavigation(&nav));nav.goal_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM;
  nav.progress_mm=-(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM-1;assert(!AcControl_ValidNavigation(&nav));nav.progress_mm=0;
  nav.remaining_mm=(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM+1;assert(!AcControl_ValidNavigation(&nav));nav.remaining_mm=0;
  nav.lateral_mm=-(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM-1;assert(!AcControl_ValidNavigation(&nav));nav.lateral_mm=0;
  navigation[8] ^= 1;
  assert(!AcControl_ParseNavigation(navigation,n,&nav_got));
  nav.flags = 64; assert(!AcControl_ValidNavigation(&nav)); nav.flags = 63;
  assert(AC_CONTROL_NAV_RPM_MILLI_MAX == 264000);
  nav.left_rpm_milli = 264001; assert(!AcControl_ValidNavigation(&nav));
  nav.left_rpm_milli = -264001; assert(!AcControl_ValidNavigation(&nav));
  nav.left_rpm_milli = 264000; nav.right_rpm_milli = -264000;
  assert(AcControl_ValidNavigation(&nav));
  n = AcControl_FormatNavigation(navigation,sizeof(navigation),&nav);
  assert(n && AcControl_ParseNavigation(navigation,n,&nav_got));
  assert(nav_got.left_rpm_milli == 264000 && nav_got.right_rpm_milli == -264000);
  for (const char *reference = strstr(navigation,"264000"); reference;
       reference = strstr(reference + 6,"264000")) {
    char out_of_range[AC_CONTROL_NAVIGATION_BYTES];
    memcpy(out_of_range,navigation,n + 1U);
    out_of_range[(size_t)(reference - navigation) + 5U] = '1';
    assert(AcControl_Finish(out_of_range,sizeof(out_of_range),(int)n - 6) == n);
    assert(!AcControl_ParseNavigation(out_of_range,n,&nav_got));
  }
  /* The N1 observation ceiling must not change the legacy C1 PATH_CFG ceiling. */
  c.op = AC_CONTROL_PATH_CONFIG; c.a = 264; c.b = 200; c.c = 99;
  assert(!AcControl_ValidCommand(&c));
  nav.right_rpm_milli = 264001; assert(!AcControl_ValidNavigation(&nav));
  assert(!AcControl_FormatNavigation(navigation,sizeof(navigation),&nav));
  nav.right_rpm_milli = -264001; assert(!AcControl_ValidNavigation(&nav));
  nav.right_rpm_milli = INT32_MIN; assert(!AcControl_ValidNavigation(&nav));
  nav.right_rpm_milli = INT32_MAX; assert(!AcControl_ValidNavigation(&nav));
  ack=(AcControlAck){UINT32_MAX,UINT32_MAX,13,255,UINT32_MAX,UINT32_MAX};
  n=AcControl_FormatAck(line,sizeof(line),&ack);assert(n && n<=80U);
  printf("A1 worst valid frame: %zu bytes (bound 80)\n",n);
  TestPathWire();
  puts("remote control CRC/fields/range/float-bit/sequence tests passed");
  return 0;
}
