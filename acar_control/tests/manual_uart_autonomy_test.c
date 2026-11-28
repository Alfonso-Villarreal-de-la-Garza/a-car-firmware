#include "../../shared/AcManualProtocol/src/AcManualProtocol.h"
#include "../../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"
#include "../../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"
#include "../../shared/AcImuProtocol/src/AcImuProtocol.h"
#include "../../shared/AcControlProtocol/src/AcControlProtocol.h"
#include "../../shared/AcRouteProtocol/src/AcRouteProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Compile the production nonblocking UART producer. Only HAL startup/state is
 * replaced; all frame validation, CRC formatting and byte budgets are real. */
#define ACAR_MANUAL_DRIVE
#define ACAR_AUTONOMY
#define ACAR_MANUAL_UART_REPORT_TEST
#define MANUAL_UART_STM32_H
#define USART2 NULL
#define HAL_UART_STATE_READY 0U
#define HAL_OK 0
#define HAL_ERROR 1
typedef struct { void *Instance; unsigned gState; } UART_HandleTypeDef;
bool ManualUart_ReportExtended(const AcManualStatus *, const AcTelemetryWheel *,
  const AcDiagnostic *, const AcNavigationPose *, const AcImuFrame *,
  const AcControlAck *, const AcControlNavigation *, uint32_t);
static unsigned transmit_calls;
static int transmit_result;
static char captured[AC_MANUAL_FRAME_BYTES + AC_TELEMETRY_FRAME_BYTES];
static uint16_t captured_length;
static int HAL_UART_Transmit_IT(UART_HandleTypeDef *handle, uint8_t *bytes, uint16_t length)
{
  ++transmit_calls; assert(length <= 480U && length < sizeof(captured));
  if (transmit_result != HAL_OK) return transmit_result;
  memcpy(captured, bytes, length); captured[length] = '\0'; captured_length = length;
  handle->gState = 1U; return HAL_OK;
}
#include "../manual_uart_stm32.c"

static AcManualStatus status;
static AcTelemetryWheel telemetry;
static AcDiagnostic diagnostic;
static AcNavigationPose pose;
static AcImuFrame imu;
static AcControlAck ack;
static AcControlNavigation navigation;
static AcControlPath path;

static void Reset(void)
{
  link.gState = HAL_UART_STATE_READY; last_report = 0;
  transmit_calls = 0; transmit_result = HAL_OK; captured_length = 0; captured[0] = '\0';
}
static void WorstValidFrames(void)
{
  status = (AcManualStatus){UINT32_MAX, UINT32_MAX, AC_MANUAL_FAULT, UINT32_MAX, 15, 19, UINT32_MAX};
  telemetry = (AcTelemetryWheel){.seq=UINT32_MAX,.time=UINT32_MAX,.wheel=3,.counts=INT64_MIN,
    .ab=3,.errors=UINT32_MAX,.rpm_milli=INT32_MIN,.duty_milli=1000,.cpr_milli=1000000000,.sign=-1,
    .ref_milli=INT32_MIN,.ramp_milli=INT32_MIN,.kp_bits=0x7f7fffff,.ki_bits=0x7f7fffff,.kd_bits=0x7f7fffff,
    .state=3,.faults=UINT32_MAX,.drivers=15,.valid=15,.enabled=1};
  diagnostic = (AcDiagnostic){.boot_id=UINT32_MAX,.reset_flags=UINT32_MAX,.event_seq=UINT32_MAX,
    .event_ms=UINT32_MAX,.faults=UINT32_MAX,.present=1,.source=6,.manual_reason=255,
    .drivers=15,.bad_feedback=15,.no_response=15,.live_drivers=15,.current_valid=15,.recovery_ready=1};
  for (unsigned w=0;w<4;w++) { diagnostic.ref_milli[w]=diagnostic.rpm_milli[w]=INT32_MIN; diagnostic.duty_milli[w]=1000; }
  pose = (AcNavigationPose){.boot_id=UINT32_MAX,.frame_seq=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
    .valid=1,.x_mm=-1000000000,.y_mm=-1000000000,.heading_mdeg=-180000,.wheel_diameter_um=1000000,.track_um=3000000};
  imu = (AcImuFrame){.boot_id=UINT32_MAX,.origin_seq=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
    .age_ms=UINT32_MAX,.flags=15,.calibration=3,.fault=6,.yaw_mdeg=-180000,.rate_mdps=-500000};
  ack = (AcControlAck){UINT32_MAX,UINT32_MAX,AC_CONTROL_NAV_START,255,UINT32_MAX,UINT32_MAX};
  navigation = (AcControlNavigation){.boot_id=UINT32_MAX,.frame_seq=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
    .state=AC_CONTROL_NAV_FAULT,.reason=10,.flags=63,.x_mm=-1000000000,.y_mm=-1000000000,.heading_mdeg=-180000,
    .goal_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM,.progress_mm=-(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM,
    .lateral_mm=-(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM,.heading_error_mdeg=-180000,
    .left_rpm_milli=-45000,.right_rpm_milli=-45000,.remaining_mm=-(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM};
  path = (AcControlPath){.boot_id=UINT32_MAX,.frame_seq=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
    .mode=2,.route_token=UINT32_MAX,.count=32,.segment=30,.target_x_mm=-AC_ROUTE_MAX_COORD_MM,.target_y_mm=-AC_ROUTE_MAX_COORD_MM,
    .curvature_milli=-1000000,.progress_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM,
    .remaining_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM,.goal_distance_mm=AC_ROUTE_TELEMETRY_DISTANCE_MM,
    .checksum32=UINT32_MAX,.owner=2,.phase=4,.home_heading_mdeg=-180000};
}
static unsigned Count(char kind)
{
  unsigned count=0; const char *start=captured;
  while (*start) {
    const char *end=strchr(start,'\n'); assert(end); size_t length=(size_t)(end-start)+1U;
    assert(start[0]=='@' && start[2]=='1');
    switch (start[1]) {
      case 'S': { AcManualStatus value; assert(AcManual_ParseStatus(start,length,&value)); break; }
      case 'T': { AcTelemetryWheel value; assert(AcTelemetry_ParseWheel(start,length,&value)); break; }
      case 'D': { AcDiagnostic value; assert(AcDiagnostic_Parse(start,length,&value)); break; }
      case 'P': { AcNavigationPose value; assert(AcNavigation_ParsePose(start,length,&value)); break; }
      case 'I': { AcImuFrame value; assert(AcImu_Parse(start,length,&value)); break; }
      case 'A': { AcControlAck value; assert(AcControl_ParseAck(start,length,&value)); break; }
      case 'N': { AcControlNavigation value; assert(AcControl_ParseNavigation(start,length,&value)); break; }
      case 'Q': { AcControlPath value; assert(AcControl_ParsePath(start,length,&value)); break; }
      case 'R': { AcRouteMeta value; assert(AcRoute_ParseMeta(start,length,&value)); break; }
      case 'V': { AcRouteChunk value; assert(AcRoute_ParseChunk(start,length,&value)); break; }
      case 'W': { AcNavigationCapture value; assert(AcNavigation_ParseCapture(start,length,&value)); break; }
      default: assert(!"Unknown frame in production UART output");
    }
    if (start[1]==kind) count++; start=end+1;
  }
  return count;
}

static void WorstFrameBudgetAndBackoff(void)
{
  char wire[576];
  const size_t s=AcManual_FormatStatus(wire,sizeof(wire),&status);
  const size_t t=AcTelemetry_FormatWheel(wire,sizeof(wire),&telemetry);
  const size_t d=AcDiagnostic_Format(wire,sizeof(wire),&diagnostic);
  const size_t n=AcControl_FormatNavigation(wire,sizeof(wire),&navigation);
  const size_t a=AcControl_FormatAck(wire,sizeof(wire),&ack);
  assert(s&&t&&d&&n&&a&&s+n<=480U&&s+a<=480U);
  printf("Autonomy UART maxima: S=%u T=%u D=%u N=%u A=%u; S+T+N=%u S+D+N=%u; limit480\n",
    (unsigned)s,(unsigned)t,(unsigned)d,(unsigned)n,(unsigned)a,(unsigned)(s+t+n),(unsigned)(s+d+n));
  for (unsigned use_diagnostic=0;use_diagnostic<2;use_diagnostic++) {
    Reset();
    const size_t total=s+(use_diagnostic?d:t)+n;
    const bool sent=ManualUart_ReportExtended(&status,use_diagnostic?NULL:&telemetry,
      use_diagnostic?&diagnostic:NULL,NULL,NULL,NULL,&navigation,100);
    if (!sent) {
      /* A full optional frame must not consume a slot. The bounded fallback
       * keeps S1+N1; the application must use this if its mix exceeds480. */
      assert(total>480U && transmit_calls==0 && last_report==0);
      assert(ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,NULL,&navigation,100));
    }
    if (total<=480U) {
      assert(captured_length==total);
      assert(Count(use_diagnostic?'D':'T')==1);
    }
    assert(Count('S')==1 && Count('N')==1 && Count('A')==0);
    assert(captured_length<=480U && last_report==100U);
    assert((uint32_t)captured_length*10000U/115200U<50U);
  }
  Reset(); assert(ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,NULL,100));
  assert(Count('S')==1 && Count('A')==1 && Count('N')==0 && captured_length==s+a);
}

static void InvalidMixesDoNotSpendSlots(void)
{
  Reset();
  assert(!ManualUart_ReportExtended(&status,&telemetry,NULL,NULL,NULL,&ack,NULL,100));
  assert(!ManualUart_ReportExtended(&status,NULL,&diagnostic,NULL,NULL,&ack,NULL,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,&pose,NULL,&ack,NULL,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,NULL,&imu,&ack,NULL,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,&navigation,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,&pose,NULL,NULL,&navigation,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,NULL,&imu,NULL,&navigation,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,&pose,&imu,NULL,NULL,100));
  assert(transmit_calls==0 && last_report==0);
  AcControlNavigation bad=navigation; bad.reason=11;
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,NULL,&bad,100));
  assert(transmit_calls==0 && last_report==0);
  assert(ManualUart_Report(&status,&telemetry,NULL,&pose,NULL,100));
  assert(Count('S')==1 && Count('T')==1 && Count('P')==1 && Count('N')==0);
}

static void BusyFailureSlotAndWrap(void)
{
  Reset(); assert(!ManualUart_ReportReady(49)); assert(ManualUart_ReportReady(50));
  assert(ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,NULL,100));
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,NULL,&navigation,150));
  assert(transmit_calls==1 && last_report==100);
  link.gState=HAL_UART_STATE_READY; assert(!ManualUart_ReportReady(149)); assert(ManualUart_ReportReady(150));
  transmit_result=HAL_ERROR;
  assert(!ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,NULL,&navigation,150));
  assert(transmit_calls==2 && last_report==100 && ManualUart_ReportReady(150));
  transmit_result=HAL_OK;
  assert(ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,NULL,&navigation,150));
  assert(Count('N')==1 && last_report==150 && transmit_calls==3);
  link.gState=HAL_UART_STATE_READY; last_report=UINT32_MAX-24U;
  assert(!ManualUart_ReportReady(24)); assert(ManualUart_ReportReady(25));
  assert(ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,NULL,25));
  assert(last_report==25 && Count('A')==1);
}

static void BoundedAckPressureCapacity(void)
{
  /* Capacity test for the application's policy: an ACK is due no more than
   * every100ms; alternate50ms slots carry rotating P1/I1/N1. This drives the
   * real producer but does not claim to execute main.c's scheduling branches. */
  Reset(); uint32_t ack_sent=0, last_nav=0, max_nav_gap=0; unsigned slot=0, nav_count=0, ack_count=0;
  for (uint32_t now=100;now<=2200;now+=50) {
    link.gState=HAL_UART_STATE_READY;
    bool sent;
    if (now<=2000U && now-ack_sent>=100U) {
      sent=ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,NULL,now);
      if (sent) { ack_sent=now; ack_count++; assert(Count('A')==1); }
    } else {
      sent=ManualUart_ReportExtended(&status,NULL,NULL,slot==0?&pose:NULL,slot==1?&imu:NULL,NULL,slot==2?&navigation:NULL,now);
      if (sent) {
        if (slot==2) {
          assert(Count('N')==1); if(last_nav&&now-last_nav>max_nav_gap)max_nav_gap=now-last_nav;
          last_nav=now; nav_count++;
        }
        slot=(slot+1U)%3U;
      }
    }
    assert(sent && captured_length<=480U);
  }
  assert(ack_count==20U && nav_count>=6U && max_nav_gap<=300U);
  printf("Bounded ACK pressure capacity: %u ACKs, %u N1 reports, largest N1 gap%ums\n",ack_count,nav_count,max_nav_gap);
}
static void PathCoherenceBudgetAndFailure(void)
{
  char wire[576];
  size_t s=AcManual_FormatStatus(wire,sizeof(wire),&status);
  size_t n=AcControl_FormatNavigation(wire,sizeof(wire),&navigation);
  size_t q=AcControl_FormatPath(wire,sizeof(wire),&path);
  assert(s&&n&&q&&s+n+q<=480U);
  for(unsigned use_diagnostic=0;use_diagnostic<2;use_diagnostic++){
    Reset(); bool included=true;
    assert(ManualUart_ReportPath(&status,use_diagnostic?NULL:&telemetry,
      use_diagnostic?&diagnostic:NULL,&navigation,&path,100,&included));
    assert(Count('S')==1&&Count('N')==1&&Count('Q')==1&&captured_length<=480U);
    size_t optional=use_diagnostic?AcDiagnostic_Format(wire,sizeof(wire),&diagnostic):
      AcTelemetry_FormatWheel(wire,sizeof(wire),&telemetry);
    assert(included==(s+n+q+optional<=480U));
    assert(Count(use_diagnostic?'D':'T')==(included?1U:0U));
  }
  for(unsigned field=0;field<4;field++){
    Reset(); AcControlPath bad=path;
    if(field==0)bad.boot_id--;if(field==1)bad.frame_seq--;
    if(field==2)bad.seq--;if(field==3)bad.time_ms--;
    assert(!ManualUart_ReportPath(&status,NULL,NULL,&navigation,&bad,100,NULL));
    assert(transmit_calls==0&&last_report==0);
  }
  Reset(); bool included=true; transmit_result=HAL_ERROR;
  assert(!ManualUart_ReportPath(&status,NULL,NULL,&navigation,&path,100,&included));
  assert(!included&&last_report==0&&ManualUart_ReportReady(100));
  transmit_result=HAL_OK;
  assert(ManualUart_ReportPath(&status,NULL,NULL,&navigation,&path,100,&included));
  assert(!included&&last_report==100&&captured_length==s+n+q);
  printf("Path UART maxima: S+N+Q=%u bytes; optional frames deferred above480\n",(unsigned)(s+n+q));
}
static void PathAckPressureCapacity(void)
{
  /* Exercise the production50ms rotation with500ms ACK backoff. N1/Q1 must
   * stay coherent and below the600ms command freshness bound under pressure. */
  Reset();uint32_t ack_sent=0,last_path=0,max_gap=0;unsigned slot=0,path_count=0;
  for(uint32_t now=100;now<=2200;now+=50){
    link.gState=HAL_UART_STATE_READY;bool sent;
    if(now<=2000U&&now-ack_sent>=500U){
      sent=ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,NULL,now);
      if(sent)ack_sent=now;
    }else{
      if(slot==2){
        sent=ManualUart_ReportPath(&status,&telemetry,NULL,&navigation,&path,now,NULL);
        assert(Count('N')==1&&Count('Q')==1);
        if(last_path&&now-last_path>max_gap)max_gap=now-last_path;
        last_path=now;path_count++;
      }else sent=ManualUart_ReportExtended(&status,NULL,NULL,slot==0?&pose:NULL,
        slot==1?&imu:NULL,NULL,NULL,now);
      if(sent)slot=(slot+1U)%3U;
    }
    assert(sent&&captured_length<=480U);
  }
  assert(path_count>=12U&&max_gap<=200U);
  printf("Path ACK pressure capacity: %u coherent N1/Q1 pairs, largest gap%ums\n",path_count,max_gap);
}
static void OnboardRouteBudgetAndFailure(void)
{
  const AcRouteMeta meta={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,
    UINT32_MAX,32,-180000,AC_ROUTE_HOME_VALID,UINT32_MAX};
  AcRouteChunk chunk={.boot_id=UINT32_MAX,.frame_seq=UINT32_MAX,.car_session=UINT32_MAX,
    .revision=UINT32_MAX,.part_index=3,.part_count=4,.point_offset=24,.point_count=8};
  for(unsigned i=0;i<8;i++){chunk.x_mm[i]=-AC_ROUTE_MAX_COORD_MM;chunk.y_mm[i]=-AC_ROUTE_MAX_COORD_MM;}
  const AcNavigationCapture capture={.session=UINT32_MAX,.seq=UINT32_MAX,.pressed_ms=UINT32_MAX,
    .accepted=1,.reason=0,.boot_id=UINT32_MAX,.frame_seq=UINT32_MAX,.pose_seq=UINT32_MAX,
    .pose_ms=UINT32_MAX,.x_mm=-AC_ROUTE_MAX_COORD_MM,.y_mm=-AC_ROUTE_MAX_COORD_MM,.heading_mdeg=-180000,.pose_age_ms=30};
  char wire[576];
  const size_t sizes[]={AcRoute_FormatMeta(wire,sizeof(wire),&meta),
    AcRoute_FormatChunk(wire,sizeof(wire),&chunk),AcNavigation_FormatCapture(wire,sizeof(wire),&capture)};
  const size_t status_size=AcManual_FormatStatus(wire,sizeof(wire),&status);
  for(unsigned kind=0;kind<3;kind++)for(unsigned optional_kind=0;optional_kind<3;optional_kind++){
    Reset();bool included=true;
    assert(sizes[kind]&&status_size+sizes[kind]<=480U);
    assert(ManualUart_ReportRoute(&status,optional_kind==1?&telemetry:NULL,
      optional_kind==2?&diagnostic:NULL,kind==0?&meta:NULL,kind==1?&chunk:NULL,
      kind==2?&capture:NULL,100,&included));
    assert(Count('S')==1&&Count(kind==0?'R':kind==1?'V':'W')==1&&captured_length<=480U);
    size_t optional=optional_kind==1?AcTelemetry_FormatWheel(wire,sizeof(wire),&telemetry):
      optional_kind==2?AcDiagnostic_Format(wire,sizeof(wire),&diagnostic):0;
    assert(included==(optional!=0&&status_size+sizes[kind]+optional<=480U));
  }
  Reset();
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,NULL,NULL,NULL,100,NULL));
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,&meta,NULL,&capture,100,NULL));
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,NULL,&chunk,&capture,100,NULL));
  assert(!ManualUart_ReportRoute(&status,&telemetry,&diagnostic,&meta,NULL,NULL,100,NULL));
  AcRouteMeta other=meta;other.car_session--;
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,&other,NULL,NULL,100,NULL));
  other=meta;other.count=33;
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,&other,NULL,NULL,100,NULL));
  assert(transmit_calls==0&&last_report==0);
  transmit_result=HAL_ERROR;bool included=true;
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,&meta,NULL,NULL,100,&included));
  assert(!included&&last_report==0&&ManualUart_ReportReady(100));
  transmit_result=HAL_OK;
  assert(ManualUart_ReportRoute(&status,NULL,NULL,&meta,NULL,NULL,100,&included));
  assert(Count('R')==1&&last_report==100&&!included);
  Reset();included=true;
  assert(ManualUart_ReportRoute(&status,&telemetry,NULL,&meta,&chunk,NULL,100,&included));
  assert(Count('S')==1&&Count('R')==1&&Count('V')==1&&captured_length<=480U);
  const size_t wheel_size=AcTelemetry_FormatWheel(wire,sizeof(wire),&telemetry);
  assert(included==(status_size+sizes[0]+sizes[1]+wheel_size<=480U));
  Reset();AcRouteChunk different=chunk;different.revision--;
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,&meta,&different,NULL,100,NULL));
  different=chunk;different.point_count=7;
  assert(!ManualUart_ReportRoute(&status,NULL,NULL,&meta,&different,NULL,100,NULL));
  assert(transmit_calls==0&&last_report==0);
  printf("Onboard route UART: R1=%u V1=%u W1=%u; every mix bounded to480 bytes\n",
    (unsigned)sizes[0],(unsigned)sizes[1],(unsigned)sizes[2]);
}
int main(void)
{
  WorstValidFrames(); WorstFrameBudgetAndBackoff(); InvalidMixesDoNotSpendSlots();
  BusyFailureSlotAndWrap(); BoundedAckPressureCapacity(); PathCoherenceBudgetAndFailure();
  PathAckPressureCapacity();
  OnboardRouteBudgetAndFailure();
  puts("autonomy UART production-report tests passed"); return 0;
}
