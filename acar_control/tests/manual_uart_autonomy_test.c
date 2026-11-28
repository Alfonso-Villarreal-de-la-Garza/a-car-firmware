#include "../../shared/AcManualProtocol/src/AcManualProtocol.h"
#include "../../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"
#include "../../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"
#include "../../shared/AcImuProtocol/src/AcImuProtocol.h"
#include "../../shared/AcControlProtocol/src/AcControlProtocol.h"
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
static AcControlHeading heading;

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
    .goal_mm=1000,.progress_mm=INT32_MIN,.lateral_mm=INT32_MIN,.heading_error_mdeg=-180000,
    .left_rpm_milli=-45000,.right_rpm_milli=-45000,.remaining_mm=INT32_MIN};
  heading = (AcControlHeading){.boot_id=UINT32_MAX,.frame_seq=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
    .mode=1,.target_mdeg=-180000,.error_mdeg=-180000,.rate_mdps=-500000,
    .omega_mrad_s=-1000,.integral_mrad_s=-1000,
    .kp_bits=AcControl_FloatBits(10),.ki_bits=AcControl_FloatBits(3),
    .kd_bits=AcControl_FloatBits(3),.settled=1};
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
      case 'H': { AcControlHeading value; assert(AcControl_ParseHeading(start,length,&value)); break; }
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
static void HeadingBudgetAndCadence(void)
{
  Reset(); bool included=true;
  assert(ManualUart_ReportHeading(&status,&telemetry,NULL,&navigation,&heading,100,&included));
  assert(!included && Count('S')==1 && Count('N')==1 && Count('H')==1 && Count('T')==0);
  assert(captured_length<=480 && last_report==100);
  link.gState=HAL_UART_STATE_READY;
  assert(ManualUart_ReportHeading(&status,NULL,&diagnostic,&navigation,&heading,150,&included));
  assert(!included && Count('N')==1 && Count('H')==1 && Count('D')==0);
  /* Short normal wheel frames fit; no source epoch is split across slots. */
  AcManualStatus normal_status={1,2,AC_MANUAL_DISARMED,0,0,0,1};
  AcTelemetryWheel normal=telemetry;
  normal.seq=1;normal.time=10;normal.counts=0;normal.errors=0;normal.rpm_milli=0;
  normal.ref_milli=normal.ramp_milli=0;normal.faults=0;
  normal.kp_bits=AcControl_FloatBits(.002f);normal.ki_bits=AcControl_FloatBits(.003f);
  normal.kd_bits=0;
  AcControlNavigation n=navigation;n.boot_id=n.frame_seq=n.seq=n.time_ms=1;
  n.x_mm=n.y_mm=n.progress_mm=n.lateral_mm=n.heading_error_mdeg=n.remaining_mm=0;
  AcControlHeading h=heading;h.boot_id=h.frame_seq=h.seq=h.time_ms=1;
  h.target_mdeg=h.error_mdeg=h.rate_mdps=h.omega_mrad_s=h.integral_mrad_s=0;
  Reset();
  assert(ManualUart_ReportHeading(&normal_status,&normal,NULL,&n,&h,100,&included));
  assert(included && Count('T')==1 && Count('N')==1 && Count('H')==1);
  Reset();h.seq++;
  assert(!ManualUart_ReportHeading(&normal_status,NULL,NULL,&n,&h,100,&included));
  assert(!included && !transmit_calls && last_report==0);h.seq--;
  assert(!ManualUart_ReportHeading(&normal_status,&normal,&diagnostic,&n,&h,100,&included));
  assert(!ManualUart_ReportHeading(&normal_status,NULL,NULL,&n,NULL,100,&included));
  assert(!transmit_calls && last_report==0);
  transmit_result=HAL_ERROR;
  assert(!ManualUart_ReportHeading(&normal_status,NULL,NULL,&n,&h,100,&included));
  assert(!included && last_report==0);transmit_result=HAL_OK;
  assert(ManualUart_ReportHeading(&normal_status,NULL,NULL,&n,&h,100,&included));
  assert(!included && Count('N')==1 && Count('H')==1);
  /* Follow the production rotating auxiliary policy, with retained ACK slots
     every500ms: H1 must not add a fourth slot or starve fresh N1 context. */
  Reset();unsigned slot=0,pairs=0;uint32_t last_pair=0,max_gap=0;
  for(uint32_t now=100;now<=2200;now+=50){
    link.gState=HAL_UART_STATE_READY;
    if(now%500U==0)assert(ManualUart_ReportExtended(&status,NULL,NULL,NULL,NULL,&ack,NULL,now));
    else {
      bool sent=slot==2 ? ManualUart_ReportHeading(&status,NULL,NULL,&navigation,&heading,now,&included) :
        ManualUart_ReportExtended(&status,NULL,NULL,slot==0?&pose:NULL,slot==1?&imu:NULL,NULL,NULL,now);
      assert(sent);
      if(slot==2){assert(Count('N')==1&&Count('H')==1);pairs++;
        if(last_pair&&now-last_pair>max_gap)max_gap=now-last_pair;last_pair=now;}
      slot=(slot+1U)%3U;
    }
    assert(captured_length<=480U);
  }
  assert(pairs>=12 && max_gap<=200U);
  printf("Heading UART: %u coherent N1/H1 pairs; maximum gap%ums; 480-byte ceiling retained\n",pairs,max_gap);
}
int main(void)
{
  WorstValidFrames(); WorstFrameBudgetAndBackoff(); InvalidMixesDoNotSpendSlots();
  BusyFailureSlotAndWrap(); BoundedAckPressureCapacity(); HeadingBudgetAndCadence();
  puts("autonomy UART production-report tests passed"); return 0;
}
