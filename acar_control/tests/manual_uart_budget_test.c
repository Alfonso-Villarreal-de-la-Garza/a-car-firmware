#include "../../shared/AcManualProtocol/src/AcManualProtocol.h"
#include "../../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"
#include "../../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"
#include "../imu_stm32.h"
#include <assert.h>
#include <float.h>
#include <stdio.h>
#include <string.h>

/* Exercise the actual nonblocking report function, without any MCU register
 * definitions or serial access. Only the HAL transmit operation is replaced. */
#define ACAR_MANUAL_DRIVE
#define ACAR_MANUAL_UART_REPORT_TEST
#define MANUAL_UART_STM32_H
#define USART2 NULL
#define HAL_UART_STATE_READY 0U
#define HAL_OK 0
#define HAL_ERROR 1
typedef struct { void *Instance; unsigned gState; } UART_HandleTypeDef;
static unsigned transmit_calls;
static int transmit_result;
static char captured[AC_MANUAL_FRAME_BYTES + AC_TELEMETRY_FRAME_BYTES];
static uint16_t captured_length;
static int HAL_UART_Transmit_IT(UART_HandleTypeDef *handle, uint8_t *bytes, uint16_t length)
{
  ++transmit_calls;
  assert(length < sizeof(captured));
  if (transmit_result != HAL_OK) return transmit_result;
  memcpy(captured, bytes, length); captured[length] = '\0';
  captured_length = length;
  handle->gState = 1U;
  return HAL_OK;
}
#include "../manual_uart_stm32.c"

static void FrameConversion(void)
{
  Bmi088Sample sample = {.timestamp_ms = 1000, .present = true, .configured = true,
      .sample_valid = true, .bias_valid = true, .yaw_valid = true,
      .calibration = BMI088_CALIBRATED, .fault = BMI088_FAULT_NONE,
      .yaw_degrees = 90.0f, .gyro_dps = {0, 0, 1.25f}};
  AcImuFrame frame = ImuStm32_MakeFrame(&sample, 91, 1, 10, 1010);
  assert(AcImu_Valid(&frame) && frame.flags == 31U);
  assert(frame.yaw_mdeg == 90000 && frame.rate_mdps == -1250);
  assert(frame.age_ms == 10U && frame.time_ms == 1000U);
  frame = ImuStm32_MakeFrame(&sample, 0, 1, 11, 1010);
  assert(AcImu_Valid(&frame) && frame.flags == 15U); // Before ESP HELLO.
  frame = ImuStm32_MakeFrame(&sample, 91, 0, 12, 1010);
  assert(AcImu_Valid(&frame) && frame.flags == 15U);
  frame = ImuStm32_MakeFrame(&sample, 91, 1, 13, 1030);
  assert(frame.flags == 31U);
  frame = ImuStm32_MakeFrame(&sample, 91, 1, 14, 1031);
  assert(AcImu_Valid(&frame) && (frame.flags & AC_IMU_FLAG_YAW_VALID) == 0U);
  sample.timestamp_ms = UINT32_MAX - 5U;
  frame = ImuStm32_MakeFrame(&sample, 91, 1, UINT32_MAX, 4U);
  assert(frame.age_ms == 10U && frame.flags == 31U);

  const float bad[] = {NAN, INFINITY, -INFINITY, FLT_MAX, -FLT_MAX, 180.01f, -180.01f};
  for (size_t index = 0; index < sizeof(bad) / sizeof(bad[0]); ++index) {
    sample.yaw_degrees = bad[index];
    frame = ImuStm32_MakeFrame(&sample, 91, 1, (uint32_t)index, 4U);
    assert(AcImu_Valid(&frame));
    assert((frame.flags & (AC_IMU_FLAG_SAMPLE_VALID | AC_IMU_FLAG_YAW_VALID)) == 0U);
    assert(frame.fault == BMI088_FAULT_ARGUMENT && frame.yaw_mdeg == 0 && frame.rate_mdps == 0);
  }
  sample.yaw_degrees = -180.0f;
  sample.gyro_dps[2] = 500.0f;
  frame = ImuStm32_MakeFrame(&sample, 91, 1, 20, 4U);
  assert(AcImu_Valid(&frame) && frame.yaw_mdeg == -180000 && frame.rate_mdps == -500000);
  sample.bias_dps[2] = NAN;
  frame = ImuStm32_MakeFrame(&sample, 91, 1, 21, 4U);
  assert(AcImu_Valid(&frame) && frame.fault == BMI088_FAULT_ARGUMENT);
  sample.bias_dps[2] = -FLT_MAX;
  sample.gyro_dps[2] = FLT_MAX;
  frame = ImuStm32_MakeFrame(&sample, 91, 1, 22, 4U);
  assert(AcImu_Valid(&frame) && frame.fault == BMI088_FAULT_ARGUMENT);
  frame = ImuStm32_MakeFrame(NULL, 91, 1, 23, 4U);
  assert(AcImu_Valid(&frame) && frame.age_ms == UINT32_MAX && frame.flags == 0U);
}

/* Production variants select exactly one auxiliary: P1 or I1. */
int main(void)
{
  FrameConversion();
  char s_wire[AC_MANUAL_FRAME_BYTES],t_wire[AC_TELEMETRY_FRAME_BYTES];
  char d_wire[AC_DIAGNOSTIC_FRAME_BYTES],p_wire[AC_NAVIGATION_FRAME_BYTES];
  char i_wire[AC_IMU_FRAME_BYTES];
  AcManualStatus s; memset(&s,0xff,sizeof(s));
  AcTelemetryWheel t; memset(&t,0,sizeof(t));
  t.seq=UINT32_MAX;t.time=UINT32_MAX;t.wheel=3;t.counts=INT64_MIN;t.ab=3;t.errors=UINT32_MAX;
  t.rpm_milli=INT32_MIN;t.duty_milli=1000;t.cpr_milli=1000000000;t.sign=-1;
  t.ref_milli=INT32_MIN;t.ramp_milli=INT32_MIN;
  t.kp_bits=t.ki_bits=t.kd_bits=UINT32_C(0x7f7fffff);
  t.state=3;t.faults=UINT32_MAX;t.drivers=15;t.valid=15;t.enabled=1;
  AcDiagnostic d;memset(&d,0,sizeof(d));
  d.boot_id=d.reset_flags=d.event_seq=d.event_ms=d.faults=UINT32_MAX;
  d.present=1;d.source=6;d.manual_reason=255;d.drivers=d.bad_feedback=d.no_response=15;
  d.live_drivers=d.current_valid=15;d.recovery_ready=1;
  for(unsigned i=0;i<4;i++){d.ref_milli[i]=d.rpm_milli[i]=INT32_MIN;d.duty_milli[i]=1000;}
  AcNavigationPose p;memset(&p,0,sizeof(p));
  p.boot_id=p.frame_seq=p.seq=p.time_ms=UINT32_MAX;p.valid=1;
  p.x_mm=p.y_mm=-1000000000;p.heading_mdeg=-180000;p.wheel_diameter_um=1000000;p.track_um=3000000;
  AcImuFrame i = {.boot_id=UINT32_MAX,.origin_seq=UINT32_MAX,.seq=UINT32_MAX,
    .time_ms=UINT32_MAX,.age_ms=UINT32_MAX,.flags=15,.calibration=3,.fault=6,
    .yaw_mdeg=-180000,.rate_mdps=-500000};
  size_t a=AcManual_FormatStatus(s_wire,sizeof(s_wire),&s),b=AcTelemetry_FormatWheel(t_wire,sizeof(t_wire),&t);
  size_t c=AcDiagnostic_Format(d_wire,sizeof(d_wire),&d),e=AcNavigation_FormatPose(p_wire,sizeof(p_wire),&p);
  size_t f=AcImu_Format(i_wire,sizeof(i_wire),&i);
  assert(a&&b&&c&&e&&f);
  const size_t tx_buffer=AC_MANUAL_FRAME_BYTES+AC_TELEMETRY_FRAME_BYTES;
  assert(a+b+e<=480U&&a+c+e<=480U);
  assert(a+b+e<tx_buffer&&a+c+e<tx_buffer);
  assert(a+b+f<=480U&&a+c+f<=480U);
  assert(a+b+f<tx_buffer&&a+c+f<tx_buffer);
  assert(a+c+e+f>480U); // Both auxiliaries cannot share the worst-case slot.
  /* At115200baud, 480 bytes in8N1 take41.667ms before the50ms slot. */
  assert((a+b+e)*10000U/115200U<50U&&(a+c+e)*10000U/115200U<50U);
  assert((a+b+f)*10000U/115200U<50U&&(a+c+f)*10000U/115200U<50U);

  link.gState = HAL_UART_STATE_READY;
  assert(!ManualUart_Report(&s,NULL,&d,&p,&i,100));
  assert(transmit_calls == 0U && last_report == 0U);
  assert(ManualUart_Report(&s,NULL,&d,NULL,&i,100));
  assert(transmit_calls == 1U && captured_length == a+c+f && last_report == 100U);
  assert(strncmp(captured,"@S1,",4)==0);
  assert(strstr(captured,"@D1,")==captured+a);
  assert(strstr(captured,"@I1,")==captured+a+c);
  link.gState = HAL_UART_STATE_READY;
  assert(!ManualUart_ReportReady(149));
  assert(ManualUart_ReportReady(150));
  transmit_result = HAL_ERROR;
  assert(!ManualUart_Report(&s,&t,NULL,&p,NULL,150));
  assert(transmit_calls == 2U && last_report == 100U);
  assert(ManualUart_ReportReady(150)); // Failed HAL start consumes no slot.
  transmit_result = HAL_OK;
  assert(ManualUart_Report(&s,&t,NULL,&p,NULL,150));
  assert(transmit_calls == 3U && captured_length == a+b+e && last_report == 150U);
  assert(strstr(captured,"@P1,")==captured+a+b);
  assert(!ManualUart_Report(&s,&t,NULL,NULL,NULL,200)); // HAL still busy.
  assert(transmit_calls == 3U && last_report == 150U);
  link.gState = HAL_UART_STATE_READY;
  i.flags = 31U; // Invalid stale heading must not schedule a malformed packet.
  assert(!ManualUart_Report(&s,&t,NULL,NULL,&i,200));
  assert(transmit_calls == 3U && last_report == 150U);
  printf("UART maximum encoded bytes: S1=%u T1=%u D1=%u P1=%u I1=%u; S+T+P=%u S+D+P=%u S+T+I=%u S+D+I=%u; gate480, buffer%u\n",
    (unsigned)a,(unsigned)b,(unsigned)c,(unsigned)e,(unsigned)f,
    (unsigned)(a+b+e),(unsigned)(a+c+e),(unsigned)(a+b+f),(unsigned)(a+c+f),(unsigned)tx_buffer);
  return 0;
}
