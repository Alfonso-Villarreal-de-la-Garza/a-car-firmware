#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../../shared/AcManualProtocol/src/AcManualProtocol.h"
#include "../../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"
#include "../../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"
#include "../imu_stm32.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Actual TIMED producer, replacing only HAL transmit. The separate legacy
 * suite retains its original 576-byte harness and 115200/480-byte behavior. */
#define ACAR_LIDAR_TIMED_STREAM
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
static char captured[1401];
static uint16_t captured_length;
static int HAL_UART_Transmit_IT(UART_HandleTypeDef *handle,uint8_t *bytes,uint16_t length)
{
  ++transmit_calls;
  assert(length<sizeof(captured));
  if(transmit_result!=HAL_OK)return transmit_result;
  memcpy(captured,bytes,length);captured[length]='\0';captured_length=length;
  handle->gState=1U;return HAL_OK;
}
#include "../manual_uart_stm32.c"

static AcLidarCloud MaximumCloud(void)
{
  AcLidarCloud cloud={.boot_id=UINT32_MAX,.probe=UINT32_MAX,.seq=UINT32_MAX,
      .time_ms=UINT32_MAX,.duration_ms=1000U};
  for(unsigned n=0;n<180U;++n)cloud.bins[n]=UINT16_MAX;
  assert(AcLidar_ValidCloud(&cloud));return cloud;
}
static void StartReady(void) { link.gState=HAL_UART_STATE_READY;transmit_result=HAL_OK; }

int main(void)
{
  assert(MANUAL_UART_BAUD_RATE==460800U);
  assert(MANUAL_UART_LIDAR_BURST_MAX_BYTES==1400U && sizeof(transmitting)==1401U);
  assert(MANUAL_UART_LIDAR_BURST_MAX_BYTES*10000U<MANUAL_UART_BAUD_RATE*50U);
  AcManualStatus s;memset(&s,0xff,sizeof(s));
  AcTelemetryWheel t={.seq=1,.time=1,.cpr_milli=1132100,.sign=1,.valid=15};
  AcLidarCloud cloud=MaximumCloud(),unchanged=cloud;
  char expected[1401];size_t prefix=AcManual_FormatStatus(expected,sizeof(expected),&s);
  assert(prefix);
  size_t mandatory=prefix;
  for(unsigned part=0;part<AC_LIDAR_PARTS;++part){
    size_t length=AcLidar_FormatCloudPart(expected+mandatory,sizeof(expected)-mandatory,&cloud,part);
    assert(length&&length<=AC_LIDAR_PART_MAX_FORMATTED_BYTES);mandatory+=length;
  }
  assert(mandatory<=1235U && mandatory*10000U<MANUAL_UART_BAUD_RATE*27U);
  last_report=0;transmit_calls=0;StartReady();bool included=true;
  assert(ManualUart_ReportLidarCloud(&s,NULL,NULL,&cloud,50U,&included));
  assert(!included && transmit_calls==1U && captured_length==mandatory && last_report==50U);
  assert(!memcmp(captured,expected,mandatory) && !memcmp(&cloud,&unchanged,sizeof(cloud)));
  assert(!strncmp(captured,"@S1,",4));
  unsigned lines=0;for(unsigned i=0;i<captured_length;++i)if(captured[i]=='\n')++lines;
  assert(lines==4U);
  assert(!ManualUart_ReportLidarCloud(&s,NULL,NULL,&cloud,100U,&included));
  assert(!ManualUart_ReportReady(99U));StartReady();assert(ManualUart_ReportReady(100U));
  transmit_result=HAL_ERROR;
  assert(!ManualUart_ReportLidarCloud(&s,NULL,NULL,&cloud,100U,&included));
  assert(last_report==50U);
  StartReady();
  assert(ManualUart_ReportLidarCloud(&s,&t,NULL,&cloud,100U,&included));
  assert(included && strstr(captured,"@T1,") && captured_length<=1400U);
  assert(!memcmp(captured,expected,mandatory));
  const unsigned calls=transmit_calls;AcLidarCloud invalid=cloud;invalid.duration_ms=0;
  StartReady();assert(!ManualUart_ReportLidarCloud(&s,&t,NULL,&invalid,150U,&included));
  assert(!included && transmit_calls==calls && last_report==100U);
  char line[AC_LIDAR_PART_BUFFER_BYTES];
  AcLidarStatus v={.boot_id=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
      .flags=15,.probe=UINT32_MAX,.token=UINT32_MAX,.errors=UINT32_MAX,.dropped=UINT32_MAX};
  size_t length=AcLidar_FormatStatus(line,sizeof(line),&v);assert(length);
  AcImuFrame imu={.boot_id=1,.origin_seq=1,.seq=1,.time_ms=150,.age_ms=0,
      .flags=31,.calibration=2,.fault=0};
  size_t extra=AcImu_Format(line+length,sizeof(line)-length,&imu);assert(extra);length+=extra;
  assert(ManualUart_ReportSensor(&s,&t,NULL,line,length,150U,&included));
  assert(included && strstr(captured,"@L4,") && strstr(captured,"@I1,") && strstr(captured,"@T1,"));
  assert(captured_length<=480U && last_report==150U);
  printf("manual_uart_lidar_test: PASS (mandatory=%u bytes, three L3 atomic; fast cap1400 at460800, S1 first, 50ms gate)\n",(unsigned)mandatory);
  return 0;
}
