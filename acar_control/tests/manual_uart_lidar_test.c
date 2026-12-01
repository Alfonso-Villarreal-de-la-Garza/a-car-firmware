#define ACAR_LIDAR_TIMED_STREAM
#define main LegacyManualBudgetMain
#include "manual_uart_budget_test.c"
#undef main

int main(void)
{
  assert(LegacyManualBudgetMain()==0);
  AcManualStatus s;memset(&s,0xff,sizeof(s));
  AcTelemetryWheel t={.seq=1,.time=1,.cpr_milli=1132100,.sign=1,.valid=15};
  AcLidarCloud cloud={.boot_id=UINT32_MAX,.probe=UINT32_MAX,.seq=UINT32_MAX,
      .time_ms=UINT32_MAX,.duration_ms=1000};
  for(unsigned n=0;n<180;n++)cloud.bins[n]=UINT16_MAX;
  char line[AC_LIDAR_PART_BUFFER_BYTES];
  size_t length=AcLidar_FormatCloudPart(line,sizeof(line),&cloud,2);
  assert(length && length<=AC_LIDAR_PART_MAX_FORMATTED_BYTES);
  link.gState=HAL_UART_STATE_READY;last_report=0;transmit_result=HAL_OK;transmit_calls=0;
  bool included=true;
  assert(ManualUart_ReportSensor(&s,&t,NULL,line,length,50,&included));
  assert(!included && captured_length<=480 && !strncmp(captured,"@S1,",4));
  char status[AC_MANUAL_FRAME_BYTES];size_t prefix=AcManual_FormatStatus(status,sizeof(status),&s);
  assert(!memcmp(captured+prefix,line,length) && captured_length==prefix+length);
  assert(!ManualUart_ReportReady(99));
  link.gState=HAL_UART_STATE_READY;assert(ManualUart_ReportReady(100));
  transmit_result=HAL_ERROR;
  assert(!ManualUart_ReportSensor(&s,NULL,NULL,line,length,100,&included) && last_report==50);
  transmit_result=HAL_OK;
  AcLidarStatus v={.boot_id=UINT32_MAX,.seq=UINT32_MAX,.time_ms=UINT32_MAX,
      .flags=15,.probe=UINT32_MAX,.token=UINT32_MAX,.errors=UINT32_MAX,.dropped=UINT32_MAX};
  length=AcLidar_FormatStatus(line,sizeof(line),&v);assert(length);
  AcImuFrame i={.boot_id=1,.origin_seq=1,.seq=1,.time_ms=100,.age_ms=0,
      .flags=31,.calibration=2,.fault=0};
  size_t imu_length=AcImu_Format(line+length,sizeof(line)-length,&i);assert(imu_length);
  length+=imu_length;
  assert(ManualUart_ReportSensor(&s,&t,NULL,line,length,100,&included));
  assert(included && strstr(captured,"@L4,") && strstr(captured,"@I1,") && strstr(captured,"@T1,"));
  assert(captured_length<=480 && last_report==100);
  printf("manual_uart_lidar_test: PASS (S1 first, <=480 bytes, 50ms slots, L4+I1 piggyback)\n");
  return 0;
}
