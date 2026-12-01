#include "manual_uart_stm32.h"

#ifdef ACAR_MANUAL_DRIVE
static UART_HandleTypeDef link = {.Instance = USART2};
#ifdef ACAR_LIDAR_TIMED_STREAM
#define MANUAL_UART_BAUD_RATE 460800U
#define MANUAL_UART_LIDAR_BURST_MAX_BYTES 1400U
static char transmitting[MANUAL_UART_LIDAR_BURST_MAX_BYTES + 1U];
#else
#define MANUAL_UART_BAUD_RATE 115200U
static char transmitting[AC_MANUAL_FRAME_BYTES + AC_TELEMETRY_FRAME_BYTES];
#endif
_Static_assert(AC_MANUAL_FRAME_BYTES + AC_DIAGNOSTIC_MAX_FORMATTED_BYTES <=
               sizeof(transmitting), "status and diagnostic must fit one UART report");
#ifdef ACAR_LIDAR_TIMED_STREAM
#include "../shared/AcLidarProtocol/src/AcLidarProtocol.h"
_Static_assert(AC_LIDAR_PART_MAX_FORMATTED_BYTES + 86U <= 480U,
               "LiDAR part and S1 must fit a 50 ms report slot");
_Static_assert(3U * AC_LIDAR_PART_MAX_FORMATTED_BYTES + 86U <= MANUAL_UART_LIDAR_BURST_MAX_BYTES,
               "Three LiDAR parts and S1 must fit the bounded fast report");
_Static_assert(MANUAL_UART_LIDAR_BURST_MAX_BYTES * 10000U < MANUAL_UART_BAUD_RATE * 50U,
               "Fast sensor report must serialize inside the 50 ms slot");
#endif
static uint32_t last_report;

/* The host budget test executes the production report path with a transmit
 * stub; register setup and receive interrupts are excluded from that build. */
#ifndef ACAR_MANUAL_UART_REPORT_TEST
#define MANUAL_RX_QUEUE_SIZE 8U
static uint8_t received_byte;
static char receiving[AC_MANUAL_FRAME_BYTES];
static unsigned used;
static bool overflow;
static volatile char queue[MANUAL_RX_QUEUE_SIZE][AC_MANUAL_FRAME_BYTES];
static volatile unsigned head, tail;
static volatile bool fault, restart;

bool ManualUart_Init(void)
{
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_USART234578_CONFIG(RCC_USART234578CLKSOURCE_D2PCLK1);
  __HAL_RCC_USART2_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {
    .Pin = GPIO_PIN_5, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF7_USART2
  };
  HAL_GPIO_Init(GPIOD, &gpio);
  gpio.Pin = GPIO_PIN_6;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &gpio);
  link.Init = (UART_InitTypeDef){
    .BaudRate = MANUAL_UART_BAUD_RATE, .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16, .ClockPrescaler = UART_PRESCALER_DIV1
  };
  if (HAL_UART_Init(&link) != HAL_OK ||
      HAL_UARTEx_SetTxFifoThreshold(&link, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_SetRxFifoThreshold(&link, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_EnableFifoMode(&link) != HAL_OK) { return false; }
  HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  return HAL_UART_Receive_IT(&link, &received_byte, 1) == HAL_OK;
}

void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&link);
}

bool ManualUart_RxCallback(UART_HandleTypeDef *handle)
{
  if (handle != &link) { return false; }
  if (received_byte == '\n') {
    unsigned next = (head + 1U) % MANUAL_RX_QUEUE_SIZE;
    if (overflow || next == tail) { fault = true; }
    else if (used != 0U) {
      receiving[used] = '\0';
      for (unsigned index = 0; index <= used; ++index) {
        queue[head][index] = receiving[index];
      }
      __DMB();
      head = next;
    }
    used = 0;
    overflow = false;
  } else if (received_byte != '\r') {
    if (!overflow && used + 1U < AC_MANUAL_FRAME_BYTES &&
        received_byte >= 32U && received_byte <= 126U) {
      receiving[used++] = (char)received_byte;
    } else {
      overflow = true;
      fault = true;
    }
  }
  if (HAL_UART_Receive_IT(&link, &received_byte, 1) != HAL_OK) {
    fault = true;
    restart = true;
  }
  return true;
}

bool ManualUart_ErrorCallback(UART_HandleTypeDef *handle)
{
  if (handle != &link) { return false; }
  fault = true;
  restart = true;
  return true;
}

bool ManualUart_Pop(char line[AC_MANUAL_FRAME_BYTES], size_t *length)
{
  if (tail == head) { return false; }
  __DMB();
  *length = 0;
  for (unsigned index = 0; index < AC_MANUAL_FRAME_BYTES; ++index) {
    line[index] = queue[tail][index];
    if (line[index] == '\0') { *length = index; break; }
  }
  tail = (tail + 1U) % MANUAL_RX_QUEUE_SIZE;
  return true;
}

void ManualUart_Discard(void)
{
  tail = head;
  used = 0;
  overflow = false;
}

bool ManualUart_TakeFault(void)
{
  bool pending = fault;
  fault = false;
  return pending;
}

void ManualUart_Recover(void)
{
  ManualUart_Discard();
  if (restart) {
    (void)HAL_UART_AbortReceive(&link);
    restart = HAL_UART_Receive_IT(&link, &received_byte, 1) != HAL_OK;
    if (restart) { fault = true; }
  }
}
#endif

bool ManualUart_ReportReady(uint32_t now)
{
  return link.gState == HAL_UART_STATE_READY && now - last_report >= 50U;
}

#ifdef ACAR_LIDAR_TIMED_STREAM
bool ManualUart_ReportLidarCloud(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const AcLidarCloud *cloud,uint32_t now,bool *optional_included)
{
  if (optional_included) *optional_included = false;
  if (!ManualUart_ReportReady(now) || !status || !AcLidar_ValidCloud(cloud) ||
      (telemetry && diagnostic)) return false;
  size_t length = AcManual_FormatStatus(transmitting,sizeof(transmitting),status);
  if (!length) return false;
  for (unsigned part = 0; part < AC_LIDAR_PARTS; ++part) {
    size_t extra = AcLidar_FormatCloudPart(transmitting + length,
        sizeof(transmitting) - length,cloud,part);
    if (!extra || length + extra > MANUAL_UART_LIDAR_BURST_MAX_BYTES) return false;
    length += extra;
  }
  bool included = false;
  if (telemetry || diagnostic) {
    char optional[AC_TELEMETRY_FRAME_BYTES + AC_DIAGNOSTIC_FRAME_BYTES];
    size_t extra = diagnostic ? AcDiagnostic_Format(optional,sizeof(optional),diagnostic) :
        AcTelemetry_FormatWheel(optional,sizeof(optional),telemetry);
    if (!extra) return false;
    if (length + extra <= MANUAL_UART_LIDAR_BURST_MAX_BYTES) {
      memcpy(transmitting + length,optional,extra); length += extra; included = true;
    }
  }
  if (HAL_UART_Transmit_IT(&link,(uint8_t*)transmitting,(uint16_t)length) != HAL_OK) return false;
  last_report = now;
  if (optional_included) *optional_included = included;
  return true;
}
bool ManualUart_ReportSensor(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const char *line,size_t line_length,
    uint32_t now,bool *optional_included)
{
  if (optional_included) *optional_included = false;
  if (!ManualUart_ReportReady(now) || !status || !line || !line_length ||
      line_length > AC_LIDAR_PART_MAX_FORMATTED_BYTES || (telemetry && diagnostic)) return false;
  size_t length = AcManual_FormatStatus(transmitting,sizeof(transmitting),status);
  if (!length || length + line_length > 480U || length + line_length >= sizeof(transmitting)) return false;
  memcpy(transmitting + length,line,line_length); length += line_length;
  bool included = false;
  if (telemetry || diagnostic) {
    char optional[AC_TELEMETRY_FRAME_BYTES + AC_DIAGNOSTIC_FRAME_BYTES];
    size_t extra = diagnostic ? AcDiagnostic_Format(optional,sizeof(optional),diagnostic) :
        AcTelemetry_FormatWheel(optional,sizeof(optional),telemetry);
    if (!extra) return false;
    if (length + extra <= 480U) { memcpy(transmitting + length,optional,extra); length += extra; included = true; }
  }
  if (HAL_UART_Transmit_IT(&link,(uint8_t*)transmitting,(uint16_t)length) != HAL_OK) return false;
  last_report = now;
  if (optional_included) *optional_included = included;
  return true;
}
#endif

bool ManualUart_Report(const AcManualStatus *status, const AcTelemetryWheel *telemetry,
                         const AcDiagnostic *diagnostic, const AcNavigationPose *pose,
                         const AcImuFrame *imu, uint32_t now)
#ifdef ACAR_AUTONOMY
{
  return ManualUart_ReportExtended(status, telemetry, diagnostic, pose, imu, NULL, NULL, now);
}
bool ManualUart_ReportExtended(const AcManualStatus *status, const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic, const AcNavigationPose *pose, const AcImuFrame *imu,
    const AcControlAck *ack, const AcControlNavigation *navigation, uint32_t now)
#endif
{
  if (!ManualUart_ReportReady(now) || (pose != NULL && imu != NULL)) { return false; }
#ifdef ACAR_AUTONOMY
  if ((navigation != NULL && (pose != NULL || imu != NULL)) ||
      (ack != NULL && (telemetry != NULL || diagnostic != NULL || pose != NULL || imu != NULL || navigation != NULL))) return false;
#endif
  size_t length = AcManual_FormatStatus(transmitting, sizeof(transmitting), status);
  /* Status/ACK always precedes telemetry. The shared transfer is bounded to
   * less than 42 ms at 115200 baud, leaving room before the next 50 ms slot.
   * Formatting and HAL transmit startup run outside the control IRQ lock. */
  if (length != 0U && diagnostic != NULL) {
    size_t extra = AcDiagnostic_Format(transmitting + length,
                                       sizeof(transmitting) - length, diagnostic);
    if (extra != 0U && length + extra <= 480U) { length += extra; }
    else { return false; }
  } else if (length != 0U && telemetry != NULL) {
    size_t extra = AcTelemetry_FormatWheel(transmitting + length,
                                             sizeof(transmitting) - length, telemetry);
    if (extra != 0U && length + extra <= 480U) { length += extra; }
  }
  if (length != 0U && pose != NULL) {
    size_t extra = AcNavigation_FormatPose(transmitting + length,
                                           sizeof(transmitting) - length, pose);
    if (extra == 0U || length + extra > 480U) { return false; }
    length += extra;
  }
  if (length != 0U && imu != NULL) {
    size_t extra = AcImu_Format(transmitting + length,
                               sizeof(transmitting) - length, imu);
    if (extra == 0U || length + extra > 480U) { return false; }
    length += extra;
  }
#ifdef ACAR_AUTONOMY
  if (length != 0U && (ack != NULL || navigation != NULL)) {
    size_t extra = ack != NULL ? AcControl_FormatAck(transmitting + length, sizeof(transmitting) - length, ack) :
        AcControl_FormatNavigation(transmitting + length, sizeof(transmitting) - length, navigation);
    if (extra == 0U || length + extra > 480U) return false;
    length += extra;
  }
#endif
  if (length != 0U &&
      HAL_UART_Transmit_IT(&link, (uint8_t *)transmitting, (uint16_t)length) == HAL_OK) {
    last_report = now;
    return true;
  }
  return false;
}
#ifdef ACAR_AUTONOMY
bool ManualUart_ReportPath(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const AcControlNavigation *navigation,
    const AcControlPath *path,uint32_t now,bool *optional_included)
{
  if(optional_included)*optional_included=false;
  if(!ManualUart_ReportReady(now)||!status||!navigation||!path||(telemetry&&diagnostic)||
      navigation->boot_id!=path->boot_id||navigation->frame_seq!=path->frame_seq||
      navigation->seq!=path->seq||navigation->time_ms!=path->time_ms)return false;
  size_t length=AcManual_FormatStatus(transmitting,sizeof(transmitting),status);
  if(!length)return false;
  size_t extra=AcControl_FormatNavigation(transmitting+length,sizeof(transmitting)-length,navigation);
  if(!extra)return false;
  length+=extra;
  extra=AcControl_FormatPath(transmitting+length,sizeof(transmitting)-length,path);
  if(!extra||length+extra>480U)return false;
  length+=extra;
  bool included=false;
  if(telemetry||diagnostic){
    char optional[AC_TELEMETRY_FRAME_BYTES+AC_DIAGNOSTIC_FRAME_BYTES];
    extra=diagnostic?AcDiagnostic_Format(optional,sizeof(optional),diagnostic):
        AcTelemetry_FormatWheel(optional,sizeof(optional),telemetry);
    if(!extra)return false;
    if(length+extra<=480U){memcpy(transmitting+length,optional,extra);length+=extra;included=true;}
  }
  if(HAL_UART_Transmit_IT(&link,(uint8_t*)transmitting,(uint16_t)length)!=HAL_OK)return false;
  last_report=now;if(optional_included)*optional_included=included;return true;
}
bool ManualUart_ReportRoute(const AcManualStatus *status,const AcTelemetryWheel *telemetry,
    const AcDiagnostic *diagnostic,const AcRouteMeta *meta,const AcRouteChunk *chunk,
    const AcNavigationCapture *capture,uint32_t now,bool *optional_included)
{
  if(optional_included)*optional_included=false;
  if(!ManualUart_ReportReady(now)||!status||(!meta&&!chunk&&!capture)||
      (capture&&(meta||chunk))||(telemetry&&diagnostic))return false;
  if((meta&&meta->car_session!=status->session)||(chunk&&chunk->car_session!=status->session)||
      (capture&&capture->session!=status->session))return false;
  if(meta&&chunk){
    if(meta->boot_id!=chunk->boot_id||meta->frame_seq!=chunk->frame_seq||
       meta->car_session!=chunk->car_session||meta->revision!=chunk->revision||
       chunk->point_offset>=meta->count||chunk->part_count!=(meta->count+7U)/8U)return false;
    const uint32_t remaining=meta->count-chunk->point_offset;
    if(chunk->point_count!=(remaining>8U?8U:remaining))return false;
  }
  size_t length=AcManual_FormatStatus(transmitting,sizeof(transmitting),status);
  if(!length)return false;
  size_t extra=0;
  if(meta){
    extra=AcRoute_FormatMeta(transmitting+length,sizeof(transmitting)-length,meta);
    if(!extra||length+extra>480U)return false;
    length+=extra;
  }
  if(chunk){
    extra=AcRoute_FormatChunk(transmitting+length,sizeof(transmitting)-length,chunk);
    if(!extra||length+extra>480U)return false;
    length+=extra;
  }
  if(capture){
    extra=AcNavigation_FormatCapture(transmitting+length,sizeof(transmitting)-length,capture);
    if(!extra||length+extra>480U)return false;
    length+=extra;
  }
  bool included=false;
  if(telemetry||diagnostic){
    char optional[AC_TELEMETRY_FRAME_BYTES+AC_DIAGNOSTIC_FRAME_BYTES];
    extra=diagnostic?AcDiagnostic_Format(optional,sizeof(optional),diagnostic):
        AcTelemetry_FormatWheel(optional,sizeof(optional),telemetry);
    if(!extra)return false;
    if(length+extra<=480U){memcpy(transmitting+length,optional,extra);length+=extra;included=true;}
  }
  if(HAL_UART_Transmit_IT(&link,(uint8_t*)transmitting,(uint16_t)length)!=HAL_OK)return false;
  last_report=now;
  if(optional_included)*optional_included=included;
  return true;
}
#endif
#endif
