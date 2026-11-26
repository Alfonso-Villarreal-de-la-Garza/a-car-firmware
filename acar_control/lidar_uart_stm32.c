#ifdef ACAR_LIDAR_C1

#include "lidar_uart_stm32.h"

#define LIDAR_UART_RX_MASK (LIDAR_UART_RX_CAPACITY - 1U)
#define LIDAR_UART_TX_TIMEOUT_MS 5U

_Static_assert((LIDAR_UART_RX_CAPACITY & LIDAR_UART_RX_MASK) == 0U,
               "LiDAR receive capacity must be a power of two");

static UART_HandleTypeDef lidar_uart = {.Instance = UART4};
static uint8_t received_byte;
static volatile uint8_t receiving[LIDAR_UART_RX_CAPACITY];
static volatile uint32_t head, tail;
static volatile uint32_t rx_bytes, overruns, error_count, hal_error_bits;
static volatile uint32_t rearm_failures;
static volatile bool restart;
static bool initialized;

/* Mask only this peripheral while touching HAL state or taking a snapshot.
 * Motor control, the HAL tick, and the manual/USB UARTs remain preemptible. */
static uint32_t LockUartIrq(void)
{
  uint32_t enabled = NVIC_GetEnableIRQ(UART4_IRQn);
  HAL_NVIC_DisableIRQ(UART4_IRQn);
  return enabled;
}

static void UnlockUartIrq(uint32_t enabled)
{
  if (enabled != 0U) { HAL_NVIC_EnableIRQ(UART4_IRQn); }
}

static void RecordError(void)
{
  ++error_count;
  hal_error_bits |= lidar_uart.ErrorCode;
}

static bool Rearm(void)
{
  if (HAL_UART_Receive_IT(&lidar_uart, &received_byte, 1U) == HAL_OK) {
    return true;
  }
  ++rearm_failures;
  restart = true;
  return false;
}

bool LidarUart_Init(void)
{
  if (initialized) { return !restart; }
  HAL_NVIC_DisableIRQ(UART4_IRQn);
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_UART4_CLK_ENABLE();
  /* No USART234578 mux write: USART2/3 already use the shared kernel clock. */
  GPIO_InitTypeDef gpio = {
    .Pin = GPIO_PIN_10, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF8_UART4
  };
  HAL_GPIO_Init(GPIOC, &gpio);
  gpio.Pin = GPIO_PIN_11;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &gpio);
  lidar_uart.Init = (UART_InitTypeDef){
    .BaudRate = 460800, .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16,
    .ClockPrescaler = UART_PRESCALER_DIV1
  };
  if (HAL_UART_Init(&lidar_uart) != HAL_OK ||
      HAL_UARTEx_SetTxFifoThreshold(&lidar_uart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_SetRxFifoThreshold(&lidar_uart, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_EnableFifoMode(&lidar_uart) != HAL_OK) {
    RecordError();
    return false;
  }
  tail = head;
  __HAL_UART_SEND_REQ(&lidar_uart, UART_RXDATA_FLUSH_REQUEST);
  /* Main's control SysTick is priority 7; manual/USB serial IRQs are 6. */
  HAL_NVIC_SetPriority(UART4_IRQn, 8U, 0U);
  restart = false;
  initialized = true;
  bool armed = Rearm();
  HAL_NVIC_EnableIRQ(UART4_IRQn);
  return armed;
}

void UART4_IRQHandler(void)
{
  HAL_UART_IRQHandler(&lidar_uart);
}

bool LidarUart_RxCallback(UART_HandleTypeDef *handle)
{
  if (handle != &lidar_uart) { return false; }
  ++rx_bytes;
  /* HAL may deliver RX complete before its error callback. Do not enqueue a
   * suspect byte or rearm here: Receive_IT would clear HAL's pending error. */
  if (restart || handle->ErrorCode != HAL_UART_ERROR_NONE) {
    restart = true;
    return true;
  }
  uint32_t write = head;
  if (write - tail >= LIDAR_UART_RX_CAPACITY) {
    ++overruns;
  } else {
    receiving[write & LIDAR_UART_RX_MASK] = received_byte;
    __DMB();
    head = write + 1U;
  }
  (void)Rearm();
  return true;
}

bool LidarUart_ErrorCallback(UART_HandleTypeDef *handle)
{
  if (handle != &lidar_uart) { return false; }
  RecordError();
  restart = true;
  return true;
}

bool LidarUart_Send(const uint8_t *bytes, size_t length)
{
  if (!initialized || restart || bytes == NULL || length == 0U ||
      length > LIDAR_UART_MAX_COMMAND_BYTES) { return false; }
  if (HAL_UART_Transmit(&lidar_uart, (uint8_t *)bytes, (uint16_t)length,
                        LIDAR_UART_TX_TIMEOUT_MS) == HAL_OK) { return true; }
  uint32_t enabled = LockUartIrq();
  RecordError();
  UnlockUartIrq(enabled);
  return false;
}

size_t LidarUart_Read(uint8_t *bytes, size_t maximum)
{
  if (!initialized || bytes == NULL || maximum == 0U) { return 0U; }
  uint32_t read = tail;
  uint32_t available = head - read;
  __DMB();
  size_t count = maximum < available ? maximum : available;
  for (size_t index = 0; index < count; ++index) {
    bytes[index] = receiving[(read + (uint32_t)index) & LIDAR_UART_RX_MASK];
  }
  __DMB();
  tail = read + (uint32_t)count;
  return count;
}

void LidarUart_FlushRx(void)
{
  if (!initialized) { return; }
  uint32_t enabled = LockUartIrq();
  tail = head;
  __HAL_UART_SEND_REQ(&lidar_uart, UART_RXDATA_FLUSH_REQUEST);
  UnlockUartIrq(enabled);
}

void LidarUart_Poll(void)
{
  if (!initialized || !restart) { return; }
  uint32_t enabled = LockUartIrq();
  /* No DMA is configured, so AbortReceive has no polling or timeout loop. */
  tail = head;
  if (HAL_UART_AbortReceive(&lidar_uart) == HAL_OK) {
    restart = false;
    (void)Rearm();
  } else {
    RecordError();
    ++rearm_failures;
  }
  UnlockUartIrq(enabled);
}

LidarUartStats LidarUart_GetStats(void)
{
  uint32_t enabled = LockUartIrq();
  LidarUartStats snapshot = {
    .rx_bytes = rx_bytes, .overruns = overruns, .error_count = error_count,
    .hal_error_bits = hal_error_bits, .rearm_failures = rearm_failures,
    .rx_level = head - tail
  };
  UnlockUartIrq(enabled);
  return snapshot;
}

#endif
