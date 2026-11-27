#ifdef ACAR_LIDAR_C1

#include "lidar_uart_stm32.h"
#include "interrupt_policy.h"
#include "control_lock.h"

#define LIDAR_UART_RX_MASK (LIDAR_UART_RX_CAPACITY - 1U)
#define LIDAR_UART_TX_TIMEOUT_MS 5U

_Static_assert((LIDAR_UART_RX_CAPACITY & LIDAR_UART_RX_MASK) == 0U,
               "LiDAR receive capacity must be a power of two");

static UART_HandleTypeDef lidar_uart = {.Instance = UART4};
static volatile uint8_t receiving[LIDAR_UART_RX_CAPACITY];
static volatile uint32_t head, tail;
static volatile uint32_t rx_bytes, overruns, error_count, hal_error_bits;
static volatile uint32_t rearm_failures;
static volatile uint32_t irq_count, irq_max_bytes;
static volatile bool restart;
static bool initialized;

typedef struct {
  uint32_t control_mask;
  uint32_t irq_enabled;
} LidarUartLock;

/* A peripheral-only mask could be stretched beyond the FIFO deadline if a
 * control tick preempted the foreground while UART4 was disabled. Establish
 * the shared-state ceiling first, then mask this peripheral for the bounded
 * snapshot/recovery. Restore UART reception before releasing the ceiling. */
static LidarUartLock LockUartIrq(void)
{
  uint32_t previous = ControlLock_Enter();
  LidarUartLock lock = { .control_mask = previous,
                        .irq_enabled = NVIC_GetEnableIRQ(UART4_IRQn) };
  HAL_NVIC_DisableIRQ(UART4_IRQn);
  return lock;
}

static void UnlockUartIrq(LidarUartLock lock)
{
  if (lock.irq_enabled != 0U) { HAL_NVIC_EnableIRQ(UART4_IRQn); }
  ControlLock_Exit(lock.control_mask);
}

static void RecordError(void)
{
  ++error_count;
  hal_error_bits |= lidar_uart.ErrorCode;
}

static uint32_t ReceiveErrorBits(uint32_t status)
{
  uint32_t bits = HAL_UART_ERROR_NONE;
  if ((status & USART_ISR_PE) != 0U) { bits |= HAL_UART_ERROR_PE; }
  if ((status & USART_ISR_FE) != 0U) { bits |= HAL_UART_ERROR_FE; }
  if ((status & USART_ISR_NE) != 0U) { bits |= HAL_UART_ERROR_NE; }
  if ((status & USART_ISR_ORE) != 0U) { bits |= HAL_UART_ERROR_ORE; }
  return bits;
}

static void DisableReceiveInterrupts(void)
{
  __HAL_UART_DISABLE_IT(&lidar_uart, UART_IT_RXFNE);
  __HAL_UART_DISABLE_IT(&lidar_uart, UART_IT_PE);
  __HAL_UART_DISABLE_IT(&lidar_uart, UART_IT_ERR);
  __HAL_UART_DISABLE_IT(&lidar_uart, UART_IT_RXFT);
}

static void EnableReceiveInterrupts(void)
{
  /* RXFNE, rather than a FIFO threshold alone, also delivers the final odd
   * byte of the 7/20/3-byte query replies without an idle timeout. */
  __HAL_UART_ENABLE_IT(&lidar_uart, UART_IT_PE);
  __HAL_UART_ENABLE_IT(&lidar_uart, UART_IT_ERR);
  __HAL_UART_ENABLE_IT(&lidar_uart, UART_IT_RXFNE);
}

static void PauseAfterReceiveError(uint32_t bits)
{
  hal_error_bits |= bits;
  lidar_uart.ErrorCode |= bits;
  if (!restart) { ++error_count; }
  restart = true;
  DisableReceiveInterrupts();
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
  DisableReceiveInterrupts();
  tail = head;
  __HAL_UART_CLEAR_FLAG(&lidar_uart, UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
  __HAL_UART_SEND_REQ(&lidar_uart, UART_RXDATA_FLUSH_REQUEST);
  /* At 460800 baud the 16-byte FIFO fills in 347 us. The measured control
   * tick can exceed that interval: receive must preempt SysTick (7) and the
   * manual/USB UARTs (6), including their shared-state critical sections.
   * This bounded ISR owns only the receive ring and its error counters. */
  HAL_NVIC_SetPriority(UART4_IRQn, ACAR_LIDAR_UART_IRQ_PRIORITY, 0U);
  restart = false;
  initialized = true;
  EnableReceiveInterrupts();
  HAL_NVIC_EnableIRQ(UART4_IRQn);
  return true;
}

void UART4_IRQHandler(void)
{
  if (!initialized || restart) { return; }
  ++irq_count;
  unsigned drained = 0U;
  for (; drained < LIDAR_UART_IRQ_MAX_BYTES; ++drained) {
    uint32_t status = READ_REG(lidar_uart.Instance->ISR);
    uint32_t bits = ReceiveErrorBits(status);
    if (bits != HAL_UART_ERROR_NONE) {
      PauseAfterReceiveError(bits);
      break;
    }
    if ((status & USART_ISR_RXNE_RXFNE) == 0U) { break; }
    uint8_t value = (uint8_t)READ_REG(lidar_uart.Instance->RDR);
    ++rx_bytes;
    uint32_t write = head;
    if (write - tail >= LIDAR_UART_RX_CAPACITY) { ++overruns; }
    else {
      receiving[write & LIDAR_UART_RX_MASK] = value;
      __DMB();
      head = write + 1U;
    }
  }
  if (drained > irq_max_bytes) { irq_max_bytes = drained; }
  /* If more than one bounded batch is ready, RXFNE remains asserted and
   * requests another IRQ. The receive deadline takes priority over control. */
}

bool LidarUart_RxCallback(UART_HandleTypeDef *handle)
{
  if (handle != &lidar_uart) { return false; }
  /* No HAL receive transfer is armed. An unexpected callback must not be
   * mistaken for a clean byte or erase an error by calling Receive_IT. */
  PauseAfterReceiveError(handle->ErrorCode);
  return true;
}

bool LidarUart_ErrorCallback(UART_HandleTypeDef *handle)
{
  if (handle != &lidar_uart) { return false; }
  PauseAfterReceiveError(handle->ErrorCode);
  return true;
}

bool LidarUart_Send(const uint8_t *bytes, size_t length)
{
  if (!initialized || restart || bytes == NULL || length == 0U ||
      length > LIDAR_UART_MAX_COMMAND_BYTES) { return false; }
  if (HAL_UART_Transmit(&lidar_uart, (uint8_t *)bytes, (uint16_t)length,
                        LIDAR_UART_TX_TIMEOUT_MS) == HAL_OK) { return true; }
  LidarUartLock lock = LockUartIrq();
  RecordError();
  UnlockUartIrq(lock);
  return false;
}

size_t LidarUart_Read(uint8_t *bytes, size_t maximum)
{
  if (!initialized || restart || bytes == NULL || maximum == 0U) { return 0U; }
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
  LidarUartLock lock = LockUartIrq();
  tail = head;
  __HAL_UART_SEND_REQ(&lidar_uart, UART_RXDATA_FLUSH_REQUEST);
  UnlockUartIrq(lock);
}

void LidarUart_Poll(void)
{
  if (!initialized || !restart) { return; }
  LidarUartLock lock = LockUartIrq();
  /* Reception has no HAL transfer to abort/rearm. Preserve all counters so
   * the probe observes the loss and sends STOP; only discard suspect bytes
   * and clear hardware flags here to make that foreground STOP possible. */
  DisableReceiveInterrupts();
  hal_error_bits |= ReceiveErrorBits(READ_REG(lidar_uart.Instance->ISR));
  tail = head;
  __HAL_UART_CLEAR_FLAG(&lidar_uart, UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
  __HAL_UART_SEND_REQ(&lidar_uart, UART_RXDATA_FLUSH_REQUEST);
  lidar_uart.ErrorCode = HAL_UART_ERROR_NONE;
  restart = false;
  EnableReceiveInterrupts();
  UnlockUartIrq(lock);
}

LidarUartStats LidarUart_GetStats(void)
{
  LidarUartLock lock = LockUartIrq();
  LidarUartStats snapshot = {
    .rx_bytes = rx_bytes, .overruns = overruns, .error_count = error_count,
    .hal_error_bits = hal_error_bits, .rearm_failures = rearm_failures,
    .rx_level = head - tail, .irq_count = irq_count, .irq_max_bytes = irq_max_bytes
  };
  UnlockUartIrq(lock);
  return snapshot;
}

#endif
