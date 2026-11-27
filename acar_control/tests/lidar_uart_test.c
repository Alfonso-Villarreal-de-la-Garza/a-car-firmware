#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fake_lidar_hal/stm32h7xx_hal.h"
#include "fake_cmsis/stm32h7xx.h"

USART_TypeDef fake_uart4;
static uint8_t fifo[20000];
static uint32_t fifo_head, fifo_tail, read_count, read_errors_at;
static uint32_t interrupts, irq_enabled, irq_priority, clear_count, flush_count, tx_count;
static uint32_t next_error;
static bool successful_init;
static HAL_StatusTypeDef tx_result;
static void (*barrier_hook)(void);
static uint32_t basepri, primask;
static bool pend_tick_on_disable, tick_pending, tick_saw_uart_disabled;
static unsigned tick_runs;

static uint32_t EncodedPriority(unsigned priority)
{ return (uint32_t)priority << (8U - __NVIC_PRIO_BITS); }

static void ServicePendingTick(void)
{
  if (tick_pending && primask == 0U &&
      (basepri == 0U || EncodedPriority(7U) < basepri)) {
    tick_pending = false;
    ++tick_runs;
    if (irq_enabled == 0U) { tick_saw_uart_disabled = true; }
  }
}

uint32_t __get_BASEPRI(void) { return basepri; }
uint32_t __get_PRIMASK(void) { return primask; }
void __set_BASEPRI_MAX(uint32_t value)
{ if (value != 0U && (basepri == 0U || value < basepri)) { basepri = value; } }
void __set_BASEPRI(uint32_t value) { basepri = value; ServicePendingTick(); }
void __disable_irq(void) { primask = 1U; }
void __set_PRIMASK(uint32_t value) { primask = value; ServicePendingTick(); }
void __DSB(void) {}
void __ISB(void) {}

void HAL_NVIC_DisableIRQ(int irq)
{
  assert(irq == UART4_IRQn); irq_enabled = 0U;
  if (pend_tick_on_disable) {
    pend_tick_on_disable = false; tick_pending = true;
    ServicePendingTick();
  }
}
void HAL_NVIC_EnableIRQ(int irq) { assert(irq == UART4_IRQn); irq_enabled = 1U; }
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority)
{ assert(irq == UART4_IRQn && subpriority == 0U); irq_priority = priority; }
uint32_t NVIC_GetEnableIRQ(int irq) { assert(irq == UART4_IRQn); return irq_enabled; }
void HAL_GPIO_Init(void *port, GPIO_InitTypeDef *gpio) { assert(port == GPIOC && gpio); }
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *uart)
{ assert(uart->Init.BaudRate == 460800U); return successful_init ? HAL_OK : HAL_ERROR; }
HAL_StatusTypeDef HAL_UARTEx_SetTxFifoThreshold(UART_HandleTypeDef *uart, uint32_t threshold)
{ assert(uart && threshold == UART_TXFIFO_THRESHOLD_1_8); return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_SetRxFifoThreshold(UART_HandleTypeDef *uart, uint32_t threshold)
{ assert(uart && threshold == UART_RXFIFO_THRESHOLD_1_8); return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_EnableFifoMode(UART_HandleTypeDef *uart) { assert(uart); return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length, uint32_t timeout)
{ assert(uart && bytes && length && length <= 8U && timeout == 5U); ++tx_count; return tx_result; }

uint32_t FakeReadRegister(volatile uint32_t *reg)
{
  if (reg == &fake_uart4.ISR) {
    if (fifo_tail != fifo_head) { fake_uart4.ISR |= USART_ISR_RXNE_RXFNE; }
    else { fake_uart4.ISR &= ~USART_ISR_RXNE_RXFNE; }
    return fake_uart4.ISR;
  }
  assert(reg == &fake_uart4.RDR && fifo_tail < fifo_head);
  uint32_t value = fifo[fifo_tail++];
  ++read_count;
  if (read_errors_at && read_count == read_errors_at) { fake_uart4.ISR |= next_error; }
  return value;
}
void FakeClearFlags(UART_HandleTypeDef *uart, uint32_t flags)
{ assert(uart->Instance == UART4); fake_uart4.ISR &= ~flags; ++clear_count; }
void FakeRequest(UART_HandleTypeDef *uart, uint32_t request)
{ assert(uart->Instance == UART4 && request == UART_RXDATA_FLUSH_REQUEST); fifo_tail = fifo_head; ++flush_count; }
void FakeInterrupt(UART_HandleTypeDef *uart, uint32_t interrupt, bool enable)
{
  assert(uart->Instance == UART4 && interrupt >= 1U && interrupt <= 4U);
  if (enable) { interrupts |= 1U << interrupt; } else { interrupts &= ~(1U << interrupt); }
}
void FakeBarrier(void)
{
  void (*hook)(void) = barrier_hook;
  barrier_hook = NULL;
  if (hook) { hook(); }
}

#define ACAR_LIDAR_C1
#include "../lidar_uart_stm32.c"

static void Reset(void)
{
  memset(&fake_uart4, 0, sizeof(fake_uart4));
  memset((void *)receiving, 0, sizeof(receiving));
  fifo_head = fifo_tail = read_count = read_errors_at = 0U;
  interrupts = irq_enabled = irq_priority = clear_count = flush_count = tx_count = 0U;
  next_error = 0U; successful_init = true; tx_result = HAL_OK; barrier_hook = NULL;
  basepri = primask = 0U;
  pend_tick_on_disable = tick_pending = tick_saw_uart_disabled = false;
  tick_runs = 0U;
  head = tail = rx_bytes = overruns = error_count = hal_error_bits = rearm_failures = 0U;
  irq_count = irq_max_bytes = 0U; restart = initialized = false; lidar_uart.ErrorCode = HAL_UART_ERROR_NONE;
  assert(LidarUart_Init());
  assert(irq_enabled && irq_priority == ACAR_LIDAR_UART_IRQ_PRIORITY);
  assert(irq_priority < ACAR_CONTROL_IRQ_CEILING);
  assert(interrupts == ((1U << UART_IT_RXFNE) | (1U << UART_IT_PE) | (1U << UART_IT_ERR)));
}

static void Feed(unsigned count, uint8_t first)
{
  assert(fifo_head + count <= sizeof(fifo));
  for (unsigned index = 0; index < count; ++index) { fifo[fifo_head++] = (uint8_t)(first + index); }
}

static void BatchesAreBoundedAndPreserveOrder(void)
{
  Reset(); Feed(70U, 10U);
  UART4_IRQHandler();
  assert(rx_bytes == 32U && irq_max_bytes == 32U && fifo_head - fifo_tail == 38U);
  UART4_IRQHandler(); UART4_IRQHandler();
  assert(rx_bytes == 70U && irq_count == 3U && irq_max_bytes == 32U);
  uint8_t result[100];
  assert(LidarUart_Read(result, sizeof(result)) == 70U);
  for (unsigned i = 0; i < 70U; ++i) { assert(result[i] == (uint8_t)(10U + i)); }
  assert(LidarUart_Read(result, sizeof(result)) == 0U);
  assert(!error_count && !overruns && !rearm_failures);
}

static void ErrorsLatchBeforeReadsAndRecoveryPreservesCounters(void)
{
  const uint32_t flags[] = {USART_ISR_PE, USART_ISR_FE, USART_ISR_NE, USART_ISR_ORE};
  const uint32_t expected[] = {HAL_UART_ERROR_PE, HAL_UART_ERROR_FE, HAL_UART_ERROR_NE, HAL_UART_ERROR_ORE};
  for (unsigned index = 0; index < 4U; ++index) {
    Reset(); Feed(4U, 1U); fake_uart4.ISR |= flags[index];
    UART4_IRQHandler();
    assert(restart && error_count == 1U && hal_error_bits == expected[index] && rx_bytes == 0U);
    assert(interrupts == 0U && fifo_tail == 0U);
    assert(!LidarUart_Send((const uint8_t *)"AB", 2U));
    UART4_IRQHandler();
    assert(error_count == 1U && rx_bytes == 0U); /* No error-erasing per-byte rearm. */
    LidarUart_Poll();
    assert(!restart && error_count == 1U && hal_error_bits == expected[index] && !rearm_failures);
    assert(fifo_head == fifo_tail && head == tail && irq_enabled && interrupts);
    assert(LidarUart_Send((const uint8_t *)"AB", 2U)); /* Probe can send final STOP. */
    Feed(3U, 70U); UART4_IRQHandler();
    uint8_t result[8]; assert(LidarUart_Read(result, sizeof(result)) == 3U);
    assert(result[0] == 70U && result[2] == 72U);
  }
}

static void ErrorDuringBatchAbortsWithoutDrainingSuspectTail(void)
{
  Reset(); Feed(10U, 1U); read_errors_at = 3U; next_error = USART_ISR_ORE;
  UART4_IRQHandler();
  assert(rx_bytes == 3U && fifo_tail == 3U && restart && error_count == 1U);
  assert(hal_error_bits == HAL_UART_ERROR_ORE && interrupts == 0U);
  uint8_t result[8];
  assert(LidarUart_Read(result, sizeof(result)) == 0U);
  LidarUart_Poll();
  assert(head == tail && fifo_head == fifo_tail && error_count == 1U);
}

static void RingOverflowAndCounterWrapAreVisible(void)
{
  Reset(); head = tail = UINT32_MAX - 10U;
  Feed(LIDAR_UART_RX_CAPACITY + 7U, 0U);
  while (fifo_tail != fifo_head) { UART4_IRQHandler(); }
  LidarUartStats stats = LidarUart_GetStats();
  assert(stats.rx_level == LIDAR_UART_RX_CAPACITY && stats.overruns == 7U);
  assert(stats.rx_bytes == LIDAR_UART_RX_CAPACITY + 7U && !stats.error_count);
  uint8_t result[257]; unsigned total = 0U;
  size_t n;
  while ((n = LidarUart_Read(result, sizeof(result))) != 0U) {
    for (size_t i = 0; i < n; ++i) { assert(result[i] == (uint8_t)(total + i)); }
    total += (unsigned)n;
  }
  assert(total == LIDAR_UART_RX_CAPACITY && head == tail);
}

static void InterruptDuringRead(void)
{
  Feed(2U, 50U); UART4_IRQHandler();
}

static void ConsumerSnapshotDoesNotLoseConcurrentBytes(void)
{
  Reset(); Feed(3U, 1U); UART4_IRQHandler();
  barrier_hook = InterruptDuringRead;
  uint8_t result[10];
  assert(LidarUart_Read(result, sizeof(result)) == 3U);
  assert(result[0] == 1U && result[2] == 3U);
  assert(LidarUart_Read(result, sizeof(result)) == 2U);
  assert(result[0] == 50U && result[1] == 51U);
  Feed(5U, 7U); UART4_IRQHandler(); Feed(5U, 12U);
  LidarUart_FlushRx();
  assert(head == tail && fifo_head == fifo_tail && irq_enabled);
}

static void DispatchAndTransmitBoundsStayConservative(void)
{
  Reset();
  UART_HandleTypeDef other = {.Instance = (USART_TypeDef *)1};
  assert(!LidarUart_RxCallback(&other) && !LidarUart_ErrorCallback(&other));
  assert(!LidarUart_Send(NULL, 1U) && !LidarUart_Send((uint8_t *)"", 0U));
  assert(!LidarUart_Send((uint8_t *)"123456789", 9U));
  assert(tx_count == 0U);
  tx_result = HAL_TIMEOUT;
  assert(!LidarUart_Send((uint8_t *)"AB", 2U));
  assert(error_count == 1U);
  lidar_uart.ErrorCode = HAL_UART_ERROR_FE;
  assert(LidarUart_ErrorCallback(&lidar_uart));
  assert(restart && error_count == 2U && hal_error_bits == HAL_UART_ERROR_FE);
  LidarUart_Poll();
  assert(error_count == 2U && hal_error_bits == HAL_UART_ERROR_FE);
  initialized = false; successful_init = false;
  assert(!LidarUart_Init() && !irq_enabled && error_count == 3U);
}

static void AssertTickDeferredUntilReceptionRestored(void)
{
  assert(!pend_tick_on_disable && !tick_pending && tick_runs == 1U);
  assert(!tick_saw_uart_disabled && irq_enabled && basepri == 0U && primask == 0U);
}

static void ForegroundReceiveMasksCannotBeExtendedByControlTick(void)
{
  Reset(); pend_tick_on_disable = true;
  LidarUartStats stats = LidarUart_GetStats();
  assert(stats.error_count == 0U);
  AssertTickDeferredUntilReceptionRestored();

  Reset(); pend_tick_on_disable = true;
  LidarUart_FlushRx();
  AssertTickDeferredUntilReceptionRestored();

  Reset(); fake_uart4.ISR |= USART_ISR_ORE; UART4_IRQHandler();
  assert(restart && error_count == 1U);
  pend_tick_on_disable = true; LidarUart_Poll();
  assert(!restart && error_count == 1U && hal_error_bits == HAL_UART_ERROR_ORE);
  AssertTickDeferredUntilReceptionRestored();

  Reset(); tx_result = HAL_TIMEOUT; pend_tick_on_disable = true;
  assert(!LidarUart_Send((const uint8_t *)"AB", 2U));
  assert(error_count == 1U);
  AssertTickDeferredUntilReceptionRestored();
}

static void ReceiveLocksPreserveNestingAndExistingMasks(void)
{
  for (unsigned global_mask = 0U; global_mask <= 1U; ++global_mask) {
    Reset(); basepri = EncodedPriority(4U); primask = global_mask;
    LidarUartLock outer = LockUartIrq();
    assert(!irq_enabled && basepri == EncodedPriority(4U) && primask == global_mask);
    LidarUartLock inner = LockUartIrq();
    UnlockUartIrq(inner);
    assert(!irq_enabled && basepri == EncodedPriority(4U) && primask == global_mask);
    UnlockUartIrq(outer);
    assert(irq_enabled && basepri == EncodedPriority(4U) && primask == global_mask);
  }
  Reset(); irq_enabled = 0U;
  LidarUartLock previous_disabled = LockUartIrq();
  UnlockUartIrq(previous_disabled);
  assert(!irq_enabled && basepri == 0U && primask == 0U);
}

int main(void)
{
  BatchesAreBoundedAndPreserveOrder();
  ErrorsLatchBeforeReadsAndRecoveryPreservesCounters();
  ErrorDuringBatchAbortsWithoutDrainingSuspectTail();
  RingOverflowAndCounterWrapAreVisible();
  ConsumerSnapshotDoesNotLoseConcurrentBytes();
  DispatchAndTransmitBoundsStayConservative();
  ForegroundReceiveMasksCannotBeExtendedByControlTick();
  ReceiveLocksPreserveNestingAndExistingMasks();
  puts("lidar_uart_test: PASS");
  return 0;
}
