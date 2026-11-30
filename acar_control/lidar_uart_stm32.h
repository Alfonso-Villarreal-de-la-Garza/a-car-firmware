#ifndef ACAR_LIDAR_UART_STM32_H
#define ACAR_LIDAR_UART_STM32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32h7xx_hal.h"

#define LIDAR_UART_RX_CAPACITY 8192U
#define LIDAR_UART_MAX_COMMAND_BYTES 8U
#define LIDAR_UART_IRQ_MAX_BYTES 32U

typedef struct {
  uint32_t rx_bytes;
  uint32_t overruns;       /* Bytes dropped because the software ring was full. */
  uint32_t error_count;    /* Receive error episodes, initialization/TX failures. */
  uint32_t hal_error_bits; /* Cumulative HAL_UART_ERROR_* flags. */
  uint32_t rearm_failures;
  uint32_t rx_level;
  uint32_t irq_count;
  uint32_t irq_max_bytes;
} LidarUartStats;

/* UART4 exclusively owns PC10 TX / PC11 RX, AF8, 460800 baud, 8N1.
 * The existing USART234578 kernel clock selection is inherited unchanged.
 * Receive storage is CPU-only; no DMA or cache maintenance is involved. */
bool LidarUart_Init(void);

/* Foreground only. The command caller gates a new scan on standstill; STOP
 * remains available while driving in the timed mapping candidate. At most
 * eight bytes and a five-millisecond HAL transmit timeout; no scan data uses
 * this path. */
bool LidarUart_Send(const uint8_t *bytes, size_t length);

/* One foreground consumer; UART4 IRQ is the sole producer. It drains a
 * bounded FIFO batch without a per-byte HAL receive completion/rearm gap.
 * Before accepting
 * a reply/scan, check overruns, error_count and rearm_failures for changes
 * throughout that transaction. A byte loss invalidates its parser state. */
size_t LidarUart_Read(uint8_t *bytes, size_t maximum);
void LidarUart_FlushRx(void);
void LidarUart_Poll(void);
LidarUartStats LidarUart_GetStats(void);

/* Compatibility dispatch from HAL callbacks; direct FIFO reception does not
 * invoke them. An unexpected callback for UART4 invalidates reception. */
bool LidarUart_RxCallback(UART_HandleTypeDef *handle);
bool LidarUart_ErrorCallback(UART_HandleTypeDef *handle);

#endif
