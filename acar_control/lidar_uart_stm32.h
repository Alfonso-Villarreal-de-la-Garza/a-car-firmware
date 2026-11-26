#ifndef ACAR_LIDAR_UART_STM32_H
#define ACAR_LIDAR_UART_STM32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32h7xx_hal.h"

#define LIDAR_UART_RX_CAPACITY 8192U
#define LIDAR_UART_MAX_COMMAND_BYTES 8U

typedef struct {
  uint32_t rx_bytes;
  uint32_t overruns;       /* Bytes dropped because the software ring was full. */
  uint32_t error_count;    /* HAL receive, initialization, or transmit failures. */
  uint32_t hal_error_bits; /* Cumulative HAL_UART_ERROR_* flags. */
  uint32_t rearm_failures;
  uint32_t rx_level;
} LidarUartStats;

/* UART4 exclusively owns PC10 TX / PC11 RX, AF8, 460800 baud, 8N1.
 * The existing USART234578 kernel clock selection is inherited unchanged.
 * Receive storage is CPU-only; no DMA or cache maintenance is involved. */
bool LidarUart_Init(void);

/* Foreground only. Caller must keep drive disarmed. At most eight bytes and
 * a five-millisecond HAL transmit timeout; no scan data uses this path. */
bool LidarUart_Send(const uint8_t *bytes, size_t length);

/* One foreground consumer; callback is the sole producer. Before accepting
 * a reply/scan, check overruns, error_count and rearm_failures for changes
 * throughout that transaction. A byte loss invalidates its parser state. */
size_t LidarUart_Read(uint8_t *bytes, size_t maximum);
void LidarUart_FlushRx(void);
void LidarUart_Poll(void);
LidarUartStats LidarUart_GetStats(void);

/* Dispatch from the application's HAL callbacks; false means another UART. */
bool LidarUart_RxCallback(UART_HandleTypeDef *handle);
bool LidarUart_ErrorCallback(UART_HandleTypeDef *handle);

#endif
