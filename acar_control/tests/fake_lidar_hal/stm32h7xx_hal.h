#ifndef ACAR_FAKE_LIDAR_HAL_H
#define ACAR_FAKE_LIDAR_HAL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct { volatile uint32_t ISR, RDR, CR1, CR3; } USART_TypeDef;
extern USART_TypeDef fake_uart4;
#define UART4 (&fake_uart4)
#define UART4_IRQn 4
#define GPIOC ((void *)3)
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct {
  uint32_t BaudRate, WordLength, StopBits, Parity, Mode, HwFlowCtl, OverSampling, ClockPrescaler;
} UART_InitTypeDef;
typedef struct { USART_TypeDef *Instance; UART_InitTypeDef Init; uint32_t ErrorCode; } UART_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_PULLUP 1U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_AF8_UART4 8U
#define UART_WORDLENGTH_8B 8U
#define UART_STOPBITS_1 1U
#define UART_PARITY_NONE 0U
#define UART_MODE_TX_RX 3U
#define UART_HWCONTROL_NONE 0U
#define UART_OVERSAMPLING_16 16U
#define UART_PRESCALER_DIV1 1U
#define UART_TXFIFO_THRESHOLD_1_8 1U
#define UART_RXFIFO_THRESHOLD_1_8 1U
#define UART_IT_RXFNE 1U
#define UART_IT_PE 2U
#define UART_IT_ERR 3U
#define UART_IT_RXFT 4U
#define USART_ISR_PE (1U << 0)
#define USART_ISR_FE (1U << 1)
#define USART_ISR_NE (1U << 2)
#define USART_ISR_ORE (1U << 3)
#define USART_ISR_RXNE_RXFNE (1U << 5)
#define UART_CLEAR_PEF USART_ISR_PE
#define UART_CLEAR_FEF USART_ISR_FE
#define UART_CLEAR_NEF USART_ISR_NE
#define UART_CLEAR_OREF USART_ISR_ORE
#define UART_RXDATA_FLUSH_REQUEST 1U
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_PE 1U
#define HAL_UART_ERROR_NE 2U
#define HAL_UART_ERROR_FE 4U
#define HAL_UART_ERROR_ORE 8U

void HAL_NVIC_DisableIRQ(int irq);
void HAL_NVIC_EnableIRQ(int irq);
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority);
uint32_t NVIC_GetEnableIRQ(int irq);
void HAL_GPIO_Init(void *port, GPIO_InitTypeDef *gpio);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UARTEx_SetTxFifoThreshold(UART_HandleTypeDef *uart, uint32_t threshold);
HAL_StatusTypeDef HAL_UARTEx_SetRxFifoThreshold(UART_HandleTypeDef *uart, uint32_t threshold);
HAL_StatusTypeDef HAL_UARTEx_EnableFifoMode(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length, uint32_t timeout);
uint32_t FakeReadRegister(volatile uint32_t *reg);
void FakeClearFlags(UART_HandleTypeDef *uart, uint32_t flags);
void FakeRequest(UART_HandleTypeDef *uart, uint32_t request);
void FakeInterrupt(UART_HandleTypeDef *uart, uint32_t interrupt, bool enable);
void FakeBarrier(void);
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define __HAL_RCC_UART4_CLK_ENABLE() ((void)0)
#define __HAL_UART_CLEAR_FLAG(uart, flags) FakeClearFlags((uart), (flags))
#define __HAL_UART_SEND_REQ(uart, request) FakeRequest((uart), (request))
#define __HAL_UART_ENABLE_IT(uart, interrupt) FakeInterrupt((uart), (interrupt), true)
#define __HAL_UART_DISABLE_IT(uart, interrupt) FakeInterrupt((uart), (interrupt), false)
#define READ_REG(reg) FakeReadRegister(&(reg))
#define __DMB() FakeBarrier()
#endif
