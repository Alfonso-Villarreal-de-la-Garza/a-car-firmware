#ifndef MANUAL_UART_STM32_H
#define MANUAL_UART_STM32_H

#include "stm32h7xx_hal.h"
#include "../shared/AcManualProtocol/src/AcManualProtocol.h"

bool ManualUart_Init(void);
bool ManualUart_RxCallback(UART_HandleTypeDef *handle);
bool ManualUart_ErrorCallback(UART_HandleTypeDef *handle);
bool ManualUart_Pop(char line[AC_MANUAL_FRAME_BYTES], size_t *length);
void ManualUart_Discard(void);
bool ManualUart_TakeFault(void);
void ManualUart_Recover(void);
void ManualUart_Report(const AcManualStatus *status, uint32_t now);

#endif
