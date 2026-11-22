#ifndef ACAR_IMU_STM32_H
#define ACAR_IMU_STM32_H

#include "bmi088.h"

typedef struct {
  uint32_t kernel_hz, bus_errors, last_hal_error, berr_cleared;
  bool bus_initialized;
  uint8_t scl, sda;
} ImuStm32Info;

bool ImuStm32_Init(void);
void ImuStm32_Process(void);
bool ImuStm32_Calibrate(void);
bool ImuStm32_Zero(void);
Bmi088Sample ImuStm32_Sample(void);
ImuStm32Info ImuStm32_Info(void);

#endif
