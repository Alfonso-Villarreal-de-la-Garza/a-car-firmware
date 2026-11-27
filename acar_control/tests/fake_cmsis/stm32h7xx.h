#ifndef ACAR_FAKE_CMSIS_STM32H7XX_H
#define ACAR_FAKE_CMSIS_STM32H7XX_H

#include <stdint.h>

#define __NVIC_PRIO_BITS 4U
uint32_t __get_BASEPRI(void);
uint32_t __get_PRIMASK(void);
void __set_BASEPRI_MAX(uint32_t value);
void __set_BASEPRI(uint32_t value);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
void __DSB(void);
void __ISB(void);

#endif
