#ifndef ACAR_CONTROL_LOCK_H
#define ACAR_CONTROL_LOCK_H

#include <stdint.h>
#include "stm32h7xx.h"
#include "interrupt_policy.h"

/* The token belongs to the current build's mask register. Always pair calls
 * in stack order. BASEPRI_MAX preserves any stricter pre-existing mask; it
 * never changes PRIMASK, including a global mask established by the caller.
 * The normal driving profiles retain their existing global-mask policy. */
static inline uint32_t ControlLock_Enter(void)
{
#ifdef ACAR_LIDAR_C1
  uint32_t previous = __get_BASEPRI();
  __set_BASEPRI_MAX(ACAR_CONTROL_IRQ_CEILING << (8U - __NVIC_PRIO_BITS));
  __DSB();
  __ISB();
#else
  uint32_t previous = __get_PRIMASK();
  __disable_irq();
#endif
  return previous;
}

static inline void ControlLock_Exit(uint32_t previous)
{
#ifdef ACAR_LIDAR_C1
  __set_BASEPRI(previous);
  __DSB();
  __ISB();
#else
  __set_PRIMASK(previous);
#endif
}

#endif
