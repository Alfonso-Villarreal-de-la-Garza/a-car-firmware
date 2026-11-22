#ifndef ENCODER_PERIPHERAL_HEALTH_H
#define ENCODER_PERIPHERAL_HEALTH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Fixed STM32H753 encoder configurations used by encoders_stm32.c. A zero
 * count is legitimate only while its peripheral is clocked and configured.
 * Snapshots keep this check independent of HAL and testable on the host. */
typedef struct {
  bool clock_enabled;
  uint32_t cr1, smcr, ccmr1, ccer, arr, psc, cnt;
} EncoderTimerSnapshot;

typedef struct {
  bool clock_enabled;
  uint32_t cr, cfgr, cfgr2, arr, cnt;
} EncoderLowPowerSnapshot;

static inline bool EncoderTimer_ReadHealthy(const EncoderTimerSnapshot *registers,
                                             uint16_t *count)
{
  if (registers == NULL || count == NULL || !registers->clock_enabled ||
      (registers->cr1 & UINT32_C(1)) == 0U ||
      (registers->smcr & UINT32_C(0x14007)) != UINT32_C(3) ||
      (registers->ccmr1 & UINT32_C(0xffff)) != UINT32_C(0x8181) ||
      (registers->ccer & UINT32_C(0xff)) != UINT32_C(0x11) ||
      registers->arr != UINT16_MAX || registers->psc != 0U) {
    return false;
  }
  /* DIR and status flags can change during normal quadrature operation. */
  *count = (uint16_t)registers->cnt;
  return true;
}

static inline bool EncoderLowPower_ReadHealthy(const EncoderLowPowerSnapshot *registers,
                                                uint16_t *count)
{
  if (registers == NULL || count == NULL || !registers->clock_enabled ||
      (registers->cr & UINT32_C(1)) == 0U ||
      registers->cfgr != UINT32_C(0x01000004) || registers->cfgr2 != 0U ||
      registers->arr != UINT16_MAX) {
    return false;
  }
  /* CNTSTRT is a start command, not a persistent running-status bit. */
  *count = (uint16_t)registers->cnt;
  return true;
}

#endif
