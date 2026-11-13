#ifndef ENCODER_MATH_H
#define ENCODER_MATH_H

#include <stdint.h>

/* The net displacement must stay strictly within +/-32768 counts/sample. */
static inline int16_t Encoder_Delta16(uint16_t current, uint16_t previous)
{
  int32_t difference = (int32_t)((uint16_t)(current - previous));
  if (difference >= 32768)
  {
    difference -= 65536;
  }
  return (int16_t)difference;
}

/* Preserve the original 32-bit debugger variable without signed overflow UB. */
static inline int32_t Encoder_WrappedTotal32(int64_t position)
{
  uint32_t low = (uint32_t)position;
  return (low <= INT32_MAX) ? (int32_t)low :
         (int32_t)((int64_t)low - INT64_C(4294967296));
}

static inline float Encoder_Rpm(int16_t delta, float cpr,
                               uint32_t elapsed_cycles, uint32_t clock_hz)
{
  return ((float)delta * 60.0f * (float)clock_hz) /
         (cpr * (float)elapsed_cycles);
}

#endif
