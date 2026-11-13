#ifndef ENCODER_FORMAT_H
#define ENCODER_FORMAT_H

#include <stdint.h>

/* newlib-nano printf does not necessarily support %lld. Output needs 21 bytes. */
static inline void Encoder_FormatPosition(char output[21], int64_t value)
{
  char reverse[20];
  unsigned int digits = 0;
  unsigned int used = 0;
  uint64_t magnitude = (value < 0) ? UINT64_C(0) - (uint64_t)value : (uint64_t)value;
  do
  {
    reverse[digits++] = (char)('0' + magnitude % 10U);
    magnitude /= 10U;
  } while (magnitude != 0U);
  if (value < 0) { output[used++] = '-'; }
  while (digits != 0U) { output[used++] = reverse[--digits]; }
  output[used] = '\0';
}

#endif
