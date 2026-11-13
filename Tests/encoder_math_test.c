/* Native test of the same arithmetic compiled into the STM32 firmware. */
#include "../Core/Inc/encoder_math.h"
#include "../Core/Inc/encoder_format.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
  char position_text[21];
  assert(Encoder_Delta16(0, 65535) == 1);
  assert(Encoder_Delta16(65535, 0) == -1);
  assert(Encoder_Delta16(2, 65530) == 8);
  assert(Encoder_Delta16(65530, 2) == -8);
  assert(Encoder_Delta16(32767, 0) == 32767);
  assert(Encoder_Delta16(0, 32767) == -32767);
  assert(Encoder_Delta16(42, 42) == 0);
  assert(Encoder_WrappedTotal32(INT64_C(2147483648)) == INT32_MIN);
  assert(Encoder_WrappedTotal32(-INT64_C(2147483649)) == INT32_MAX);
  assert(Encoder_WrappedTotal32(INT64_C(4294967296)) == 0);
  assert(fabs(Encoder_Rpm(64, 1132.1f, 640000, 64000000) - 339.19265) < .001);
  assert(fabs(Encoder_Rpm(-64, 1132.1f, 640000, 64000000) + 339.19265) < .001);
  assert(Encoder_Rpm(0, 1132.1f, 640000, 64000000) == 0.0f);
  /* Unsigned cycle subtraction survives a 32-bit DWT wrap. */
  assert((uint32_t)(320000U - 4294647296U) == 640000U);
  Encoder_FormatPosition(position_text, INT64_MIN);
  assert(strcmp(position_text, "-9223372036854775808") == 0);
  Encoder_FormatPosition(position_text, INT64_MAX);
  assert(strcmp(position_text, "9223372036854775807") == 0);
  Encoder_FormatPosition(position_text, 0);
  assert(strcmp(position_text, "0") == 0);
  puts("PASS: 17 encoder checks (wrap, direction, units, cycle rollover, 64-bit CSV)");
  return 0;
}
