/* Compile with the same missing 64-bit printf macro as newlib-nano. */
#include <inttypes.h>
#undef PRId64
#include "../../shared/AcTelemetryProtocol/src/AcTelemetryProtocol.h"
#include "../../shared/AcManualProtocol/src/AcManualProtocol.h"

#include <assert.h>
#include <string.h>

static size_t Frame(char *out, const char *body)
{
  int length = snprintf(out, AC_TELEMETRY_FRAME_BYTES, "@%s*%04X\n", body,
                        (unsigned)AcTelemetry_Crc16(body, strlen(body)));
  assert(length > 0 && length < (int)AC_TELEMETRY_FRAME_BYTES);
  return (size_t)length;
}

int main(void)
{
  assert(AcTelemetry_Crc16("123456789", 9) == 0x29b1U);
  char decimal[21];
  AcTelemetry_FormatCounts(decimal, INT64_MIN);
  assert(strcmp(decimal, "-9223372036854775808") == 0);
  AcTelemetry_FormatCounts(decimal, INT64_MAX);
  assert(strcmp(decimal, "9223372036854775807") == 0);
  AcTelemetry_FormatCounts(decimal, 0);
  assert(strcmp(decimal, "0") == 0);
  AcTelemetry_FormatCounts(decimal, -1);
  assert(strcmp(decimal, "-1") == 0);
  AcTelemetry_FormatCounts(decimal, INT64_C(4294967296));
  assert(strcmp(decimal, "4294967296") == 0);
  AcTelemetryWheel value = {0};
  value.seq = UINT32_MAX;
  value.time = UINT32_MAX;
  value.wheel = 3;
  value.counts = INT64_MIN;
  value.ab = 3;
  value.errors = UINT32_MAX;
  value.rpm_milli = INT32_MIN;
  value.duty_milli = 1000;
  value.cpr_milli = 1000000000U;
  value.sign = -1;
  value.ref_milli = INT32_MIN;
  value.ramp_milli = INT32_MIN;
  value.kp_bits = 0x7f7fffffU;
  value.ki_bits = 0x7f7fffffU;
  value.kd_bits = 0x7f7fffffU;
  value.state = 3;
  value.faults = UINT32_MAX;
  value.drivers = 15;
  value.valid = 15;
  value.enabled = 1;
  char line[AC_TELEMETRY_FRAME_BYTES];
  size_t length = AcTelemetry_FormatWheel(line, sizeof(line), &value);
  assert(length != 0U);
  AcTelemetryWheel parsed = {0};
  assert(AcTelemetry_ParseWheel(line, length, &parsed));
  assert(parsed.seq == UINT32_MAX && parsed.time == UINT32_MAX && parsed.wheel == 3);
  assert(parsed.counts == INT64_MIN && parsed.rpm_milli == INT32_MIN);
  assert(parsed.ref_milli == INT32_MIN && parsed.ramp_milli == INT32_MIN);
  assert(parsed.errors == UINT32_MAX && parsed.duty_milli == 1000);
  assert(parsed.cpr_milli == 1000000000U && parsed.sign == -1 && parsed.ab == 3);
  assert(parsed.kp_bits == 0x7f7fffffU && parsed.ki_bits == 0x7f7fffffU &&
         parsed.kd_bits == 0x7f7fffffU);
  assert(parsed.state == 3 && parsed.faults == UINT32_MAX && parsed.drivers == 15 &&
         parsed.valid == 15 && parsed.enabled == 1);

  /* Even the largest accepted telemetry/status values fit one 50 ms UART slot. */
  AcManualStatus status = {UINT32_MAX, UINT32_MAX, 4, UINT32_MAX, 15, 17, UINT32_MAX};
  char ack[AC_MANUAL_FRAME_BYTES];
  size_t ack_length = AcManual_FormatStatus(ack, sizeof(ack), &status);
  assert(ack_length != 0U && ack_length + length <= 480U);
  printf("Worst-value UART slot: %u bytes, below 42 ms at 115200 baud\n",
         (unsigned)(ack_length + length));

  value.counts = INT64_MAX;
  value.rpm_milli = INT32_MAX;
  value.ref_milli = INT32_MAX;
  value.ramp_milli = INT32_MAX;
  length = AcTelemetry_FormatWheel(line, sizeof(line), &value);
  assert(AcTelemetry_ParseWheel(line, length - 1U, &parsed));
  assert(parsed.counts == INT64_MAX && parsed.rpm_milli == INT32_MAX);
  char small[8];
  assert(AcTelemetry_FormatWheel(small, sizeof(small), &value) == 0U);
  assert(small[0] == '\0');

  /* A corrupt frame and semantically invalid but correctly CRC'd frames are
   * rejected without replacing the last accepted observation. */
  parsed.seq = 1234;
  line[6] = line[6] == '8' ? '9' : '8';
  assert(!AcTelemetry_ParseWheel(line, length, &parsed));
  assert(parsed.seq == 1234);
  const char *invalid[] = {
      "T1,4294967296,0,0,0,0,0,0,0,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,9223372036854775808,0,0,0,0,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,-9223372036854775809,0,0,0,0,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,2147483648,0,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,-2147483649,0,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,65536,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,1132100,257,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,1132100,1,0,0,2139095040,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,1132100,1,0,0,2143289344,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,1132100,1,0,0,3212836864,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,1132100,1,0,0,0,0,0,0,0,0,15,256",
      "T1,1,0,4,0,0,0,0,0,1132100,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,15,0",
      "T1,1,0,0,0,0,0,0,0,1132100,1,0,0,0,0,0,0,0,0,15,0,1"
  };
  for (unsigned index = 0; index < sizeof(invalid) / sizeof(invalid[0]); ++index) {
    length = Frame(line, invalid[index]);
    assert(!AcTelemetry_ParseWheel(line, length, &parsed));
    assert(parsed.seq == 1234);
  }
  puts("Telemetry protocol CRC, bounds, atomic rejection, int64 and bandwidth tests passed");
  return 0;
}
