#ifndef AC_TELEMETRY_PROTOCOL_H
#define AC_TELEMETRY_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>

#define AC_TELEMETRY_FRAME_BYTES 384U

/* Four frames with the same seq/time form one atomic LF, RF, LB, RB snapshot.
 * They are observational: no telemetry field authorizes motor motion. */
typedef struct {
  uint32_t seq, time;
  uint8_t wheel;
  int64_t counts;
  uint8_t ab;
  uint32_t errors;
  int32_t rpm_milli;
  uint16_t duty_milli;
  uint32_t cpr_milli;
  int8_t sign;
  int32_t ref_milli, ramp_milli;
  uint32_t kp_bits, ki_bits, kd_bits;
  uint8_t state;
  uint32_t faults;
  uint8_t drivers, valid, enabled;
} AcTelemetryWheel;

static inline uint16_t AcTelemetry_Crc16(const char *data, size_t length)
{
  uint16_t crc = 0xffffU;
  for (size_t index = 0; index < length; ++index) {
    crc ^= (uint16_t)((uint16_t)(uint8_t)data[index] << 8);
    for (unsigned bit = 0; bit < 8U; ++bit) {
      uint32_t shifted = (uint32_t)crc << 1;
      crc = (uint16_t)((crc & 0x8000U) ? shifted ^ 0x1021U : shifted);
    }
  }
  return crc;
}

static inline bool AcTelemetry_Unsigned(const char *text, size_t size,
                                         uint64_t maximum, uint64_t *out)
{
  if (size == 0U) { return false; }
  uint64_t value = 0;
  for (size_t index = 0; index < size; ++index) {
    if (text[index] < '0' || text[index] > '9') { return false; }
    unsigned digit = (unsigned)(text[index] - '0');
    if (digit > maximum || value > (maximum - digit) / 10U) { return false; }
    value = value * 10U + digit;
  }
  *out = value;
  return true;
}

static inline bool AcTelemetry_Signed(const char *text, size_t size,
                                       int64_t minimum, int64_t maximum, int64_t *out)
{
  bool negative = size != 0U && text[0] == '-';
  if (negative) { ++text; --size; }
  uint64_t limit = negative ? (uint64_t)(-(minimum + 1)) + 1U : (uint64_t)maximum;
  uint64_t value;
  if (!AcTelemetry_Unsigned(text, size, limit, &value)) { return false; }
  if (negative && value == UINT64_C(0x8000000000000000)) { *out = INT64_MIN; }
  else { *out = negative ? -(int64_t)value : (int64_t)value; }
  return true;
}

static inline bool AcTelemetry_Valid(const AcTelemetryWheel *value)
{
  uint32_t gains[3] = {value->kp_bits, value->ki_bits, value->kd_bits};
  for (unsigned index = 0; index < 3U; ++index) {
    if ((gains[index] & UINT32_C(0x80000000)) != 0U ||
        (gains[index] & UINT32_C(0x7f800000)) == UINT32_C(0x7f800000)) { return false; }
  }
  return value->wheel < 4U && value->ab <= 3U && value->duty_milli <= 1000U &&
         value->cpr_milli >= 1000U && value->cpr_milli <= 1000000000U &&
         (value->sign == 1 || value->sign == -1) && value->state <= 3U &&
         value->drivers <= 15U && value->valid <= 15U && value->enabled <= 1U;
}

/* newlib-nano may omit both PRId64 and long-long printf conversion support.
 * Encode the complete signed 64-bit domain without relying on either. */
static inline void AcTelemetry_FormatCounts(char destination[21], int64_t counts)
{
  bool negative = counts < 0;
  uint64_t magnitude = negative ? (uint64_t)(-(counts + 1)) + 1U : (uint64_t)counts;
  char reverse[20];
  unsigned digits = 0;
  do {
    reverse[digits++] = (char)('0' + magnitude % 10U);
    magnitude /= 10U;
  } while (magnitude != 0U);
  unsigned used = 0;
  if (negative) { destination[used++] = '-'; }
  while (digits != 0U) { destination[used++] = reverse[--digits]; }
  destination[used] = '\0';
}

static inline size_t AcTelemetry_FormatWheel(char *destination, size_t capacity,
                                               const AcTelemetryWheel *value)
{
  if (destination == NULL || value == NULL || !AcTelemetry_Valid(value)) { return 0; }
  char counts[21];
  AcTelemetry_FormatCounts(counts, value->counts);
  int length = snprintf(destination, capacity,
      "@T1,%" PRIu32 ",%" PRIu32 ",%u,%s,%u,%" PRIu32
      ",%" PRId32 ",%u,%" PRIu32 ",%d,%" PRId32 ",%" PRId32
      ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%" PRIu32 ",%u,%u,%u",
      value->seq, value->time, (unsigned)value->wheel, counts,
      (unsigned)value->ab, value->errors, value->rpm_milli,
      (unsigned)value->duty_milli, value->cpr_milli, value->sign,
      value->ref_milli, value->ramp_milli, value->kp_bits, value->ki_bits,
      value->kd_bits, (unsigned)value->state, value->faults,
      (unsigned)value->drivers, (unsigned)value->valid, (unsigned)value->enabled);
  if (length < 1 || (size_t)length >= capacity || capacity - (size_t)length < 7U) {
    if (capacity != 0U) { destination[0] = '\0'; }
    return 0;
  }
  uint16_t crc = AcTelemetry_Crc16(destination + 1, (size_t)length - 1U);
  int tail = snprintf(destination + length, capacity - (size_t)length, "*%04X\n", (unsigned)crc);
  return tail == 6 ? (size_t)length + 6U : 0U;
}

static inline bool AcTelemetry_ParseWheel(const char *line, size_t length,
                                             AcTelemetryWheel *out)
{
  if (line == NULL || out == NULL || length == 0U || length >= AC_TELEMETRY_FRAME_BYTES) {
    return false;
  }
  if (line[length - 1U] == '\n') { --length; }
  if (length != 0U && line[length - 1U] == '\r') { --length; }
  if (length < 8U || line[0] != '@' || line[length - 5U] != '*') { return false; }
  uint16_t expected = 0;
  for (size_t index = length - 4U; index < length; ++index) {
    char digit = line[index];
    unsigned value;
    if (digit >= '0' && digit <= '9') { value = (unsigned)(digit - '0'); }
    else if (digit >= 'A' && digit <= 'F') { value = (unsigned)(digit - 'A' + 10); }
    else if (digit >= 'a' && digit <= 'f') { value = (unsigned)(digit - 'a' + 10); }
    else { return false; }
    expected = (uint16_t)((expected << 4) | value);
  }
  size_t end = length - 5U;
  if (AcTelemetry_Crc16(line + 1, end - 1U) != expected) { return false; }
  const char *fields[21];
  size_t sizes[21];
  size_t cursor = 1U;
  for (unsigned index = 0; index < 21U; ++index) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') { ++cursor; }
    fields[index] = line + start;
    sizes[index] = cursor - start;
    if (sizes[index] == 0U) { return false; }
    if (index < 20U) {
      if (cursor == end) { return false; }
      ++cursor;
    } else if (cursor != end) { return false; }
  }
  if (sizes[0] != 2U || fields[0][0] != 'T' || fields[0][1] != '1') { return false; }
  uint64_t numbers[21] = {0};
  int64_t signed_numbers[21] = {0};
  for (unsigned index = 1; index < 21U; ++index) {
    if (index == 4U || index == 7U || index == 10U || index == 11U || index == 12U) {
      int64_t minimum = index == 4U ? INT64_MIN : INT32_MIN;
      int64_t maximum = index == 4U ? INT64_MAX : INT32_MAX;
      if (!AcTelemetry_Signed(fields[index], sizes[index], minimum, maximum,
                              &signed_numbers[index])) { return false; }
    } else if (!AcTelemetry_Unsigned(fields[index], sizes[index], UINT32_MAX,
                                       &numbers[index])) { return false; }
  }
  if (numbers[3] > 3U || numbers[5] > 3U || numbers[8] > 1000U ||
      (signed_numbers[10] != 1 && signed_numbers[10] != -1) ||
      numbers[16] > 3U || numbers[18] > 15U || numbers[19] > 15U || numbers[20] > 1U) {
    return false;
  }
  AcTelemetryWheel value;
  value.seq = (uint32_t)numbers[1]; value.time = (uint32_t)numbers[2];
  value.wheel = (uint8_t)numbers[3]; value.counts = signed_numbers[4];
  value.ab = (uint8_t)numbers[5]; value.errors = (uint32_t)numbers[6];
  value.rpm_milli = (int32_t)signed_numbers[7]; value.duty_milli = (uint16_t)numbers[8];
  value.cpr_milli = (uint32_t)numbers[9]; value.sign = (int8_t)signed_numbers[10];
  value.ref_milli = (int32_t)signed_numbers[11]; value.ramp_milli = (int32_t)signed_numbers[12];
  value.kp_bits = (uint32_t)numbers[13]; value.ki_bits = (uint32_t)numbers[14];
  value.kd_bits = (uint32_t)numbers[15]; value.state = (uint8_t)numbers[16];
  value.faults = (uint32_t)numbers[17]; value.drivers = (uint8_t)numbers[18];
  value.valid = (uint8_t)numbers[19]; value.enabled = (uint8_t)numbers[20];
  if (!AcTelemetry_Valid(&value)) { return false; }
  *out = value;
  return true;
}

#endif
