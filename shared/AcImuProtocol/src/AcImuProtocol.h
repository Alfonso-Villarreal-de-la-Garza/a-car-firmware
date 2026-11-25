#ifndef AC_IMU_PROTOCOL_H
#define AC_IMU_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>

#define AC_IMU_FRAME_BYTES 128U
#define AC_IMU_MAX_SOURCE_AGE_MS 30U
#define AC_IMU_FLAG_PRESENT 1U
#define AC_IMU_FLAG_CONFIGURED 2U
#define AC_IMU_FLAG_SAMPLE_VALID 4U
#define AC_IMU_FLAG_BIAS_VALID 8U
#define AC_IMU_FLAG_YAW_VALID 16U

/* Observational IMU data. Flags and calibration never authorize motion. */
typedef struct {
  uint32_t boot_id, origin_seq, seq, time_ms, age_ms;
  uint8_t flags, calibration, fault;
  int32_t yaw_mdeg, rate_mdps;
} AcImuFrame;

static inline bool AcImu_Valid(const AcImuFrame *value)
{
  if (value == NULL || value->flags > 31U || value->calibration > 3U || value->fault > 6U ||
      value->yaw_mdeg < -180000 || value->yaw_mdeg > 180000 ||
      value->rate_mdps < -500000 || value->rate_mdps > 500000) return false;
  if ((value->flags & AC_IMU_FLAG_YAW_VALID) != 0U) {
    return value->flags == 31U && value->calibration == 2U && value->fault == 0U &&
           value->age_ms <= AC_IMU_MAX_SOURCE_AGE_MS &&
           value->boot_id != 0U && value->origin_seq != 0U;
  }
  return value->flags <= 15U;
}

static inline uint16_t AcImu_Crc16(const char *text, size_t length)
{
  uint16_t crc = 0xffffU;
  for (size_t index = 0; index < length; ++index) {
    crc ^= (uint16_t)((uint16_t)(uint8_t)text[index] << 8);
    for (unsigned bit = 0; bit < 8U; ++bit) {
      uint32_t shifted = (uint32_t)crc << 1;
      crc = (uint16_t)((crc & 0x8000U) != 0U ? shifted ^ 0x1021U : shifted);
    }
  }
  return crc;
}

static inline size_t AcImu_Format(char *out, size_t capacity, const AcImuFrame *value)
{
  if (out == NULL || !AcImu_Valid(value)) return 0;
  int length = snprintf(out, capacity,
      "@I1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
      ",%u,%u,%u,%" PRId32 ",%" PRId32,
      value->boot_id, value->origin_seq, value->seq, value->time_ms, value->age_ms,
      (unsigned)value->flags, (unsigned)value->calibration, (unsigned)value->fault,
      value->yaw_mdeg, value->rate_mdps);
  if (length < 1 || (size_t)length >= capacity || capacity - (size_t)length < 7U) {
    if (capacity != 0U) out[0] = '\0';
    return 0;
  }
  uint16_t crc = AcImu_Crc16(out + 1, (size_t)length - 1U);
  return snprintf(out + length, capacity - (size_t)length, "*%04X\n", (unsigned)crc) == 6 ?
      (size_t)length + 6U : 0U;
}

static inline bool AcImu_Unsigned(const char *text, size_t length, uint32_t limit, uint32_t *out)
{
  if (text == NULL || out == NULL || length == 0U) return false;
  uint32_t value = 0;
  for (size_t index = 0; index < length; ++index) {
    if (text[index] < '0' || text[index] > '9') return false;
    unsigned digit = (unsigned)(text[index] - '0');
    if (digit > limit || value > (limit - digit) / 10U) return false;
    value = value * 10U + digit;
  }
  *out = value;
  return true;
}

static inline bool AcImu_Signed(const char *text, size_t length, int32_t *out)
{
  if (text == NULL || out == NULL || length == 0U) return false;
  bool negative = text[0] == '-';
  if (negative) { ++text; --length; }
  uint32_t value;
  if (!AcImu_Unsigned(text, length,
      negative ? UINT32_C(2147483648) : INT32_MAX, &value)) return false;
  *out = negative ? (value == UINT32_C(2147483648) ? INT32_MIN : -(int32_t)value) : (int32_t)value;
  return true;
}

static inline bool AcImu_Parse(const char *line, size_t length, AcImuFrame *out)
{
  if (line == NULL || out == NULL || length == 0U || length >= AC_IMU_FRAME_BYTES) return false;
  if (line[length - 1U] == '\n') --length;
  if (length != 0U && line[length - 1U] == '\r') --length;
  if (length < 8U || line[0] != '@' || line[length - 5U] != '*') return false;
  uint16_t expected = 0;
  for (size_t index = length - 4U; index < length; ++index) {
    unsigned digit;
    char character = line[index];
    if (character >= '0' && character <= '9') digit = (unsigned)(character - '0');
    else if (character >= 'A' && character <= 'F') digit = (unsigned)(character - 'A' + 10);
    else if (character >= 'a' && character <= 'f') digit = (unsigned)(character - 'a' + 10);
    else return false;
    expected = (uint16_t)((expected << 4) | digit);
  }
  size_t end = length - 5U, cursor = 1U;
  if (AcImu_Crc16(line + 1, end - 1U) != expected) return false;
  uint32_t numbers[11] = {0};
  int32_t signed_numbers[2] = {0};
  for (unsigned field = 0; field < 11U; ++field) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') ++cursor;
    size_t size = cursor - start;
    if (size == 0U) return false;
    if (field == 0U) {
      if (size != 2U || line[start] != 'I' || line[start + 1U] != '1') return false;
    } else if (field >= 9U) {
      if (!AcImu_Signed(line + start, size, &signed_numbers[field - 9U])) return false;
    } else if (!AcImu_Unsigned(line + start, size, UINT32_MAX, &numbers[field])) return false;
    if (field + 1U < 11U) {
      if (cursor == end) return false;
      ++cursor;
    } else if (cursor != end) return false;
  }
  if (numbers[6] > 31U || numbers[7] > 3U || numbers[8] > 6U) return false;
  AcImuFrame value;
  value.boot_id = numbers[1]; value.origin_seq = numbers[2]; value.seq = numbers[3];
  value.time_ms = numbers[4]; value.age_ms = numbers[5];
  value.flags = (uint8_t)numbers[6]; value.calibration = (uint8_t)numbers[7]; value.fault = (uint8_t)numbers[8];
  value.yaw_mdeg = signed_numbers[0]; value.rate_mdps = signed_numbers[1];
  if (!AcImu_Valid(&value)) return false;
  *out = value;
  return true;
}

#endif
