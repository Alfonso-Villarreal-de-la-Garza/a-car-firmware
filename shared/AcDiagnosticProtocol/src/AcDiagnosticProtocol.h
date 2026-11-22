#ifndef AC_DIAGNOSTIC_PROTOCOL_H
#define AC_DIAGNOSTIC_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>

#define AC_DIAGNOSTIC_FRAME_BYTES 320U
#define AC_DIAGNOSTIC_WHEELS 4U
#define AC_DIAGNOSTIC_FIELD_COUNT 27U
/* Canonical formatter bound including LF, excluding the terminating NUL. */
#define AC_DIAGNOSTIC_MAX_FORMATTED_BYTES 205U

/* Diagnostic records are observational. No field authorizes motion or clears
 * a controller fault. A missing record means history is empty, not recovered. */
typedef enum {
  AC_DIAG_SOURCE_NONE = 0,
  AC_DIAG_SOURCE_SUPERVISOR = 1,
  AC_DIAG_SOURCE_MANUAL_TIMEOUT = 2,
  AC_DIAG_SOURCE_LINK = 3,
  AC_DIAG_SOURCE_OUTPUT = 4,
  AC_DIAG_SOURCE_DIAGNOSTIC_LIMIT = 5,
  AC_DIAG_SOURCE_INTERNAL = 6
} AcDiagnosticSource;

typedef struct {
  uint32_t boot_id, reset_flags, event_seq, event_ms;
  uint8_t present, source, manual_reason;
  uint32_t faults;
  uint8_t drivers, bad_feedback, no_response;
  int32_t ref_milli[AC_DIAGNOSTIC_WHEELS];
  int32_t rpm_milli[AC_DIAGNOSTIC_WHEELS];
  uint16_t duty_milli[AC_DIAGNOSTIC_WHEELS];
  /* Publication-time observations, independent of sticky event history. */
  uint8_t live_drivers, current_valid, recovery_ready;
} AcDiagnostic;

static inline bool AcDiagnostic_Valid(const AcDiagnostic *value)
{
  if (value == NULL || value->present > 1U ||
      value->source > AC_DIAG_SOURCE_INTERNAL || value->drivers > 15U ||
      value->bad_feedback > 15U || value->no_response > 15U ||
      value->live_drivers > 15U || value->current_valid > 15U ||
      value->recovery_ready > 1U) { return false; }
  if (value->present != 0U && value->source == AC_DIAG_SOURCE_NONE) { return false; }
  if (value->present == 0U &&
      (value->event_ms != 0U || value->source != AC_DIAG_SOURCE_NONE ||
       value->manual_reason != 0U || value->faults != 0U || value->drivers != 0U ||
       value->bad_feedback != 0U || value->no_response != 0U)) { return false; }
  for (unsigned wheel = 0; wheel < AC_DIAGNOSTIC_WHEELS; ++wheel) {
    if (value->duty_milli[wheel] > 1000U ||
        (value->present == 0U && (value->ref_milli[wheel] != 0 ||
         value->rpm_milli[wheel] != 0 || value->duty_milli[wheel] != 0U))) { return false; }
  }
  return true;
}

static inline uint16_t AcDiagnostic_Crc16(const char *data, size_t length)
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

/* All wire values fit 32 bits, including the full signed RPM/reference domain.
 * This deliberately avoids float and long-long newlib-nano printf support. */
static inline size_t AcDiagnostic_Format(char *destination, size_t capacity,
                                          const AcDiagnostic *value)
{
  if (destination == NULL || !AcDiagnostic_Valid(value)) { return 0; }
  int length = snprintf(destination, capacity,
      "@D1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%" PRIu32 ",%u,%u,%" PRIu32
      ",%u,%u,%u,%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32
      ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%u,%u,%u,%u,%u,%u,%u",
      value->boot_id, value->reset_flags, value->event_seq, (unsigned)value->present,
      value->event_ms, (unsigned)value->source, (unsigned)value->manual_reason,
      value->faults, (unsigned)value->drivers, (unsigned)value->bad_feedback,
      (unsigned)value->no_response, value->ref_milli[0], value->ref_milli[1],
      value->ref_milli[2], value->ref_milli[3], value->rpm_milli[0], value->rpm_milli[1],
      value->rpm_milli[2], value->rpm_milli[3], (unsigned)value->duty_milli[0],
      (unsigned)value->duty_milli[1], (unsigned)value->duty_milli[2],
      (unsigned)value->duty_milli[3], (unsigned)value->live_drivers,
      (unsigned)value->current_valid, (unsigned)value->recovery_ready);
  if (length < 1 || (size_t)length >= capacity || capacity - (size_t)length < 7U) {
    if (capacity != 0U) { destination[0] = '\0'; }
    return 0;
  }
  uint16_t crc = AcDiagnostic_Crc16(destination + 1, (size_t)length - 1U);
  int tail = snprintf(destination + length, capacity - (size_t)length,
                      "*%04X\n", (unsigned)crc);
  return tail == 6 ? (size_t)length + 6U : 0U;
}

static inline bool AcDiagnostic_Unsigned(const char *text, size_t length,
                                          uint32_t maximum, uint32_t *out)
{
  if (text == NULL || out == NULL || length == 0U) { return false; }
  uint32_t value = 0;
  for (size_t index = 0; index < length; ++index) {
    if (text[index] < '0' || text[index] > '9') { return false; }
    unsigned digit = (unsigned)(text[index] - '0');
    if (digit > maximum || value > (maximum - digit) / 10U) { return false; }
    value = value * 10U + digit;
  }
  *out = value;
  return true;
}

static inline bool AcDiagnostic_Signed(const char *text, size_t length, int32_t *out)
{
  if (text == NULL || out == NULL || length == 0U) { return false; }
  bool negative = text[0] == '-';
  if (negative) { ++text; --length; }
  uint32_t magnitude;
  if (!AcDiagnostic_Unsigned(text, length,
      negative ? UINT32_C(2147483648) : INT32_MAX, &magnitude)) { return false; }
  if (negative && magnitude == UINT32_C(2147483648)) { *out = INT32_MIN; }
  else { *out = negative ? -(int32_t)magnitude : (int32_t)magnitude; }
  return true;
}

static inline bool AcDiagnostic_Parse(const char *line, size_t length, AcDiagnostic *out)
{
  if (line == NULL || out == NULL || length == 0U ||
      length >= AC_DIAGNOSTIC_FRAME_BYTES) { return false; }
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
  if (AcDiagnostic_Crc16(line + 1, end - 1U) != expected) { return false; }
  const char *fields[AC_DIAGNOSTIC_FIELD_COUNT];
  size_t sizes[AC_DIAGNOSTIC_FIELD_COUNT];
  size_t cursor = 1U;
  for (unsigned index = 0; index < AC_DIAGNOSTIC_FIELD_COUNT; ++index) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') { ++cursor; }
    fields[index] = line + start;
    sizes[index] = cursor - start;
    if (sizes[index] == 0U) { return false; }
    if (index + 1U < AC_DIAGNOSTIC_FIELD_COUNT) {
      if (cursor == end) { return false; }
      ++cursor;
    } else if (cursor != end) { return false; }
  }
  if (sizes[0] != 2U || fields[0][0] != 'D' || fields[0][1] != '1') { return false; }
  uint32_t numbers[AC_DIAGNOSTIC_FIELD_COUNT] = {0};
  int32_t signed_numbers[AC_DIAGNOSTIC_FIELD_COUNT] = {0};
  for (unsigned index = 1; index < AC_DIAGNOSTIC_FIELD_COUNT; ++index) {
    if (index >= 12U && index <= 19U) {
      if (!AcDiagnostic_Signed(fields[index], sizes[index], &signed_numbers[index])) {
        return false;
      }
    } else if (!AcDiagnostic_Unsigned(fields[index], sizes[index], UINT32_MAX,
                                      &numbers[index])) { return false; }
  }
  if (numbers[4] > 1U || numbers[6] > AC_DIAG_SOURCE_INTERNAL || numbers[7] > UINT8_MAX ||
      numbers[9] > 15U || numbers[10] > 15U || numbers[11] > 15U ||
      numbers[24] > 15U || numbers[25] > 15U || numbers[26] > 1U) { return false; }
  for (unsigned index = 20; index < 24U; ++index) {
    if (numbers[index] > 1000U) { return false; }
  }
  AcDiagnostic value;
  value.boot_id = numbers[1]; value.reset_flags = numbers[2];
  value.event_seq = numbers[3]; value.present = (uint8_t)numbers[4];
  value.event_ms = numbers[5]; value.source = (uint8_t)numbers[6];
  value.manual_reason = (uint8_t)numbers[7]; value.faults = numbers[8];
  value.drivers = (uint8_t)numbers[9]; value.bad_feedback = (uint8_t)numbers[10];
  value.no_response = (uint8_t)numbers[11];
  value.live_drivers = (uint8_t)numbers[24];
  value.current_valid = (uint8_t)numbers[25];
  value.recovery_ready = (uint8_t)numbers[26];
  for (unsigned wheel = 0; wheel < AC_DIAGNOSTIC_WHEELS; ++wheel) {
    value.ref_milli[wheel] = signed_numbers[12U + wheel];
    value.rpm_milli[wheel] = signed_numbers[16U + wheel];
    value.duty_milli[wheel] = (uint16_t)numbers[20U + wheel];
  }
  if (!AcDiagnostic_Valid(&value)) { return false; }
  *out = value;
  return true;
}

#endif
