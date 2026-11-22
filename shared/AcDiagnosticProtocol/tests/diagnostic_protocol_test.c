#include "../src/AcDiagnosticProtocol.h"

#include <assert.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

static AcDiagnostic Example(void)
{
  AcDiagnostic value;
  memset(&value, 0, sizeof(value));
  value.boot_id = UINT32_MAX;
  value.reset_flags = UINT32_MAX;
  value.event_seq = UINT32_MAX;
  value.event_ms = UINT32_MAX;
  value.present = 1;
  value.source = AC_DIAG_SOURCE_INTERNAL;
  value.manual_reason = UINT8_MAX;
  value.faults = UINT32_MAX;
  value.drivers = value.bad_feedback = value.no_response = 15;
  value.ref_milli[0] = INT32_MIN;
  value.ref_milli[1] = INT32_MAX;
  value.ref_milli[2] = -330000;
  value.ref_milli[3] = 330000;
  value.rpm_milli[0] = INT32_MIN;
  value.rpm_milli[1] = INT32_MAX;
  value.rpm_milli[2] = -1;
  value.rpm_milli[3] = 0;
  value.duty_milli[0] = 0;
  value.duty_milli[1] = 1;
  value.duty_milli[2] = 999;
  value.duty_milli[3] = 1000;
  value.live_drivers = 15;
  value.current_valid = 7;
  value.recovery_ready = 1;
  return value;
}

static void Same(const AcDiagnostic *a, const AcDiagnostic *b)
{
  assert(a->boot_id == b->boot_id && a->reset_flags == b->reset_flags);
  assert(a->event_seq == b->event_seq && a->event_ms == b->event_ms);
  assert(a->present == b->present && a->source == b->source);
  assert(a->manual_reason == b->manual_reason && a->faults == b->faults);
  assert(a->drivers == b->drivers && a->bad_feedback == b->bad_feedback);
  assert(a->no_response == b->no_response);
  assert(a->live_drivers == b->live_drivers && a->current_valid == b->current_valid);
  assert(a->recovery_ready == b->recovery_ready);
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    assert(a->ref_milli[wheel] == b->ref_milli[wheel]);
    assert(a->rpm_milli[wheel] == b->rpm_milli[wheel]);
    assert(a->duty_milli[wheel] == b->duty_milli[wheel]);
  }
}

/* Recompute CRC after a field edit so semantic validation is tested separately
 * from corruption detection. Field zero is the D1 version tag. */
static size_t ChangedField(char destination[AC_DIAGNOSTIC_FRAME_BYTES],
                            const char *frame, unsigned field, const char *replacement)
{
  char payload[AC_DIAGNOSTIC_FRAME_BYTES];
  const char *star = strchr(frame, '*');
  assert(star != NULL);
  size_t payload_size = (size_t)(star - frame - 1);
  memcpy(payload, frame + 1, payload_size);
  payload[payload_size] = '\0';
  size_t start = 0;
  for (unsigned index = 0; index < field; ++index) {
    while (payload[start] != '\0' && payload[start] != ',') { ++start; }
    assert(payload[start] == ',');
    ++start;
  }
  size_t end = start;
  while (payload[end] != '\0' && payload[end] != ',') { ++end; }
  char changed[AC_DIAGNOSTIC_FRAME_BYTES];
  int count = snprintf(changed, sizeof(changed), "%.*s%s%s", (int)start,
                        payload, replacement, payload + end);
  assert(count > 0 && (size_t)count < sizeof(changed));
  uint16_t crc = AcDiagnostic_Crc16(changed, (size_t)count);
  count = snprintf(destination, AC_DIAGNOSTIC_FRAME_BYTES, "@%s*%04X\n",
                     changed, (unsigned)crc);
  assert(count > 0 && (size_t)count < AC_DIAGNOSTIC_FRAME_BYTES);
  return (size_t)count;
}

static void CodecAndBounds(void)
{
  assert(AcDiagnostic_Crc16("123456789", 9) == 0x29b1U);
  AcDiagnostic expected = Example(), parsed;
  char wire[AC_DIAGNOSTIC_FRAME_BYTES];
  size_t length = AcDiagnostic_Format(wire, sizeof(wire), &expected);
  assert(length > 0 && wire[length - 1U] == '\n');
  assert(length < 240U && length + 192U < 480U);
  assert(AcDiagnostic_Parse(wire, length, &parsed));
  Same(&expected, &parsed);
  assert(AcDiagnostic_Parse(wire, length - 1U, &parsed));
  Same(&expected, &parsed);

  char crlf[AC_DIAGNOSTIC_FRAME_BYTES];
  memcpy(crlf, wire, length - 1U);
  crlf[length - 1U] = '\r'; crlf[length] = '\n';
  assert(AcDiagnostic_Parse(crlf, length + 1U, &parsed));
  Same(&expected, &parsed);
  for (size_t index = length - 5U; index < length - 1U; ++index) {
    wire[index] = (char)tolower((unsigned char)wire[index]);
  }
  assert(AcDiagnostic_Parse(wire, length, &parsed));

  /* All negative limits maximize the decimal payload, not just array values. */
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    expected.ref_milli[wheel] = INT32_MIN;
    expected.rpm_milli[wheel] = INT32_MIN;
    expected.duty_milli[wheel] = 1000;
  }
  expected.current_valid = 15;
  length = AcDiagnostic_Format(wire, sizeof(wire), &expected);
  assert(length == AC_DIAGNOSTIC_MAX_FORMATTED_BYTES && length < sizeof(wire));
  printf("Diagnostic maximum formatted size: %zu bytes including LF.\n", length);
  assert(AcDiagnostic_Parse(wire, length, &parsed));
  Same(&expected, &parsed);

  char exact[AC_DIAGNOSTIC_FRAME_BYTES];
  memset(exact, 'X', sizeof(exact));
  assert(AcDiagnostic_Format(exact, length + 1U, &expected) == length);
  assert(exact[length] == '\0' && exact[length + 1U] == 'X');
  assert(AcDiagnostic_Format(exact, length, &expected) == 0U && exact[0] == '\0');
  exact[0] = 'X';
  assert(AcDiagnostic_Format(exact, 0U, &expected) == 0U && exact[0] == 'X');
  assert(AcDiagnostic_Format(NULL, sizeof(exact), &expected) == 0U);
  assert(AcDiagnostic_Format(exact, sizeof(exact), NULL) == 0U);
  assert(!AcDiagnostic_Parse(NULL, length, &parsed));
  assert(!AcDiagnostic_Parse(wire, length, NULL));
  assert(!AcDiagnostic_Parse(wire, AC_DIAGNOSTIC_FRAME_BYTES, &parsed));

  memset(&expected, 0, sizeof(expected));
  expected.boot_id = 99; expected.reset_flags = UINT32_C(0x00fe0000);
  expected.event_seq = 17;
  expected.live_drivers = 4; expected.current_valid = 15; expected.recovery_ready = 1;
  length = AcDiagnostic_Format(wire, sizeof(wire), &expected);
  assert(length > 0 && AcDiagnostic_Parse(wire, length, &parsed));
  Same(&expected, &parsed);
  expected.rpm_milli[3] = 1;
  assert(!AcDiagnostic_Valid(&expected));
  expected.rpm_milli[3] = 0; expected.source = AC_DIAG_SOURCE_SUPERVISOR;
  assert(!AcDiagnostic_Valid(&expected));
}

static void CorruptionAndInvalidFields(void)
{
  AcDiagnostic example = Example(), parsed;
  char wire[AC_DIAGNOSTIC_FRAME_BYTES], changed[AC_DIAGNOSTIC_FRAME_BYTES];
  size_t length = AcDiagnostic_Format(wire, sizeof(wire), &example);
  for (size_t index = 0; index < length - 1U; ++index) {
    memcpy(changed, wire, length + 1U);
    changed[index] ^= 1;
    parsed.boot_id = 12345;
    assert(!AcDiagnostic_Parse(changed, length, &parsed));
    assert(parsed.boot_id == 12345);  // Invalid input never commits partial data.
  }
  for (size_t truncated = 0; truncated < length - 1U; ++truncated) {
    assert(!AcDiagnostic_Parse(wire, truncated, &parsed));
  }
  struct Invalid { unsigned index; const char *text; } invalid[] = {
    {0, "T1"}, {1, "4294967296"}, {2, "-1"}, {3, "+1"},
    {4, "2"}, {4, "0"}, {5, " 1"}, {5, ""},
    {6, "0"}, {6, "7"}, {7, "256"}, {8, "4294967296"},
    {9, "16"}, {10, "16"}, {11, "16"},
    {12, "2147483648"}, {16, "-2147483649"}, {19, "-"},
    {20, "1001"}, {21, "65536"}, {22, "-1"}, {23, "0,0"},
    {24, "16"}, {25, "16"}, {26, "2"}
  };
  for (unsigned index = 0; index < sizeof(invalid) / sizeof(invalid[0]); ++index) {
    size_t used = ChangedField(changed, wire, invalid[index].index, invalid[index].text);
    assert(!AcDiagnostic_Parse(changed, used, &parsed));
  }
  example.duty_milli[0] = 1001;
  assert(AcDiagnostic_Format(changed, sizeof(changed), &example) == 0U);
  example = Example(); example.drivers = 16;
  assert(!AcDiagnostic_Valid(&example));
  example = Example(); example.present = 2;
  assert(!AcDiagnostic_Valid(&example));
}

static uint32_t Random(uint32_t *state)
{
  *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
  return *state;
}

static void GeneratedRoundtrips(void)
{
  uint32_t random = 1783;
  for (unsigned attempt = 0; attempt < 2000; ++attempt) {
    AcDiagnostic value = Example(), parsed;
    value.boot_id = Random(&random); value.reset_flags = Random(&random);
    value.event_seq = Random(&random); value.event_ms = Random(&random);
    value.source = (uint8_t)(1U + Random(&random) % AC_DIAG_SOURCE_INTERNAL);
    value.manual_reason = (uint8_t)Random(&random);
    value.faults = Random(&random);
    value.drivers = (uint8_t)(Random(&random) & 15U);
    value.bad_feedback = (uint8_t)(Random(&random) & 15U);
    value.no_response = (uint8_t)(Random(&random) & 15U);
    value.live_drivers = (uint8_t)(Random(&random) & 15U);
    value.current_valid = (uint8_t)(Random(&random) & 15U);
    value.recovery_ready = (uint8_t)(Random(&random) & 1U);
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
      uint32_t reference = Random(&random), measured = Random(&random);
      value.ref_milli[wheel] = (int32_t)(reference & INT32_MAX);
      value.rpm_milli[wheel] = (int32_t)(measured & INT32_MAX);
      if ((reference & UINT32_C(0x80000000)) != 0U) { value.ref_milli[wheel] *= -1; }
      if ((measured & UINT32_C(0x80000000)) != 0U) { value.rpm_milli[wheel] *= -1; }
      value.duty_milli[wheel] = (uint16_t)(Random(&random) % 1001U);
    }
    char wire[AC_DIAGNOSTIC_FRAME_BYTES];
    size_t length = AcDiagnostic_Format(wire, sizeof(wire), &value);
    assert(length > 0 && AcDiagnostic_Parse(wire, length, &parsed));
    Same(&value, &parsed);
  }
}

int main(void)
{
  CodecAndBounds();
  CorruptionAndInvalidFields();
  GeneratedRoundtrips();
  puts("Diagnostic protocol passed: integer limits, empty history, CRC, malformed/truncated fields, bounded formatting and 2000 roundtrips.");
  return 0;
}
