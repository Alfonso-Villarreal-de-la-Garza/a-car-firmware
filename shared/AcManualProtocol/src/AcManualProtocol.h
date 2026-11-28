#ifndef AC_MANUAL_PROTOCOL_H
#define AC_MANUAL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>

#define AC_MANUAL_FRAME_BYTES 192U
#define AC_MANUAL_REQUIRED_FLAGS 7U
#define AC_MANUAL_RECOVERY_FLAGS 6U
#define AC_MANUAL_FLAG_FULL_POWER 8U
#define AC_MANUAL_KNOWN_FLAGS 15U
#define AC_MANUAL_NORMAL_MAX_RPM 80
#define AC_MANUAL_FULL_MAX_RPM 330
#define AC_MANUAL_HIGH_OUTPUT_LIMIT 1.0f
#define AC_MANUAL_MAX_RPM AC_MANUAL_FULL_MAX_RPM

typedef enum {
  AC_MANUAL_DISARMED = 0, AC_MANUAL_READY = 1, AC_MANUAL_RUNNING = 2,
  AC_MANUAL_WAITING_REVERSAL = 3, AC_MANUAL_FAULT = 4
} AcManualState;

typedef enum {
  AC_MANUAL_REASON_NONE = 0, AC_MANUAL_REASON_HELLO = 1,
  AC_MANUAL_REASON_AUTHORIZED = 2, AC_MANUAL_REASON_STOPPED = 3,
  AC_MANUAL_REASON_FLAGS = 4, AC_MANUAL_REASON_SESSION = 5,
  AC_MANUAL_REASON_SEQUENCE = 6, AC_MANUAL_REASON_CRC = 7,
  AC_MANUAL_REASON_NOT_AUTHORIZED = 8, AC_MANUAL_REASON_CALIBRATION = 9,
  AC_MANUAL_REASON_FEEDBACK = 10, AC_MANUAL_REASON_USB_OWNER = 11,
  AC_MANUAL_REASON_FAULT = 12, AC_MANUAL_REASON_TIMEOUT = 13,
  AC_MANUAL_REASON_REVERSAL = 14, AC_MANUAL_REASON_INPUT = 15,
  AC_MANUAL_REASON_FRAME = 16, AC_MANUAL_REASON_REPLAY = 17,
  AC_MANUAL_REASON_RECOVERED = 18, AC_MANUAL_REASON_RECOVERY_REJECTED = 19
} AcManualReason;

typedef struct {
  uint32_t session, seq, input;
  uint8_t flags;
  char op;
  int16_t left, right;
} AcManualCommand;

typedef struct {
  uint32_t session, ackseq, state, faults, valid, reason, uptime;
} AcManualStatus;

static inline uint16_t AcManual_Crc16(const char *data, size_t length)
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

static inline bool AcManual_SequenceNewer(uint32_t current, uint32_t previous)
{
  uint32_t difference = current - previous;
  return difference != 0U && difference < UINT32_C(0x80000000);
}

static inline bool AcManual_ReadUnsigned(const char *text, size_t length, uint32_t *out)
{
  if (length == 0U) { return false; }
  uint32_t value = 0;
  for (size_t index = 0; index < length; ++index) {
    if (text[index] < '0' || text[index] > '9') { return false; }
    unsigned digit = (unsigned)(text[index] - '0');
    if (value > (UINT32_MAX - digit) / 10U) { return false; }
    value = value * 10U + digit;
  }
  *out = value;
  return true;
}

static inline bool AcManual_ReadRpm(const char *text, size_t length, int16_t *out)
{
  bool negative = length != 0U && text[0] == '-';
  uint32_t value;
  if (negative) { ++text; --length; }
  if (!AcManual_ReadUnsigned(text, length, &value) || value > AC_MANUAL_MAX_RPM) {
    return false;
  }
  *out = (int16_t)(negative ? -(int32_t)value : (int32_t)value);
  return true;
}

static inline bool AcManual_Fields(const char *line, size_t length,
                                    const char *fields[8], size_t sizes[8])
{
  if (line == NULL || length == 0U || length >= AC_MANUAL_FRAME_BYTES) { return false; }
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
  if (AcManual_Crc16(line + 1, end - 1U) != expected) { return false; }
  size_t cursor = 1;
  for (unsigned field = 0; field < 8U; ++field) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') { ++cursor; }
    fields[field] = line + start;
    sizes[field] = cursor - start;
    if (sizes[field] == 0U) { return false; }
    if (field < 7U) {
      if (cursor == end) { return false; }
      ++cursor;
    } else if (cursor != end) { return false; }
  }
  return true;
}

static inline bool AcManual_ParseCommand(const char *line, size_t length, AcManualCommand *out)
{
  const char *fields[8];
  size_t sizes[8];
  AcManualCommand result = {0, 0, 0, 0, 0, 0, 0};
  uint32_t flags;
  if (out == NULL || !AcManual_Fields(line, length, fields, sizes) ||
      sizes[0] != 2U || fields[0][0] != 'M' || fields[0][1] != '1' ||
      !AcManual_ReadUnsigned(fields[1], sizes[1], &result.session) ||
      !AcManual_ReadUnsigned(fields[2], sizes[2], &result.seq) ||
      !AcManual_ReadUnsigned(fields[3], sizes[3], &result.input) ||
      !AcManual_ReadUnsigned(fields[4], sizes[4], &flags) || flags > AC_MANUAL_KNOWN_FLAGS ||
      sizes[5] != 1U ||
      !AcManual_ReadRpm(fields[6], sizes[6], &result.left) ||
      !AcManual_ReadRpm(fields[7], sizes[7], &result.right)) { return false; }
  result.flags = (uint8_t)flags;
  result.op = fields[5][0];
  if (result.op != 'H' && result.op != 'A' && result.op != 'D' &&
      result.op != 'S' && result.op != 'R' && result.op != 'P' && result.op != 'G' &&
      result.op != 'X' && result.op != 'C' && result.op != 'K') {
    return false;
  }
  int limit = result.op == 'D' && (result.flags & AC_MANUAL_FLAG_FULL_POWER) != 0U ?
      AC_MANUAL_FULL_MAX_RPM : AC_MANUAL_NORMAL_MAX_RPM;
  if (result.left < -limit || result.left > limit ||
      result.right < -limit || result.right > limit) { return false; }
  if (result.op == 'R' && (result.flags != AC_MANUAL_RECOVERY_FLAGS ||
      result.left != 0 || result.right != 0)) { return false; }
  /* P only requests the already committed path under fresh physical input.
   * The STM32 intercepts it; it is never a wheel command or USB passthrough. */
  if ((result.op == 'P' || result.op == 'G' || result.op == 'X' || result.op == 'C' || result.op == 'K') &&
      (!result.session || !result.input || (result.flags != 6U && result.flags != 7U) ||
       result.left != 0 || result.right != 0)) return false;
  *out = result;
  return true;
}

static inline bool AcManual_ParseStatus(const char *line, size_t length, AcManualStatus *out)
{
  const char *fields[8];
  size_t sizes[8];
  AcManualStatus result = {0, 0, 0, 0, 0, 0, 0};
  if (out == NULL || !AcManual_Fields(line, length, fields, sizes) ||
      sizes[0] != 2U || fields[0][0] != 'S' || fields[0][1] != '1' ||
      !AcManual_ReadUnsigned(fields[1], sizes[1], &result.session) ||
      !AcManual_ReadUnsigned(fields[2], sizes[2], &result.ackseq) ||
      !AcManual_ReadUnsigned(fields[3], sizes[3], &result.state) || result.state > 4U ||
      !AcManual_ReadUnsigned(fields[4], sizes[4], &result.faults) ||
      !AcManual_ReadUnsigned(fields[5], sizes[5], &result.valid) || result.valid > 15U ||
      !AcManual_ReadUnsigned(fields[6], sizes[6], &result.reason) || result.reason > 19U ||
      !AcManual_ReadUnsigned(fields[7], sizes[7], &result.uptime)) { return false; }
  *out = result;
  return true;
}

static inline size_t AcManual_FinishFrame(char *destination, size_t capacity, int length)
{
  if (length < 1 || (size_t)length >= capacity || capacity - (size_t)length < 7U) {
    if (capacity != 0U) { destination[0] = '\0'; }
    return 0;
  }
  uint16_t crc = AcManual_Crc16(destination + 1, (size_t)length - 1U);
  int tail = snprintf(destination + length, capacity - (size_t)length, "*%04X\n", (unsigned)crc);
  return tail == 6 ? (size_t)length + 6U : 0U;
}

static inline size_t AcManual_FormatCommand(char *destination, size_t capacity, const AcManualCommand *command)
{
  if (destination == NULL || command == NULL) { return 0; }
  int length = snprintf(destination, capacity, "@M1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%c,%d,%d",
      command->session, command->seq, command->input, command->flags,
      command->op, command->left, command->right);
  return AcManual_FinishFrame(destination, capacity, length);
}

static inline size_t AcManual_FormatStatus(char *destination, size_t capacity, const AcManualStatus *status)
{
  if (destination == NULL || status == NULL) { return 0; }
  int length = snprintf(destination, capacity, "@S1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
      status->session, status->ackseq, status->state, status->faults,
      status->valid, status->reason, status->uptime);
  return AcManual_FinishFrame(destination, capacity, length);
}

#endif
