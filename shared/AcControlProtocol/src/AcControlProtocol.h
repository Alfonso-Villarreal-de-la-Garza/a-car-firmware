#ifndef AC_CONTROL_PROTOCOL_H
#define AC_CONTROL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>

#define AC_CONTROL_FRAME_BYTES 192U
#define AC_CONTROL_NAVIGATION_BYTES 256U
#define AC_CONTROL_HEADING_BYTES 256U
#define AC_CONTROL_ECHO_MAX_AGE_MS 600U
#define AC_CONTROL_LEASE_MS 300U

typedef enum {
  AC_CONTROL_PID = 1, AC_CONTROL_NAV_START = 2, AC_CONTROL_STOP = 3,
  AC_CONTROL_HEARTBEAT = 4, AC_CONTROL_IMU_CAL = 5, AC_CONTROL_NAV_ZERO = 6,
  AC_CONTROL_HEADING_START = 7, AC_CONTROL_HEADING_PID = 8
} AcControlOperation;
typedef enum {
  AC_CONTROL_OK = 0, AC_CONTROL_FORMAT = 1, AC_CONTROL_IDENTITY = 2,
  AC_CONTROL_STALE = 3, AC_CONTROL_BUSY = 4, AC_CONTROL_GUARD = 5,
  AC_CONTROL_STATE = 6, AC_CONTROL_RANGE = 7, AC_CONTROL_TIMEOUT = 8,
  AC_CONTROL_UART = 9, AC_CONTROL_REPLAY = 10, AC_CONTROL_UNSUPPORTED = 11
} AcControlResult;

/* Commands are bounded observations of user intent, never arbitrary UART text.
   PID a/b/c are IEEE-754 binary32 bit patterns. NAV_START a/b are mm/mm/s.
   The receiver and car independently bind sessions and check freshness. */
typedef struct {
  uint32_t client_session, request, car_session, boot_id, telemetry_sequence;
  uint32_t op, wheel, a, b, c;
} AcControlCommand;
typedef struct {
  uint32_t client_session, request, op, status, boot_id, detail;
} AcControlAck;
typedef enum {
  AC_CONTROL_NAV_IDLE = 0, AC_CONTROL_NAV_RUNNING = 1, AC_CONTROL_NAV_COMPLETE = 2,
  AC_CONTROL_NAV_STOPPED = 3, AC_CONTROL_NAV_FAULT = 4
} AcControlNavigationState;
typedef struct {
  uint32_t boot_id, frame_seq, seq, time_ms, state, reason, flags;
  int32_t x_mm, y_mm, heading_mdeg;
  uint32_t goal_mm;
  int32_t progress_mm, lateral_mm, heading_error_mdeg;
  int32_t left_rpm_milli, right_rpm_milli, remaining_mm;
} AcControlNavigation;

typedef struct {
  uint32_t boot_id, frame_seq, seq, time_ms, mode;
  int32_t target_mdeg, error_mdeg, rate_mdps, omega_mrad_s, integral_mrad_s;
  uint32_t kp_bits, ki_bits, kd_bits, settled;
} AcControlHeading;

static inline uint16_t AcControl_Crc16(const char *data, size_t length) {
  uint16_t crc = 0xffffU;
  for (size_t i = 0; i < length; ++i) {
    crc ^= (uint16_t)((uint16_t)(uint8_t)data[i] << 8);
    for (unsigned bit = 0; bit < 8U; ++bit) {
      uint32_t shifted = (uint32_t)crc << 1;
      crc = (uint16_t)((crc & 0x8000U) ? shifted ^ 0x1021U : shifted);
    }
  }
  return crc;
}
static inline bool AcControl_SequenceNewer(uint32_t current, uint32_t previous) {
  uint32_t delta = current - previous;
  return delta != 0U && delta < UINT32_C(0x80000000);
}
static inline uint32_t AcControl_FloatBits(float value) {
  uint32_t bits = 0; memcpy(&bits, &value, sizeof(bits)); return bits;
}
static inline float AcControl_BitsFloat(uint32_t bits) {
  float value = 0; memcpy(&value, &bits, sizeof(bits)); return value;
}
static inline bool AcControl_FiniteFloatBits(uint32_t bits) {
  return (bits & UINT32_C(0x7f800000)) != UINT32_C(0x7f800000);
}
static inline bool AcControl_HeadingGainAllowed(uint32_t bits, float maximum) {
  return !(bits & UINT32_C(0x80000000)) && AcControl_FiniteFloatBits(bits) &&
      AcControl_BitsFloat(bits) <= maximum;
}
static inline bool AcControl_HeadingGainsAllowed(uint32_t kp, uint32_t ki, uint32_t kd) {
  return AcControl_HeadingGainAllowed(kp, 10.0f) && AcControl_BitsFloat(kp) >= 0.001f &&
      AcControl_HeadingGainAllowed(ki, 3.0f) && AcControl_HeadingGainAllowed(kd, 3.0f);
}
static inline bool AcControl_Unsigned(const char *text, size_t length, uint32_t *out) {
  if (!text || !out || !length) return false;
  uint32_t value = 0;
  for (size_t i = 0; i < length; ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    unsigned digit = (unsigned)(text[i] - '0');
    if (value > (UINT32_MAX - digit) / 10U) return false;
    value = value * 10U + digit;
  }
  *out = value; return true;
}
static inline bool AcControl_ReadFields(const char *line, size_t length,
                                        char kind, uint32_t *values, unsigned count) {
  if (!line || !values || length == 0U || length >= AC_CONTROL_FRAME_BYTES) return false;
  if (line[length - 1U] == '\n') --length;
  if (length && line[length - 1U] == '\r') --length;
  if (length < 9U || line[0] != '@' || line[1] != kind || line[2] != '1' ||
      line[3] != ',' || line[length - 5U] != '*') return false;
  uint16_t expected = 0;
  for (size_t i = length - 4U; i < length; ++i) {
    char c = line[i]; unsigned digit;
    if (c >= '0' && c <= '9') digit = (unsigned)(c - '0');
    else if (c >= 'a' && c <= 'f') digit = (unsigned)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') digit = (unsigned)(c - 'A' + 10);
    else return false;
    expected = (uint16_t)((expected << 4) | digit);
  }
  size_t end = length - 5U, cursor = 4U;
  if (AcControl_Crc16(line + 1U, end - 1U) != expected) return false;
  for (unsigned field = 0; field < count; ++field) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') ++cursor;
    if (!AcControl_Unsigned(line + start, cursor - start, &values[field])) return false;
    if (field + 1U < count) { if (cursor == end) return false; ++cursor; }
    else if (cursor != end) return false;
  }
  return true;
}
static inline bool AcControl_Signed(const char *text, size_t length, int32_t *out) {
  if (!text || !length || !out) return false;
  bool negative = text[0] == '-';
  if (negative) { ++text; --length; }
  uint32_t value;
  if (!AcControl_Unsigned(text, length, &value) ||
      value > (negative ? UINT32_C(2147483648) : INT32_MAX)) return false;
  *out = negative ? (value == UINT32_C(2147483648) ? INT32_MIN : -(int32_t)value) : (int32_t)value;
  return true;
}
static inline bool AcControl_ValidCommand(const AcControlCommand *v) {
  return v && v->client_session != 0U && v->request != 0U && v->car_session != 0U &&
      v->boot_id != 0U && v->op >= AC_CONTROL_PID && v->op <= AC_CONTROL_HEADING_PID &&
      (v->op == AC_CONTROL_PID ? v->wheel < 4U : v->wheel == 0U);
}
static inline bool AcControl_ParseCommand(const char *line, size_t length, AcControlCommand *out) {
  uint32_t n[10];
  if (!out || !AcControl_ReadFields(line, length, 'C', n, 10U)) return false;
  AcControlCommand value = {n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9]};
  if (!AcControl_ValidCommand(&value)) return false;
  *out = value; return true;
}
static inline bool AcControl_ParseAck(const char *line, size_t length, AcControlAck *out) {
  uint32_t n[6];
  if (!out || !AcControl_ReadFields(line, length, 'A', n, 6U) || n[0] == 0U || n[1] == 0U ||
      n[2] < AC_CONTROL_PID || n[2] > AC_CONTROL_HEADING_PID || n[3] > 255U) return false;
  AcControlAck value = {n[0], n[1], n[2], n[3], n[4], n[5]};
  *out = value; return true;
}
static inline size_t AcControl_Finish(char *out, size_t capacity, int length) {
  if (length < 1 || (size_t)length >= capacity || capacity - (size_t)length < 7U) {
    if (capacity) out[0] = '\0';
    return 0U;
  }
  uint16_t crc = AcControl_Crc16(out + 1, (size_t)length - 1U);
  return snprintf(out + length, capacity - (size_t)length, "*%04X\n", (unsigned)crc) == 6 ?
      (size_t)length + 6U : 0U;
}
static inline size_t AcControl_FormatCommand(char *out, size_t capacity, const AcControlCommand *v) {
  if (!out || !AcControl_ValidCommand(v)) return 0U;
  int length = snprintf(out, capacity,
      "@C1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
      ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
      v->client_session,v->request,v->car_session,v->boot_id,v->telemetry_sequence,
      v->op,v->wheel,v->a,v->b,v->c);
  return AcControl_Finish(out, capacity, length);
}
static inline size_t AcControl_FormatAck(char *out, size_t capacity, const AcControlAck *v) {
  if (!out || !v || !v->client_session || !v->request || v->op < AC_CONTROL_PID ||
      v->op > AC_CONTROL_HEADING_PID || v->status > 255U) return 0U;
  int length = snprintf(out, capacity,
      "@A1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
      v->client_session,v->request,v->op,v->status,v->boot_id,v->detail);
  return AcControl_Finish(out, capacity, length);
}
static inline bool AcControl_ValidNavigation(const AcControlNavigation *v) {
  return v && v->boot_id && v->frame_seq && v->state <= AC_CONTROL_NAV_FAULT &&
      v->reason <= 10U && v->flags <= 63U && v->x_mm >= -1000000000 && v->x_mm <= 1000000000 &&
      v->y_mm >= -1000000000 && v->y_mm <= 1000000000 &&
      v->heading_mdeg >= -180000 && v->heading_mdeg <= 180000 && v->goal_mm <= 1000U &&
      v->heading_error_mdeg >= -180000 && v->heading_error_mdeg <= 180000 &&
      v->left_rpm_milli >= -45000 && v->left_rpm_milli <= 45000 &&
      v->right_rpm_milli >= -45000 && v->right_rpm_milli <= 45000;
}
static inline bool AcControl_ParseNavigation(const char *line, size_t length, AcControlNavigation *out) {
  if (!line || !out || !length || length >= AC_CONTROL_NAVIGATION_BYTES) return false;
  if (line[length - 1U] == '\n') --length;
  if (length && line[length - 1U] == '\r') --length;
  if (length < 9U || memcmp(line, "@N1,", 4) || line[length - 5U] != '*') return false;
  uint16_t expected = 0;
  for (size_t i = length - 4U; i < length; ++i) {
    char c = line[i]; unsigned digit;
    if (c >= '0' && c <= '9') digit = (unsigned)(c - '0');
    else if (c >= 'a' && c <= 'f') digit = (unsigned)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') digit = (unsigned)(c - 'A' + 10);
    else return false;
    expected = (uint16_t)((expected << 4) | digit);
  }
  size_t end = length - 5U, cursor = 4U;
  if (AcControl_Crc16(line + 1U, end - 1U) != expected) return false;
  uint32_t u[17] = {0}; int32_t s[17] = {0};
  for (unsigned field = 0; field < 17U; ++field) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') ++cursor;
    bool unsigned_field = field <= 6U || field == 10U;
    if (unsigned_field ? !AcControl_Unsigned(line + start, cursor - start, &u[field]) :
        !AcControl_Signed(line + start, cursor - start, &s[field])) return false;
    if (field < 16U) { if (cursor == end) return false; ++cursor; }
    else if (cursor != end) return false;
  }
  AcControlNavigation v = {u[0],u[1],u[2],u[3],u[4],u[5],u[6],s[7],s[8],s[9],u[10],
      s[11],s[12],s[13],s[14],s[15],s[16]};
  if (!AcControl_ValidNavigation(&v)) return false;
  *out = v; return true;
}
static inline size_t AcControl_FormatNavigation(char *out, size_t capacity, const AcControlNavigation *v) {
  if (!out || !AcControl_ValidNavigation(v)) return 0U;
  int length = snprintf(out, capacity,
      "@N1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
      ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRIu32 ",%" PRId32 ",%" PRId32
      ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32,
      v->boot_id,v->frame_seq,v->seq,v->time_ms,v->state,v->reason,v->flags,
      v->x_mm,v->y_mm,v->heading_mdeg,v->goal_mm,v->progress_mm,v->lateral_mm,
      v->heading_error_mdeg,v->left_rpm_milli,v->right_rpm_milli,v->remaining_mm);
  return AcControl_Finish(out, capacity, length);
}

static inline bool AcControl_ValidHeading(const AcControlHeading *v) {
  return v && v->boot_id && v->frame_seq && v->mode <= 1U && v->settled <= 1U &&
      v->target_mdeg >= -180000 && v->target_mdeg <= 180000 &&
      v->error_mdeg >= -180000 && v->error_mdeg <= 180000 &&
      v->rate_mdps >= -500000 && v->rate_mdps <= 500000 &&
      v->omega_mrad_s >= -1000 && v->omega_mrad_s <= 1000 &&
      v->integral_mrad_s >= -1000 && v->integral_mrad_s <= 1000 &&
      AcControl_HeadingGainsAllowed(v->kp_bits, v->ki_bits, v->kd_bits);
}
static inline bool AcControl_ParseHeading(const char *line, size_t length, AcControlHeading *out) {
  if (!line || !out || !length || length >= AC_CONTROL_HEADING_BYTES) return false;
  if (line[length - 1U] == '\n') --length;
  if (length && line[length - 1U] == '\r') --length;
  if (length < 9U || memcmp(line, "@H1,", 4) || line[length - 5U] != '*') return false;
  uint16_t expected = 0;
  for (size_t i = length - 4U; i < length; ++i) {
    char c = line[i]; unsigned digit;
    if (c >= '0' && c <= '9') digit = (unsigned)(c - '0');
    else if (c >= 'a' && c <= 'f') digit = (unsigned)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') digit = (unsigned)(c - 'A' + 10);
    else return false;
    expected = (uint16_t)((expected << 4) | digit);
  }
  size_t end = length - 5U, cursor = 4U;
  if (AcControl_Crc16(line + 1U, end - 1U) != expected) return false;
  uint32_t u[14] = {0}; int32_t s[14] = {0};
  for (unsigned field = 0; field < 14U; ++field) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') ++cursor;
    bool unsigned_field = field <= 4U || field >= 10U;
    if (unsigned_field ? !AcControl_Unsigned(line + start, cursor - start, &u[field]) :
        !AcControl_Signed(line + start, cursor - start, &s[field])) return false;
    if (field < 13U) { if (cursor == end) return false; ++cursor; }
    else if (cursor != end) return false;
  }
  AcControlHeading v = {u[0],u[1],u[2],u[3],u[4],s[5],s[6],s[7],s[8],s[9],
      u[10],u[11],u[12],u[13]};
  if (!AcControl_ValidHeading(&v)) return false;
  *out = v; return true;
}
static inline size_t AcControl_FormatHeading(char *out, size_t capacity, const AcControlHeading *v) {
  if (!out || !AcControl_ValidHeading(v)) return 0U;
  int length = snprintf(out, capacity,
      "@H1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
      ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32
      ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
      v->boot_id,v->frame_seq,v->seq,v->time_ms,v->mode,v->target_mdeg,v->error_mdeg,
      v->rate_mdps,v->omega_mrad_s,v->integral_mrad_s,v->kp_bits,v->ki_bits,v->kd_bits,v->settled);
  return AcControl_Finish(out, capacity, length);
}

#endif
