#ifndef AC_CONTROL_PROTOCOL_H
#define AC_CONTROL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "../../AcRouteProtocol/src/AcRouteLimits.h"

#define AC_CONTROL_FRAME_BYTES 192U
#define AC_CONTROL_NAVIGATION_BYTES 256U
#define AC_CONTROL_PATH_BYTES 160U
#define AC_CONTROL_PATH_WIRE_BOUND 144U
#define AC_CONTROL_ECHO_MAX_AGE_MS 600U
#define AC_CONTROL_LEASE_MS 300U
/* Observational N1 ceiling only. N1 has no owner/profile field; actuator
 * authorization and legacy command limits remain on their separate paths. */
#define AC_CONTROL_NAV_RPM_MILLI_MAX 264000

typedef enum {
  AC_CONTROL_PID = 1, AC_CONTROL_NAV_START = 2, AC_CONTROL_STOP = 3,
  AC_CONTROL_HEARTBEAT = 4, AC_CONTROL_IMU_CAL = 5, AC_CONTROL_NAV_ZERO = 6,
  AC_CONTROL_PATH_BEGIN = 7, AC_CONTROL_PATH_POINT = 8,
  AC_CONTROL_PATH_CONFIG = 9, AC_CONTROL_PATH_COMMIT = 10,
  AC_CONTROL_PATH_START = 11, AC_CONTROL_PATH_HOME = 12,
  AC_CONTROL_PATH_INVALIDATE = 13,
  AC_CONTROL_LIDAR_START = 14, AC_CONTROL_LIDAR_STOP = 15,
  AC_CONTROL_LIDAR_RENEW = 16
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

/* Q1 complements N1; the two publications share boot/frame/seq/time. */
typedef struct {
  uint32_t boot_id, frame_seq, seq, time_ms, mode, route_token, count, segment;
  int32_t target_x_mm, target_y_mm, curvature_milli;
  uint32_t progress_mm, remaining_mm, goal_distance_mm, checksum32, owner, phase;
  int32_t home_heading_mdeg;
} AcControlPath;

/* Non-security FNV-1a checksum over canonical little-endian uint32 words:
 * frame, token, count, speed_mm_s, lookahead_mm, signed home_heading_mdeg,
 * then signed x/y point words.
 * Parent staging owns validation, completeness and same-client binding. */
static inline uint32_t AcControl_PathChecksumWord(uint32_t hash, uint32_t value) {
  for (unsigned byte = 0; byte < 4U; ++byte) {
    hash ^= (value >> (byte * 8U)) & 255U;
    hash *= UINT32_C(16777619);
  }
  return hash;
}
static inline uint32_t AcControl_PathChecksumBegin(uint32_t frame, uint32_t token,
    uint32_t count, uint32_t speed_mm_s, uint32_t lookahead_mm, int32_t home_heading_mdeg) {
  const uint32_t words[] = {frame, token, count, speed_mm_s, lookahead_mm, (uint32_t)home_heading_mdeg};
  uint32_t hash = UINT32_C(2166136261);
  for (unsigned index = 0; index < 6U; ++index)
    hash = AcControl_PathChecksumWord(hash, words[index]);
  return hash;
}
static inline uint32_t AcControl_PathChecksumPoint(uint32_t hash, int32_t x_mm, int32_t y_mm) {
  return AcControl_PathChecksumWord(AcControl_PathChecksumWord(hash, (uint32_t)x_mm), (uint32_t)y_mm);
}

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
  if (!v || !v->client_session || !v->request || !v->car_session || !v->boot_id ||
      v->op < AC_CONTROL_PID || v->op > AC_CONTROL_LIDAR_RENEW ||
      (v->op == AC_CONTROL_PID ? v->wheel >= 4U : v->wheel != 0U)) return false;
  if (v->op == AC_CONTROL_PATH_BEGIN)
    return v->a >= 2U && v->a <= 32U && v->b != 0U && v->c != 0U;
  if (v->op == AC_CONTROL_PATH_POINT)
    return v->a <= 6000U && v->b <= 6000U && v->c < 32U;
  if (v->op == AC_CONTROL_PATH_CONFIG)
    return v->a >= 20U && v->a <= 120U && v->b >= 100U && v->b <= 500U && v->c != 0U;
  if (v->op == AC_CONTROL_PATH_COMMIT)
    return v->a != 0U && v->b >= 2U && v->b <= 32U;
  if (v->op == AC_CONTROL_PATH_START)
    return v->a != 0U && v->b != 0U && v->c == 0U;
  if (v->op == AC_CONTROL_PATH_HOME)
    return v->a <= 360000U && v->b != 0U && v->c == 0U;
  if (v->op == AC_CONTROL_PATH_INVALIDATE)
    return v->a == 0U && v->b == 0U && v->c == 0U;
  if (v->op == AC_CONTROL_LIDAR_START || v->op == AC_CONTROL_LIDAR_RENEW)
    return v->a != 0U && v->b == 0U && v->c == 0U;
  if (v->op == AC_CONTROL_LIDAR_STOP)
    return v->a == 0U && v->b == 0U && v->c == 0U;
  return true;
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
      n[2] < AC_CONTROL_PID || n[2] > AC_CONTROL_LIDAR_RENEW || n[3] > 255U) return false;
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
      v->op > AC_CONTROL_LIDAR_RENEW || v->status > 255U) return 0U;
  int length = snprintf(out, capacity,
      "@A1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
      v->client_session,v->request,v->op,v->status,v->boot_id,v->detail);
  return AcControl_Finish(out, capacity, length);
}
static inline bool AcControl_ValidNavigation(const AcControlNavigation *v) {
  return v && v->boot_id && v->frame_seq && v->state <= AC_CONTROL_NAV_FAULT &&
      v->reason <= 10U && v->flags <= 63U && v->x_mm >= -1000000000 && v->x_mm <= 1000000000 &&
      v->y_mm >= -1000000000 && v->y_mm <= 1000000000 &&
      v->heading_mdeg >= -180000 && v->heading_mdeg <= 180000 && v->goal_mm <= AC_ROUTE_TELEMETRY_DISTANCE_MM &&
      v->progress_mm >= -(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM && v->progress_mm <= (int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM &&
      v->lateral_mm >= -(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM && v->lateral_mm <= (int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM &&
      v->remaining_mm >= -(int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM && v->remaining_mm <= (int32_t)AC_ROUTE_TELEMETRY_DISTANCE_MM &&
      v->heading_error_mdeg >= -180000 && v->heading_error_mdeg <= 180000 &&
      v->left_rpm_milli >= -AC_CONTROL_NAV_RPM_MILLI_MAX && v->left_rpm_milli <= AC_CONTROL_NAV_RPM_MILLI_MAX &&
      v->right_rpm_milli >= -AC_CONTROL_NAV_RPM_MILLI_MAX && v->right_rpm_milli <= AC_CONTROL_NAV_RPM_MILLI_MAX;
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

static inline bool AcControl_ValidPath(const AcControlPath *v) {
  return v && v->boot_id && v->frame_seq && v->mode <= 2U && v->count <= 32U &&
      v->segment < AC_ROUTE_MAX_POINTS && v->target_x_mm >= -AC_ROUTE_MAX_COORD_MM && v->target_x_mm <= AC_ROUTE_MAX_COORD_MM &&
      v->target_y_mm >= -AC_ROUTE_MAX_COORD_MM && v->target_y_mm <= AC_ROUTE_MAX_COORD_MM &&
      v->curvature_milli >= -1000000 && v->curvature_milli <= 1000000 &&
      v->progress_mm <= AC_ROUTE_TELEMETRY_DISTANCE_MM && v->remaining_mm <= AC_ROUTE_TELEMETRY_DISTANCE_MM &&
      v->goal_distance_mm <= AC_ROUTE_TELEMETRY_DISTANCE_MM &&
      v->owner <= 2U && v->phase <= 7U && v->home_heading_mdeg >= -180000 &&
      v->home_heading_mdeg <= 180000 &&
      (!v->owner || (v->mode == 2U && v->route_token && v->count >= 2U));
}
static inline bool AcControl_ParsePath(const char *line, size_t length, AcControlPath *out) {
  if (!line || !out || !length || length >= AC_CONTROL_PATH_BYTES) return false;
  if (line[length - 1U] == '\n') --length;
  if (length && line[length - 1U] == '\r') --length;
  if (length < 9U || memcmp(line, "@Q1,", 4) || line[length - 5U] != '*') return false;
  uint16_t expected = 0;
  for (size_t index = length - 4U; index < length; ++index) {
    const char c = line[index]; unsigned digit;
    if (c >= '0' && c <= '9') digit = (unsigned)(c - '0');
    else if (c >= 'a' && c <= 'f') digit = (unsigned)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') digit = (unsigned)(c - 'A' + 10);
    else return false;
    expected = (uint16_t)((expected << 4) | digit);
  }
  const size_t end = length - 5U;
  if (AcControl_Crc16(line + 1U, end - 1U) != expected) return false;
  uint32_t u[18] = {0}; int32_t s[18] = {0}; size_t cursor = 4U;
  for (unsigned field = 0; field < 18U; ++field) {
    const size_t begin = cursor;
    while (cursor < end && line[cursor] != ',') ++cursor;
    const bool signed_field = (field >= 8U && field <= 10U) || field == 17U;
    if (signed_field ? !AcControl_Signed(line + begin, cursor - begin, &s[field]) :
        !AcControl_Unsigned(line + begin, cursor - begin, &u[field])) return false;
    if (field < 17U) { if (cursor == end) return false; ++cursor; }
    else if (cursor != end) return false;
  }
  AcControlPath v = {u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7],
    s[8], s[9], s[10], u[11], u[12], u[13], u[14], u[15], u[16], s[17]};
  if (!AcControl_ValidPath(&v)) return false;
  *out = v; return true;
}
static inline size_t AcControl_FormatPath(char *out, size_t capacity, const AcControlPath *v) {
  if (!out || !AcControl_ValidPath(v)) return 0U;
  const int length = snprintf(out, capacity,
    "@Q1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
    ",%" PRIu32 ",%" PRIu32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRIu32
    ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRId32,
    v->boot_id, v->frame_seq, v->seq, v->time_ms, v->mode, v->route_token,
    v->count, v->segment, v->target_x_mm, v->target_y_mm, v->curvature_milli,
    v->progress_mm, v->remaining_mm, v->goal_distance_mm, v->checksum32, v->owner,
    v->phase, v->home_heading_mdeg);
  const size_t used = AcControl_Finish(out, capacity, length);
  if (used > AC_CONTROL_PATH_WIRE_BOUND) { if (capacity) out[0] = '\0'; return 0; }
  return used;
}

#endif
