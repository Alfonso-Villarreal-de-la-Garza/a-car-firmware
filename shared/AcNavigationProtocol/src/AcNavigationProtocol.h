#ifndef AC_NAVIGATION_PROTOCOL_H
#define AC_NAVIGATION_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include "../../AcRouteProtocol/src/AcRouteLimits.h"

#define AC_NAVIGATION_FRAME_BYTES 192U
#define NAV_FRAME_BYTES AC_NAVIGATION_FRAME_BYTES
#define AC_NAVIGATION_POSE_FIELDS 11U
#define AC_NAVIGATION_CAPTURE_FIELDS 14U
#define AC_NAVIGATION_CAPTURE_MAX_AGE_MS 150U

typedef struct {
  uint32_t boot_id, frame_seq, seq, time_ms;
  uint8_t valid;
  int32_t x_mm, y_mm, heading_mdeg;
  uint32_t wheel_diameter_um, track_um;
} AcNavigationPose;
typedef enum {
  AC_NAV_CAPTURE_OK = 0, AC_NAV_CAPTURE_NO_POSE = 1,
  AC_NAV_CAPTURE_STALE = 2, AC_NAV_CAPTURE_INVALID = 3,
  AC_NAV_CAPTURE_FULL = 4, AC_NAV_CAPTURE_DUPLICATE = 5,
  AC_NAV_CAPTURE_BUSY = 6, AC_NAV_CAPTURE_FRAME = 7,
  AC_NAV_CAPTURE_COORD_RANGE = 8, AC_NAV_CAPTURE_LENGTH_LIMIT = 9
} AcNavigationCaptureReason;
typedef struct {
  uint32_t session, seq, pressed_ms;
  uint8_t accepted, reason;
  uint32_t boot_id, frame_seq, pose_seq, pose_ms;
  int32_t x_mm, y_mm, heading_mdeg;
  uint32_t pose_age_ms;
} AcNavigationCapture;

static inline bool AcNavigation_Coordinates(int32_t x, int32_t y, int32_t heading)
{
  return x >= -1000000000 && x <= 1000000000 &&
         y >= -1000000000 && y <= 1000000000 &&
         heading >= -180000 && heading <= 180000;
}
static inline bool AcNavigation_Geometry(uint32_t diameter, uint32_t track)
{
  return (diameter == 0U && track == 0U) ||
    (diameter >= 10000U && diameter <= 1000000U && track >= 10000U && track <= 3000000U);
}
static inline bool AcNavigation_ValidPose(const AcNavigationPose *value)
{
  return value != NULL && value->valid <= 1U &&
    AcNavigation_Coordinates(value->x_mm, value->y_mm, value->heading_mdeg) &&
    AcNavigation_Geometry(value->wheel_diameter_um, value->track_um) &&
    (value->valid == 0U || (value->boot_id != 0U && value->frame_seq != 0U && value->wheel_diameter_um != 0U));
}
static inline bool AcNavigation_ValidCapture(const AcNavigationCapture *value)
{
  if (value == NULL || value->session == 0U || value->accepted > 1U ||
      value->reason > AC_NAV_CAPTURE_LENGTH_LIMIT ||
      !AcNavigation_Coordinates(value->x_mm, value->y_mm, value->heading_mdeg)) return false;
  if (value->accepted != 0U) {
    return value->reason == AC_NAV_CAPTURE_OK && value->boot_id != 0U &&
      value->frame_seq != 0U && value->pose_age_ms <= AC_NAVIGATION_CAPTURE_MAX_AGE_MS;
  }
  return value->reason != AC_NAV_CAPTURE_OK && value->x_mm == 0 &&
         value->y_mm == 0 && value->heading_mdeg == 0;
}
static inline uint16_t AcNavigation_Crc16(const char *text, size_t length)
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
static inline size_t AcNavigation_Finish(char *out, size_t capacity, int length)
{
  if (length < 1 || (size_t)length >= capacity || capacity - (size_t)length < 7U) {
    if (capacity != 0U) out[0] = '\0';
    return 0;
  }
  uint16_t crc = AcNavigation_Crc16(out + 1, (size_t)length - 1U);
  return snprintf(out + length, capacity - (size_t)length, "*%04X\n", (unsigned)crc) == 6 ? (size_t)length + 6U : 0;
}
static inline size_t AcNavigation_FormatPose(char *out, size_t capacity, const AcNavigationPose *value)
{
  if (out == NULL || !AcNavigation_ValidPose(value)) return 0;
  int length = snprintf(out, capacity, "@P1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
    ",%u,%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRIu32 ",%" PRIu32,
    value->boot_id, value->frame_seq, value->seq, value->time_ms, (unsigned)value->valid,
    value->x_mm, value->y_mm, value->heading_mdeg, value->wheel_diameter_um, value->track_um);
  return AcNavigation_Finish(out, capacity, length);
}
static inline size_t AcNavigation_FormatCapture(char *out, size_t capacity, const AcNavigationCapture *value)
{
  if (out == NULL || !AcNavigation_ValidCapture(value)) return 0;
  int length = snprintf(out, capacity, "@W1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%u,%" PRIu32
    ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRIu32,
    value->session, value->seq, value->pressed_ms, (unsigned)value->accepted, (unsigned)value->reason,
    value->boot_id, value->frame_seq, value->pose_seq, value->pose_ms,
    value->x_mm, value->y_mm, value->heading_mdeg, value->pose_age_ms);
  return AcNavigation_Finish(out, capacity, length);
}
static inline bool AcNavigation_Unsigned(const char *text, size_t size, uint32_t limit, uint32_t *out)
{
  if (text == NULL || out == NULL || size == 0U) return false;
  uint32_t value = 0;
  for (size_t i = 0; i < size; ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    unsigned digit = (unsigned)(text[i] - '0');
    if (digit > limit || value > (limit - digit) / 10U) return false;
    value = value * 10U + digit;
  }
  *out = value; return true;
}
static inline bool AcNavigation_Signed(const char *text, size_t size, int32_t *out)
{
  if (size == 0U) return false;
  bool negative = text[0] == '-';
  if (negative) { ++text; --size; }
  uint32_t value;
  if (!AcNavigation_Unsigned(text, size, negative ? UINT32_C(2147483648) : INT32_MAX, &value)) return false;
  *out = negative ? (value == UINT32_C(2147483648) ? INT32_MIN : -(int32_t)value) : (int32_t)value;
  return true;
}
static inline bool AcNavigation_Fields(const char *line, size_t length, char tag,
                                       unsigned count, unsigned signed_first,
                                       uint32_t numbers[14], int32_t signs[14])
{
  if (line == NULL || length == 0U || length >= AC_NAVIGATION_FRAME_BYTES || count > 14U) return false;
  if (line[length - 1U] == '\n') --length;
  if (length != 0U && line[length - 1U] == '\r') --length;
  if (length < 8U || line[0] != '@' || line[length - 5U] != '*') return false;
  uint16_t expected = 0;
  for (size_t index = length - 4U; index < length; ++index) {
    unsigned digit;
    char c = line[index];
    if (c >= '0' && c <= '9') digit = (unsigned)(c - '0');
    else if (c >= 'A' && c <= 'F') digit = (unsigned)(c - 'A' + 10);
    else if (c >= 'a' && c <= 'f') digit = (unsigned)(c - 'a' + 10);
    else return false;
    expected = (uint16_t)((expected << 4) | digit);
  }
  size_t end = length - 5U, cursor = 1U;
  if (AcNavigation_Crc16(line + 1, end - 1U) != expected) return false;
  for (unsigned index = 0; index < count; ++index) {
    size_t start = cursor;
    while (cursor < end && line[cursor] != ',') ++cursor;
    size_t size = cursor - start;
    if (size == 0U) return false;
    if (index == 0U) {
      if (size != 2U || line[start] != tag || line[start + 1U] != '1') return false;
    } else if (index >= signed_first && index < signed_first + 3U) {
      if (!AcNavigation_Signed(line + start, size, &signs[index])) return false;
    } else if (!AcNavigation_Unsigned(line + start, size, UINT32_MAX, &numbers[index])) return false;
    if (index + 1U < count) { if (cursor == end) return false; ++cursor; }
    else if (cursor != end) return false;
  }
  return true;
}
static inline bool AcNavigation_ParsePose(const char *line, size_t length, AcNavigationPose *out)
{
  uint32_t n[14] = {0}; int32_t s[14] = {0};
  if (out == NULL || !AcNavigation_Fields(line, length, 'P', 11U, 6U, n, s) || n[5] > 1U) return false;
  AcNavigationPose value;
  value.boot_id=n[1]; value.frame_seq=n[2]; value.seq=n[3]; value.time_ms=n[4]; value.valid=(uint8_t)n[5];
  value.x_mm=s[6]; value.y_mm=s[7]; value.heading_mdeg=s[8]; value.wheel_diameter_um=n[9]; value.track_um=n[10];
  if (!AcNavigation_ValidPose(&value)) return false;
  *out=value; return true;
}
static inline bool AcNavigation_ParseCapture(const char *line, size_t length, AcNavigationCapture *out)
{
  uint32_t n[14] = {0}; int32_t s[14] = {0};
  if (out == NULL || !AcNavigation_Fields(line, length, 'W', 14U, 10U, n, s) || n[4] > 1U ||
      n[5] > AC_NAV_CAPTURE_LENGTH_LIMIT) return false;
  AcNavigationCapture value;
  value.session=n[1]; value.seq=n[2]; value.pressed_ms=n[3]; value.accepted=(uint8_t)n[4]; value.reason=(uint8_t)n[5];
  value.boot_id=n[6]; value.frame_seq=n[7]; value.pose_seq=n[8]; value.pose_ms=n[9];
  value.x_mm=s[10]; value.y_mm=s[11]; value.heading_mdeg=s[12]; value.pose_age_ms=n[13];
  if (!AcNavigation_ValidCapture(&value)) return false;
  *out=value; return true;
}
#endif
