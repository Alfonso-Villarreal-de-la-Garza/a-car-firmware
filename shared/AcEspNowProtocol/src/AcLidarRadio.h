#ifndef AC_LIDAR_RADIO_H
#define AC_LIDAR_RADIO_H

#include <AcEspNowProtocol.h>
#include <AcLidarProtocol.h>
#include <AcNavigationProtocol.h>
#include <stdarg.h>
#include <stdio.h>

namespace AcLidarRadio {
static constexpr uint8_t kPacketKind = 2U;
static constexpr uint8_t kStatus = 1U, kScan = 2U;
static constexpr size_t kStatusBytes = 37U;
static constexpr size_t kScanBytes = 505U;
static constexpr size_t kMaxBytes = kScanBytes;
static constexpr uint32_t kAssemblyTimeoutMs = 300U;
static constexpr uint32_t kFirstHopAllowanceMs = 150U;
static constexpr size_t kUsbBytes = 1800U;

struct Payload {
  uint8_t kind;
  uint32_t age_ms;
  AcLidarStatus status;
  AcLidarCloud cloud;
  uint32_t pose_age_ms[3];
};

inline size_t EncodeStatus(uint8_t *out, size_t capacity,
                          const AcLidarStatus &value, uint32_t age_ms) {
  char check[192];
  if (!out || capacity < kStatusBytes || !AcLidar_FormatStatus(check, sizeof(check), &value)) return 0U;
  out[0] = kStatus;
  AcEspNow::Detail::Write32(out + 1U, age_ms);
  const uint32_t fields[] = {value.boot_id, value.seq, value.time_ms, value.flags,
      value.probe, value.token, value.errors, value.dropped};
  for (unsigned i = 0; i < 8U; ++i) AcEspNow::Detail::Write32(out + 5U + i * 4U, fields[i]);
  return kStatusBytes;
}

inline size_t EncodeScan(uint8_t *out, size_t capacity, const AcLidarCloud &value,
                        uint32_t age_ms, const uint32_t pose_age_ms[3]) {
  if (!out || !pose_age_ms || capacity < kScanBytes) return 0U;
  if (AcLidar_EncodeCloudBinary(out + 5U, capacity - 5U, &value) != AC_LIDAR_CLOUD_BINARY_BYTES) return 0U;
  out[0] = kScan;
  AcEspNow::Detail::Write32(out + 1U, age_ms);
  for (unsigned i = 0; i < 3U; ++i)
    AcEspNow::Detail::Write32(out + 5U + AC_LIDAR_CLOUD_BINARY_BYTES + i * 4U, pose_age_ms[i]);
  return kScanBytes;
}

inline bool Decode(const uint8_t *bytes, size_t length, Payload *output) {
  if (!bytes || !output || (length != kStatusBytes && length != kScanBytes)) return false;
  Payload value = {};
  value.kind = bytes[0];
  value.age_ms = AcEspNow::Detail::Read32(bytes + 1U);
  if (value.kind == kStatus && length == kStatusBytes) {
    uint32_t fields[8];
    for (unsigned i = 0; i < 8U; ++i) fields[i] = AcEspNow::Detail::Read32(bytes + 5U + i * 4U);
    value.status = {fields[0], fields[1], fields[2], fields[3], fields[4], fields[5], fields[6], fields[7]};
    char check[192];
    if (!AcLidar_FormatStatus(check, sizeof(check), &value.status)) return false;
  } else if (value.kind == kScan && length == kScanBytes) {
    if (!AcLidar_DecodeCloudBinary(bytes + 5U, AC_LIDAR_CLOUD_BINARY_BYTES, &value.cloud)) return false;
    for (unsigned i = 0; i < 3U; ++i)
      value.pose_age_ms[i] = AcEspNow::Detail::Read32(bytes + 5U + AC_LIDAR_CLOUD_BINARY_BYTES + i * 4U);
  } else return false;
  *output = value;
  return true;
}

inline bool Append(char *out, size_t capacity, size_t &used, const char *format, ...) {
  if (used >= capacity) return false;
  va_list args; va_start(args, format);
  const int length = vsnprintf(out + used, capacity - used, format, args);
  va_end(args);
  if (length < 0 || (size_t)length >= capacity - used) return false;
  used += (size_t)length;
  return true;
}

inline size_t WithoutNewline(const char *wire, size_t length) {
  while (length && (wire[length - 1U] == '\n' || wire[length - 1U] == '\r')) --length;
  return length;
}

// The source ages are frozen at the sender's first packet submission. Receiver
// residence and nominal UART serialization are carried separately; neither is
// a synchronized absolute acquisition timestamp or an accuracy guarantee.
inline bool FormatUsb(char *out, size_t capacity, const Payload &value,
                      uint32_t receiver_session, uint32_t car_session,
                      uint32_t publication_sequence, uint32_t transport_age_ms,
                      size_t *written) {
  if (written) *written = 0U;
  if (!out || !capacity || !written || !receiver_session || !car_session) return false;
  out[0] = '\0';
  size_t used = 0U;
  if (!Append(out, capacity, used,
      "{\"bridge\":\"espnow-lidar\",\"receiver_session\":%lu,\"car_session\":%lu,\"publication_sequence\":%lu,\"transport_age_ms\":%lu,\"lidar\":{\"kind\":\"%s\",\"age_ms\":%lu",
      (unsigned long)receiver_session, (unsigned long)car_session,
      (unsigned long)publication_sequence, (unsigned long)transport_age_ms,
      value.kind == kScan ? "scan" : "status", (unsigned long)value.age_ms)) return false;
  if (value.kind == kStatus) {
    char wire[192];
    size_t length = AcLidar_FormatStatus(wire, sizeof(wire), &value.status);
    if (!length || !Append(out, capacity, used, ",\"wire\":\"%.*s\"", (int)WithoutNewline(wire, length), wire)) return false;
  } else if (value.kind == kScan) {
    if (!Append(out, capacity, used, ",\"parts\":[")) return false;
    for (unsigned i = 0; i < 3U; ++i) {
      char wire[AC_LIDAR_PART_MAX_FORMATTED_BYTES + 1U];
      size_t length = AcLidar_FormatL2Part(wire, sizeof(wire), &value.cloud, i);
      if (!length || !Append(out, capacity, used, "%s\"%.*s\"", i ? "," : "", (int)WithoutNewline(wire, length), wire)) return false;
    }
    if (!Append(out, capacity, used, "],\"poses\":[")) return false;
    for (unsigned i = 0; i < 3U; ++i) {
      const AcLidarPoseWitness &p = value.cloud.pose[i];
      const AcNavigationPose pose = {value.cloud.boot_id, p.frame_seq, p.seq,
          p.time_ms, (uint8_t)p.valid, p.x_mm, p.y_mm, p.heading_mdeg,
          p.wheel_diameter_um, p.track_um};
      char wire[AC_NAVIGATION_FRAME_BYTES];
      size_t length = AcNavigation_FormatPose(wire, sizeof(wire), &pose);
      if (!length || !Append(out, capacity, used, "%s{\"wire\":\"%.*s\",\"age_ms\":%lu}",
          i ? "," : "", (int)WithoutNewline(wire, length), wire,
          (unsigned long)value.pose_age_ms[i])) return false;
    }
    if (!Append(out, capacity, used, "]")) return false;
  } else return false;
  if (!Append(out, capacity, used, "}}\n")) return false;
  *written = used;
  return true;
}
} // namespace AcLidarRadio
#endif
