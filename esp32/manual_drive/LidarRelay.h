#ifndef ACAR_LIDAR_RELAY_H
#define ACAR_LIDAR_RELAY_H

#include <AcLidarRadio.h>

// Single-owner state. WifiTelemetry serializes copies with its own short mutex;
// no callback parses UART, waits for a radio completion or commands a motor.
class LidarRelay {
 public:
  static constexpr uint32_t kUartAllowanceMs = 50U;
  static constexpr uint32_t kPartDeadlineMs = 250U;
  static constexpr uint32_t kPendingCloudMs = 300U;
  void Invalidate() {
    have_clock_ = have_status_ = have_cloud_ = have_assembly_ = false;
    active_ = false; part_mask_ = 0U;
    ++status_generation_; ++cloud_generation_;
  }
  void Clock(uint32_t uptime, uint32_t received_ms) {
    uptime_ = uptime; clock_ms_ = received_ms; have_clock_ = true;
  }
  bool Status(const AcLidarStatus &status, uint32_t now) {
    char wire[AC_LIDAR_STATUS_BUFFER_BYTES];
    if (!AcLidar_FormatStatus(wire, sizeof(wire), &status)) return false;
    if (have_status_ && status.boot_id == status_.boot_id &&
        !AcEspNow::Detail::Newer(status.seq, status_.seq)) return false;
    if (have_status_ && status.boot_id != status_.boot_id) {
      have_cloud_ = have_assembly_ = false; active_ = false; part_mask_ = 0U;
      ++cloud_generation_;
    }
    status_ = status; status_ms_ = now; have_status_ = true; ++status_generation_;
    return true;
  }
  bool Part(const AcLidarPart &part, uint32_t now) {
    if (!have_status_ || part.boot_id != status_.boot_id || part.probe != status_.probe ||
        part.part >= 3U) { ++rejected_; return false; }
    const bool same = have_assembly_ && part.boot_id == assembly_.boot_id &&
        part.probe == assembly_.probe && part.seq == assembly_.seq;
    if (same && (!active_ || now - first_part_ms_ >= kPartDeadlineMs)) {
      if (active_) { active_ = false; ++expired_; }
      ++rejected_; return false;
    }
    if (!same) {
      if (have_assembly_ && part.boot_id == assembly_.boot_id && part.probe == assembly_.probe &&
          !AcEspNow::Detail::Newer(part.seq, assembly_.seq)) { ++rejected_; return false; }
      if (active_) ++superseded_;
      assembly_ = {}; assembly_.boot_id = part.boot_id; assembly_.probe = part.probe;
      assembly_.seq = part.seq; assembly_.time_ms = part.time_ms;
      assembly_.duration_ms = part.duration_ms;
      part_mask_ = 0U; first_part_ms_ = now; have_assembly_ = active_ = true;
    }
    if (part.time_ms != assembly_.time_ms || part.duration_ms != assembly_.duration_ms) {
      active_ = false; ++rejected_; return false;
    }
    const uint8_t bit = (uint8_t)(1U << part.part);
    if (part_mask_ & bit) {
      // Even identical duplicates retain the original deadline.
      if (memcmp(assembly_.bins + part.part * 60U, part.bins, sizeof(part.bins)) ||
          memcmp(&assembly_.pose[part.part], &part.pose, sizeof(part.pose))) active_ = false;
      ++rejected_; return false;
    }
    memcpy(assembly_.bins + part.part * 60U, part.bins, sizeof(part.bins));
    assembly_.pose[part.part] = part.pose; part_mask_ |= bit;
    if (part_mask_ != 7U) return false;
    active_ = false;
    if (!AcLidar_ValidCloud(&assembly_)) { ++rejected_; return false; }
    cloud_ = assembly_; cloud_ms_ = now; have_cloud_ = true; ++cloud_generation_; ++completed_;
    return true;
  }
  uint32_t StatusGeneration() const { return status_generation_; }
  uint32_t CloudGeneration() const { return cloud_generation_; }
  bool HaveStatus() const { return have_status_; }
  bool HaveCloud() const { return have_cloud_; }
  uint32_t Rejected() const { return rejected_; }
  uint32_t Expired() const { return expired_; }
  uint32_t Superseded() const { return superseded_; }
  uint32_t Completed() const { return completed_; }

  bool CopyStatus(AcLidarRadio::Payload *value, uint32_t now) const {
    if (!value || !have_status_ || now - status_ms_ >= 1000U) return false;
    uint32_t source_now;
    if (!SourceNow(now, &source_now)) return false;
    uint32_t age;
    if (!Age(source_now, status_.time_ms, &age)) return false;
    *value = {}; value->kind = AcLidarRadio::kStatus; value->status = status_;
    value->age_ms = age; return true;
  }
  bool CopyCloud(AcLidarRadio::Payload *value, uint32_t now) const {
    if (!value || !have_cloud_ || now - cloud_ms_ >= kPendingCloudMs ||
        !have_status_ || cloud_.boot_id != status_.boot_id) return false;
    uint32_t source_now;
    if (!SourceNow(now, &source_now)) return false;
    const uint32_t end = cloud_.time_ms - cloud_.duration_ms / 2U + cloud_.duration_ms;
    uint32_t age;
    if (!Age(source_now, end, &age)) return false;
    *value = {}; value->kind = AcLidarRadio::kScan; value->cloud = cloud_; value->age_ms = age;
    for (unsigned i = 0; i < 3U; ++i) {
      if (!cloud_.pose[i].valid) value->pose_age_ms[i] = UINT32_MAX;
      else if (!Age(source_now, cloud_.pose[i].time_ms, &value->pose_age_ms[i])) return false;
    }
    return true;
  }

 private:
  bool SourceNow(uint32_t now, uint32_t *out) const {
    if (!have_clock_ || now - clock_ms_ >= 300U) return false;
    *out = uptime_ + (uint32_t)(now - clock_ms_); return true;
  }
  static bool Age(uint32_t source_now, uint32_t time, uint32_t *out) {
    const int32_t difference = AcLidar_TimeDelta(source_now, time);
    if (difference < 0 || (uint32_t)difference > UINT32_MAX - kUartAllowanceMs) return false;
    *out = (uint32_t)difference + kUartAllowanceMs; return true;
  }
  AcLidarStatus status_ = {};
  AcLidarCloud cloud_ = {}, assembly_ = {};
  uint32_t uptime_ = 0, clock_ms_ = 0, status_ms_ = 0, cloud_ms_ = 0, first_part_ms_ = 0;
  uint32_t status_generation_ = 0, cloud_generation_ = 0;
  uint32_t rejected_ = 0, expired_ = 0, superseded_ = 0, completed_ = 0;
  uint8_t part_mask_ = 0U;
  bool have_clock_ = false, have_status_ = false, have_cloud_ = false;
  bool have_assembly_ = false, active_ = false;
};
#endif
