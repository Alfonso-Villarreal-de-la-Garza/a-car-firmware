#ifndef ACAR_LIDAR_RADIO_PRIORITY_H
#define ACAR_LIDAR_RADIO_PRIORITY_H
#include <stdint.h>

// This policy does not promise an RF callback deadline. If a low-priority
// packet completes late, preserve the pending normal publication rather than
// consuming its schedule slot and aborting it as "pending previous".
class LidarRadioPriority {
 public:
  bool NormalAllowed(uint32_t now, bool sensor_packet_pending) {
    const uint32_t elapsed = now - normal_ms_;
    if (started_ && elapsed >= 100U && sensor_packet_pending) {
      if (!deferring_) { deferring_ = true; ++deferrals_; }
      Observe(elapsed - 100U); return false;
    }
    if (deferring_) { Observe(elapsed >= 100U ? elapsed - 100U : 0U); deferring_ = false; }
    return true;
  }
  void NormalTaken(uint32_t now) { normal_ms_ = now; started_ = true; }
  bool SensorAllowed(uint32_t now) const {
    // No sensor packet before the first normal publication, during a deferral
    // or inside the final 50 ms of the existing 100-ms publication slot.
    return started_ && !deferring_ && now - normal_ms_ <= 50U;
  }
  uint32_t Deferrals() const { return deferrals_; }
  uint32_t MaximumDeferralMs() const { return maximum_deferral_ms_; }
 private:
  void Observe(uint32_t value) { if (value > maximum_deferral_ms_) maximum_deferral_ms_ = value; }
  uint32_t normal_ms_ = 0U, deferrals_ = 0U, maximum_deferral_ms_ = 0U;
  bool started_ = false, deferring_ = false;
};
#endif
