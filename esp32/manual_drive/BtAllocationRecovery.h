#ifndef ACAR_BT_ALLOCATION_RECOVERY_H
#define ACAR_BT_ALLOCATION_RECOVERY_H

#include <stdint.h>
#include <limits.h>

namespace AcarBluetooth {
struct DiscoveryConditions {
  bool radio_ready;
  bool owner_attached;
  uint8_t pending_devices;
  uint8_t ready_devices;
};

// Recovery is deliberately limited to the observed malloc failure. It never
// cancels an initiator, removes a HID device, changes keys, or grants motion.
class AllocationRecovery {
 public:
  static constexpr uint8_t kAllocationFailed = 86;
  static constexpr uint32_t kProbePeriodMs = 5000;
  static constexpr uint32_t kMinimumFreeBytes = 16384;
  static constexpr uint32_t kContiguousReserveBytes = 2048;

  void Observe(uint32_t calls, uint8_t result, uint32_t now) {
    if (have_observation_ && calls == observed_calls_) return;
    have_observation_ = true;
    observed_calls_ = calls;
    waiting_ = result == kAllocationFailed;
    last_check_ms_ = now;
  }

  void Cancel() { waiting_ = false; }
  bool Waiting() const { return waiting_; }

  bool Due(uint32_t now, const DiscoveryConditions &conditions) const {
    return waiting_ && conditions.radio_ready && !conditions.owner_attached &&
        conditions.pending_devices == 0 && conditions.ready_devices == 0 &&
        now - last_check_ms_ >= kProbePeriodMs;
  }

  bool Check(uint32_t now, const DiscoveryConditions &conditions,
             uint32_t allocation_bytes, uint32_t free_bytes, uint32_t largest_block) {
    if (!Due(now, conditions)) return false;
    last_check_ms_ = now;
    ++checks_;
    if (allocation_bytes == 0 || allocation_bytes > UINT32_MAX - kContiguousReserveBytes ||
        free_bytes < kMinimumFreeBytes ||
        largest_block < allocation_bytes + kContiguousReserveBytes ||
        largest_block > free_bytes) {
      ++memory_waits_;
      return false;
    }
    // One scan reassertion per failed allocation; a new failure gets a new
    // sequence and its own backoff. Repeating a status cannot re-arm this.
    waiting_ = false;
    ++resumes_;
    return true;
  }

  uint32_t Checks() const { return checks_; }
  uint32_t MemoryWaits() const { return memory_waits_; }
  uint32_t Resumes() const { return resumes_; }

 private:
  bool have_observation_ = false, waiting_ = false;
  uint32_t observed_calls_ = 0, last_check_ms_ = 0;
  uint32_t checks_ = 0, memory_waits_ = 0, resumes_ = 0;
};
}
#endif
