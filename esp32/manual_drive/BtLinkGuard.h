#ifndef ACAR_BT_LINK_GUARD_H
#define ACAR_BT_LINK_GUARD_H

#include <stdint.h>

namespace BtLinkGuard {
// A stop request is not controller confirmation: BTstack can return success
// while a periodic inquiry is still queued. Only an EXIT command completion
// with status zero confirms it. Time and attempt bounds apply to each newly
// observed start/configuration; an active window is never extended.
class ClassicInquiryStopRetry {
 public:
  static constexpr uint32_t kWindowMs = 2000;
  static constexpr uint32_t kRetryMs = 50;
  static constexpr uint8_t kMaxAttempts = 40;

  void Arm(uint32_t now) {
    confirmed_ = false;
    if (pending_) return;
    pending_ = true;
    started_ms_ = now;
    last_attempt_ms_ = now - kRetryMs;
    attempts_ = 0;
  }
  bool Expire(uint32_t now) {
    if (!pending_ || now - started_ms_ < kWindowMs) return false;
    pending_ = false;
    return true;
  }
  bool Due(uint32_t now) const {
    return pending_ && now - started_ms_ < kWindowMs &&
        attempts_ < kMaxAttempts && now - last_attempt_ms_ >= kRetryMs;
  }
  void Attempted(uint32_t now) {
    last_attempt_ms_ = now;
    ++attempts_;
  }
  void ExitComplete(uint8_t status) {
    // BTstack makes its host state idle even after a failed EXIT; more stop
    // calls cannot repair that divergence. Retain explicit failed/unknown.
    pending_ = false;
    confirmed_ = status == 0;
  }
  bool Pending() const { return pending_; }
  bool Confirmed() const { return confirmed_; }

 private:
  uint32_t started_ms_ = 0, last_attempt_ms_ = 0;
  uint8_t attempts_ = 0;
  bool pending_ = false, confirmed_ = false;
};

// Observational values only. scan_requested records software intent, not proof
// that the radio is scanning; advertisements and HCI results provide evidence.
struct DiscoveryDiagnostics {
  bool setup_ready;
  uint8_t hci_state;
  bool properties_sampled;
  bool ble_enabled;
  bool allowlist_enabled;
  uint8_t allowlist_entries;
  int ble_bonds_boot;
  bool configured;
  bool scan_requested;
  bool general_discovery;
  uint32_t advertisements;
  uint32_t last_advertisement_ms;
  uint32_t scan_parameter_completions;
  uint32_t scan_enable_completions;
  uint32_t classic_stop_calls;
  uint32_t classic_stop_timeouts;
  uint32_t classic_periodic_completions;
  uint32_t classic_exit_completions;
  int classic_stop_result;
  uint8_t classic_periodic_status;
  uint8_t classic_exit_status;
  bool classic_stop_pending;
  bool classic_exit_confirmed;
  uint32_t create_command_statuses;
  uint32_t connection_completions;
  uint32_t connection_failures;
  uint32_t disconnections;
  uint32_t gap_connect_calls;
  uint32_t connect_heap_default_free;
  uint32_t connect_heap_default_largest;
  uint32_t connect_heap_internal_free;
  uint32_t connect_heap_internal_largest;
  uint32_t hci_connection_bytes;
  uint32_t recovery_heap_free;
  uint32_t recovery_heap_largest;
  uint32_t recovery_checks;
  uint32_t recovery_memory_waits;
  uint32_t recovery_resumes;
  bool recovery_waiting;
  uint8_t gap_connect_result;
  uint8_t gap_connect_address_type;
  uint8_t hid_pending;
  uint8_t hid_ready;
  uint32_t pending_state_mask;
  uint8_t pending_protocol_mask;
  uint8_t scan_parameter_status;
  uint8_t scan_enable_status;
  uint8_t create_command_status;
  uint8_t connection_status;
  uint8_t disconnect_reason;
};

struct State {
  bool safe;
  bool ble_connected;
  bool parameters_verified;
  uint16_t handle;
  uint16_t interval_units;
  uint16_t latency;
  uint16_t timeout_units;
  uint32_t generation;
  uint32_t bt_loop_ms;
  uint32_t event_counter;
  uint32_t invalidation_counter;
  uint8_t attempts;
  int request_result;
  uint8_t update_status;
  DiscoveryDiagnostics discovery;
};

static inline bool ParametersAcceptable(uint8_t status, uint16_t interval,
                                       uint16_t latency, uint16_t timeout) {
  return status == 0 && interval >= 12 && interval <= 24 &&
         latency == 0 && timeout >= 10 && timeout <= 50;
}
static inline bool LoopFresh(uint32_t now, uint32_t last_tick) {
  return now - last_tick <= 200;
}

void Begin();
void SetOwner(const uint8_t address[6]);
void ClearOwner();
State Read(uint32_t now);
}

#endif
