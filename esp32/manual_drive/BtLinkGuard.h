#ifndef ACAR_BT_LINK_GUARD_H
#define ACAR_BT_LINK_GUARD_H

#include <stdint.h>

namespace BtLinkGuard {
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
