#ifndef ACAR_BT_LINK_GUARD_H
#define ACAR_BT_LINK_GUARD_H

#include <stdint.h>

namespace BtLinkGuard {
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
