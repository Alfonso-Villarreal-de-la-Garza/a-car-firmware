#ifndef ACAR_CONTROLLER_GUARD_POLICY_H
#define ACAR_CONTROLLER_GUARD_POLICY_H

#include "BtLinkGuard.h"
#include "ManualDriveLogic.h"

// HID reports can be emitted only when controls change. Their age is useful
// diagnostics, but a quiet stick or held Menu is not proof of a lost link.
// has_input is cleared by ResetController on every connect/disconnect.
struct ControllerGuardEvidence {
  bool connected, link_safe, ack_healthy, has_input;
  uint32_t bt_loop_ms, input_sequence;
};

static inline bool ControllerGuard_Ready(uint32_t now,const ControllerGuardEvidence &e) {
  return e.connected&&e.link_safe&&e.ack_healthy&&e.has_input&&e.input_sequence!=0U&&
      BtLinkGuard::LoopFresh(now,e.bt_loop_ms);
}

static inline bool ControllerGuard_GestureReady(uint32_t now,const ControllerGuardEvidence &e,
    const ManualDriveInput &input,bool remote_idle) {
  return ControllerGuard_Ready(now,e)&&remote_idle&&ManualDrive_Centered(input)&&!input.a&&!input.b;
}

static inline bool ControllerGuard_AutoReady(uint32_t now,const ControllerGuardEvidence &e,
    const ManualDriveInput &input,bool x,bool view,bool menu) {
  return ControllerGuard_GestureReady(now,e,input,true)&&!x&&!view&&!menu;
}

// P/G prove the BT task is still running even without new HID events. All
// manual and capture/calibration commands preserve the genuine HID sequence.
static inline uint32_t ControllerGuard_CommandInput(char operation,uint32_t input_sequence,
    uint32_t bt_loop_ms) {
  return operation=='P'||operation=='G'?bt_loop_ms:input_sequence;
}

#endif
