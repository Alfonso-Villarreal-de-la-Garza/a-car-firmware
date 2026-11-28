#ifndef ACAR_CONTROLLER_GESTURE_DIAGNOSTICS_H
#define ACAR_CONTROLLER_GESTURE_DIAGNOSTICS_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <inttypes.h>

static constexpr size_t ACAR_CONTROLLER_DIAG_JSON_BOUND=80U;
// manual.pad = [buttons, input_age_ms, hold_flags, gesture, opcode_ascii,
//               result, request_seq, ack_seq]. SENT means UART write, not MCU acceptance.
// Buttons: Menu1 View2 X4 LB8 A16 B32 RB64 Y128.
// hold_flags: Menu state bits0..1, clear state bits2..3; centered16,
// ACK healthy32, BLE guard64, HID event_recent<=300ms128 (observation only).
// Hold states 0=needs
// release, 1=ready, 2=holding, 3=fired. Counters are unsigned and wrap normally.
struct ControllerGestureRecord {
  uint8_t buttons=0,hold_flags=0,gesture=0,opcode=0,result=0;
  uint32_t input_age_ms=UINT32_MAX,request_seq=0,ack_seq=0;
};
class ControllerGestureDiagnostics {
 public:
  enum Gesture { NONE=0,MENU=1,CLEAR=2,CAPTURE=3,START=4,STOP=5 };
  enum Result { NO_RESULT=0,BEGAN=1,SENT=2,REJECTED=3,TX_FAILED=4,
    RESET_ACK=5,RESET_LINK=6,RESET_INPUT_AGE=7,RESET_CONDITION=8,RESET_REMOTE=9,
    NEEDS_RELEASE=10,MCU_ACCEPTED=11,MCU_REJECTED=12,
    REJECT_QUIET=13,REJECT_ROUTE=14,REJECT_NONEMPTY=15,
    REJECT_START_LINK=16,REJECT_START_ACK=17,REJECT_START_CONTROLS=18,
    REJECT_START_NAV_STALE=19,REJECT_START_NAV_INVALID=20,REJECT_START_NAV_STATE=21,
    REJECT_START_ROUTE_MISSING=22,REJECT_START_ROUTE_STALE=23,REJECT_START_ROUTE_COUNT=24,
    REJECT_START_FRAME=25,REJECT_START_LAST_POINT=26,REJECT_START_CLOSURE_DISTANCE=27,
    START_CONFIRMED=28,START_TIMED_OUT=29 };
  void Note(uint8_t gesture,uint8_t opcode,uint8_t result,uint32_t request_seq){
    record_.gesture=gesture;record_.opcode=opcode;record_.result=result;record_.request_seq=request_seq;
  }
  void HoldReset(uint8_t menu_state,uint8_t clear_state,uint8_t reason){
    if(menu_state==2U||clear_state==2U){
      record_.gesture=menu_state==2U?MENU:CLEAR;record_.result=reason;
    }
  }
  ControllerGestureRecord Snapshot(uint8_t buttons,uint32_t input_age_ms,
      uint8_t hold_flags,uint32_t ack_seq)const{
    ControllerGestureRecord r=record_;r.buttons=buttons;r.input_age_ms=input_age_ms;
    r.hold_flags=hold_flags;r.ack_seq=ack_seq;return r;
  }
 private:
  ControllerGestureRecord record_={};
};

inline bool ControllerGesture_AppendJson(char *out,size_t capacity,size_t &used,
    const ControllerGestureRecord &r,uint32_t elapsed=0){
  if(!out||used>=capacity)return false;
  uint64_t age=(uint64_t)r.input_age_ms+elapsed;if(age>UINT32_MAX)age=UINT32_MAX;
  int n=snprintf(out+used,capacity-used,",\"pad\":[%u,%" PRIu32 ",%u,%u,%u,%u,%" PRIu32 ",%" PRIu32 "]",
      (unsigned)r.buttons,(uint32_t)age,(unsigned)r.hold_flags,(unsigned)r.gesture,
      (unsigned)r.opcode,(unsigned)r.result,r.request_seq,r.ack_seq);
  if(n<0||(size_t)n>=capacity-used||(size_t)n>ACAR_CONTROLLER_DIAG_JSON_BOUND)return false;
  used+=(size_t)n;return true;
}
#endif
