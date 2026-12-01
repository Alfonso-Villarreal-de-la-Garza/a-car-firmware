#include <Arduino.h>
#include <Bluepad32.h>
#include <esp_system.h>
#include <AcManualProtocol.h>
#include <AcDiagnosticProtocol.h>
#include <AcNavigationProtocol.h>
#include <AcLidarProtocol.h>
#include "ManualDriveLogic.h"
#include "RecoveryRequest.h"
#include "BtLinkGuard.h"
#include "TelemetrySnapshot.h"
#include "WifiTelemetry.h"
#include "FirmwareInfo.h"
#include "NavigationCapture.h"
#include "ImuSnapshot.h"
#include "RemoteAutonomyGate.h"
#include "PathSnapshot.h"
#include "PathStartRequest.h"
#include "RouteSnapshot.h"
#include "ControllerHoldRequest.h"
#include "ControllerGuardPolicy.h"
#include "LidarUartFreshness.h"

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error This sketch requires the classic ESP32 target.
#endif
#if defined(CONFIG_BLUEPAD32_USB_CONSOLE_ENABLE)
#error Disable the Bluepad32 USB console before using Arduino Serial.
#endif

constexpr uint8_t led2Pin = 27;
constexpr uint32_t statusTimeoutMs = 300;
constexpr uint32_t drivePeriodMs = 50;
constexpr uint32_t helloPeriodMs = 200;
ControllerPtr gamepad = nullptr;
ControllerPtr rejectedControllers[BP32_MAX_CONTROLLERS] = {};
ManualDriveIntent intent;
NavigationCapture navigation;
uint32_t session;
uint32_t commandSequence = 0;
uint32_t inputSequence = 0;
uint32_t lastInputMs = 0;
uint32_t lastAckMs = 0;
uint32_t lastAckSequence = 0;
uint32_t lastStatusUptime = 0;
uint32_t armSequence = 0;
uint32_t recoverySequence = 0;
RecoveryRequest recovery;
uint32_t lastHelloMs = 0;
uint32_t lastDriveMs = 0;
bool haveAck = false;
bool haveHandshake = false;
bool haveStatusUptime = false;
AcManualStatus stmStatus = {};
char lastOperation = '-';
uint32_t rxBadFrames = 0;
uint32_t txFailedFrames = 0;
TelemetrySnapshotAssembler telemetry;
ImuSnapshot imuTelemetry;
uint32_t imuFrames = 0, imuBadFrames = 0;
uint32_t telemetryBadFrames = 0;
uint32_t telemetrySnapshots = 0;
uint32_t diagnosticFrames = 0;
uint32_t diagnosticBadFrames = 0;
uint32_t navigationPoseFrames = 0;
uint32_t navigationBadFrames = 0;
uint32_t navigationCaptureEvents = 0;
uint32_t navigationRelayDropped = 0;
AcControlNavigation remoteNavigation = {};
uint32_t remoteNavigationMs = 0;
bool haveRemoteNavigation = false;
RemoteAutonomyGate remoteGate;
PathSnapshot remotePath;
PathStartRequest pathButton;
PathStartFeedback pathStartFeedback;
PathStartRequest captureButton;
ControllerHoldRequest clearButton,calibrateButton;
RouteSnapshot taughtRoute;
AcNavigationCapture authoritativeCapture={};
bool haveAuthoritativeCapture=false;
bool haveCaptureSequence=false;
uint32_t lastCaptureSequence=0;
ControllerGestureDiagnostics gestureDiagnostics;
uint8_t previousGestureButtons=0;
bool remoteStopPending = false;
struct RemoteRequestRecord {
  AcControlCommand command;
  AcControlAck ack;
  bool have, acknowledged;
};
RemoteRequestRecord remoteRequests[8] = {};
unsigned remoteRequestNext = 0;
char rxLine[AC_LIDAR_PART_BUFFER_BYTES > AC_TELEMETRY_FRAME_BYTES ?
    AC_LIDAR_PART_BUFFER_BYTES : AC_TELEMETRY_FRAME_BYTES];
size_t rxUsed = 0;
bool rxOverflow = false;
uint32_t rxLastByteMs = 0;
#if ACAR_ESPNOW_TELEMETRY
constexpr unsigned stmUartBaud = AcarFirmware::kEspNowStmBaud;
#else
constexpr unsigned stmUartBaud = AcarFirmware::kWifiStmBaud;
#endif
// Keep the original 44.44-ms maximum queued wire time at either link rate.
constexpr unsigned lidarMaximumQueuedBytes = (stmUartBaud / 115200U) * 512U;
static_assert(lidarMaximumQueuedBytes < 4096U, "LiDAR backlog guard must precede RX buffer overflow");
LidarUartFreshness lidarRxFreshness(lidarMaximumQueuedBytes);
bool lidarRxLineFresh = false;

bool IsConnected() {
  return gamepad != nullptr && gamepad->isConnected() && gamepad->isGamepad();
}

ControllerGuardEvidence ControllerEvidence(uint32_t now,const BtLinkGuard::State &guard) {
  return {IsConnected(),guard.safe,AckHealthy(now),intent.HasInput(),guard.bt_loop_ms,inputSequence};
}

uint8_t GestureButtons() {
  if(!IsConnected())return 0;
  return (gamepad->miscStart()?1U:0U)|(gamepad->miscSelect()?2U:0U)|
      (gamepad->x()?4U:0U)|(gamepad->l1()?8U:0U)|(gamepad->a()?16U:0U)|
      (gamepad->b()?32U:0U)|(gamepad->r1()?64U:0U)|(gamepad->y()?128U:0U);
}

void NoteHeldReset(uint8_t reason) {
  gestureDiagnostics.HoldReset(calibrateButton.State(),clearButton.State(),reason);
}

ControllerGestureRecord GestureRecord(uint32_t now,const BtLinkGuard::State &guard) {
  const uint32_t input_age=intent.HasInput()?now-lastInputMs:UINT32_MAX;
  uint8_t flags=calibrateButton.State()|(uint8_t)(clearButton.State()<<2);
  if(intent.HasInput()&&ManualDrive_Centered(intent.Input()))flags|=16U;
  if(AckHealthy(now))flags|=32U;
  if(guard.safe)flags|=64U;
  if(input_age<=300U)flags|=128U;
  return gestureDiagnostics.Snapshot(GestureButtons(),input_age,flags,lastAckSequence);
}

void RevokeRemoteMotion() {
  if (remoteGate.State() != RemoteAutonomyGate::IDLE) remoteStopPending = true;
  pathStartFeedback.Cancel();
  remoteGate.Revoke();
}

bool RemoteGuard(uint32_t now, const BtLinkGuard::State &guard) {
  const ManualDriveInput &input = intent.Input();
  return IsConnected() && guard.safe && intent.HasInput() &&
      input.rb && !input.a && !input.b && ManualDrive_Centered(input) &&
      AckHealthy(now) && stmStatus.session == session && stmStatus.faults == 0U && stmStatus.valid == 15U;
}

bool LocalAutoGuard(uint32_t now,const BtLinkGuard::State &guard) {
  const ManualDriveInput &input=intent.Input();
  const uint8_t buttons=GestureButtons();
  return ControllerGuard_AutoReady(now,ControllerEvidence(now,guard),input,
      (buttons&4U)!=0U,(buttons&2U)!=0U,(buttons&1U)!=0U)&&
      stmStatus.session==session&&stmStatus.faults==0U&&stmStatus.valid==15U;
}

NavigationCaptureSnapshot NavigationObservation() {
  NavigationCaptureSnapshot result=navigation.Snapshot();result.event_count=0;
  if(haveAuthoritativeCapture){result.events[0]=authoritativeCapture;result.event_count=1;}
  return result;
}

void OnRouteMeta(const char *line,size_t length,uint32_t now) {
  AcRouteMeta value;if(!AcRoute_ParseMeta(line,length,&value)){++navigationBadFrames;return;}
  if(taughtRoute.Have()&&(value.boot_id!=taughtRoute.Meta().boot_id||value.frame_seq!=taughtRoute.Meta().frame_seq))
    haveAuthoritativeCapture=false;
  if(taughtRoute.Observe(value,now))WifiTelemetry::UpdateRoute(taughtRoute);
}
void OnRouteChunk(const char *line,size_t length,uint32_t now) {
  AcRouteChunk value;if(!AcRoute_ParseChunk(line,length,&value)){++navigationBadFrames;return;}
  if(taughtRoute.Accept(value,now))WifiTelemetry::UpdateRoute(taughtRoute);
}
void OnAuthoritativeCapture(const char *line,size_t length,uint32_t now) {
  AcNavigationCapture value;
  if(!AcNavigation_ParseCapture(line,length,&value)||value.session!=session||
     AcManual_SequenceNewer(value.seq,commandSequence)||
     (haveCaptureSequence&&!AcManual_SequenceNewer(value.seq,lastCaptureSequence)))return;
  haveCaptureSequence=true;lastCaptureSequence=value.seq;
  authoritativeCapture=value;haveAuthoritativeCapture=true;++navigationCaptureEvents;
  gestureDiagnostics.Note(ControllerGestureDiagnostics::CAPTURE,'X',value.accepted?
      ControllerGestureDiagnostics::MCU_ACCEPTED:ControllerGestureDiagnostics::MCU_REJECTED,value.seq);
  if(IsConnected())gamepad->playDualRumble(0,value.accepted?80U:180U,
      value.accepted?0U:128U,value.accepted?96U:0U);
  WifiTelemetry::UpdateNavigation(NavigationObservation(),now);
  Serial.printf("event=waypoint_authoritative accepted=%u reason=%u seq=%lu\n",
      (unsigned)value.accepted,(unsigned)value.reason,(unsigned long)value.seq);
}

void RemoteAck(const AcControlCommand &command, uint32_t status, uint32_t detail, uint32_t now) {
  AcControlAck ack = {command.client_session,command.request,command.op,status,command.boot_id,detail};
  WifiTelemetry::UpdateRemoteAck(ack, now);
  for (RemoteRequestRecord &record : remoteRequests) {
    if (record.have && record.command.client_session == command.client_session && record.command.request == command.request) {
      record.ack = ack; record.acknowledged = true; break;
    }
  }
}

bool ForwardRemote(const AcControlCommand &command) {
  char wire[AC_CONTROL_FRAME_BYTES];
  size_t length = AcControl_FormatCommand(wire, sizeof(wire), &command);
  if (!length || Serial2.availableForWrite() < (int)length ||
      Serial2.write((const uint8_t *)wire, length) != length) { ++txFailedFrames; return false; }
  return true;
}

void OnRemoteAck(const char *line, size_t length, uint32_t now) {
  AcControlAck ack;
  if (!AcControl_ParseAck(line, length, &ack)) { ++rxBadFrames; return; }
  for (RemoteRequestRecord &record : remoteRequests) {
    if (record.have && record.command.client_session == ack.client_session &&
        record.command.request == ack.request && record.command.op == ack.op &&
        record.command.boot_id == ack.boot_id) {
      record.ack = ack; record.acknowledged = true;
      WifiTelemetry::UpdateRemoteAck(ack, now);
      if (remoteGate.ObserveAck(ack)) RevokeRemoteMotion();
      return;
    }
  }
  // Heartbeats are deliberately not retained over a user-operation ACK.
}

void OnAutonomy(const char *line, size_t length, uint32_t now) {
  AcControlNavigation value;
  if (!AcControl_ParseNavigation(line, length, &value)) { ++rxBadFrames; return; }
  if (!remotePath.ObserveOrigin(value,now)) return;
  if (haveRemoteNavigation && value.boot_id == remoteNavigation.boot_id &&
      !AcControl_SequenceNewer(value.seq, remoteNavigation.seq)) return;
  if (haveRemoteNavigation && value.boot_id != remoteNavigation.boot_id) RevokeRemoteMotion();
  remoteNavigation = value; remoteNavigationMs = now; haveRemoteNavigation = true;
  WifiTelemetry::UpdateAutonomy(line, length, now);
  if (remoteGate.ObserveNavigation(value)) {
    remoteStopPending = true; RevokeRemoteMotion();
  }
}

void OnPath(const char *line,size_t length,uint32_t now) {
  AcControlPath value;
  if (!AcControl_ParsePath(line,length,&value)) { ++rxBadFrames; return; }
  if (!remotePath.Accept(value,now)) return;
  WifiTelemetry::UpdatePath(line,length,now);
  if (remoteGate.ObservePath(value,now)) { remoteStopPending=true; RevokeRemoteMotion(); return; }
  if(haveRemoteNavigation&&pathStartFeedback.Confirm(session,remoteNavigation,value)){
    gestureDiagnostics.Note(ControllerGestureDiagnostics::START,'P',ControllerGestureDiagnostics::START_CONFIRMED,
        pathStartFeedback.Request());
    if(IsConnected())gamepad->playDualRumble(0,120U,96U,0U);
  }
}

void ProcessRemote(uint32_t now, const BtLinkGuard::State &guard) {
  AcControlCommand command; uint32_t received_ms;
  if (!WifiTelemetry::TakeCommand(&command, &received_ms)) return;
  (void)received_ms;
  if (command.op != AC_CONTROL_HEARTBEAT && command.op != AC_CONTROL_LIDAR_RENEW) {
    for (RemoteRequestRecord &record : remoteRequests) {
      if (!record.have || record.command.client_session != command.client_session || record.command.request != command.request) continue;
      if (memcmp(&record.command, &command, sizeof(command))) {
        WifiTelemetry::UpdateRemoteAck({command.client_session,command.request,command.op,AC_CONTROL_REPLAY,command.boot_id,0},now);
      } else if (record.acknowledged) WifiTelemetry::UpdateRemoteAck(record.ack, now);
      return; // A duplicate never resubmits NAV_START or a PID update.
    }
    remoteRequests[remoteRequestNext] = {command,{},true,false};
    remoteRequestNext = (remoteRequestNext + 1U) % 8U;
  }
  if (command.op == AC_CONTROL_STOP) {
    RevokeRemoteMotion(); intent.StopMotion();
    Send('S',0,0,guard,nullptr);
    if (!ForwardRemote(command)) RemoteAck(command,AC_CONTROL_UART,0,now);
    return;
  }
  if (command.op == AC_CONTROL_PATH_INVALIDATE) {
    if (remoteGate.PathActive()) {
      RevokeRemoteMotion(); intent.StopMotion();
      Send('S',0,0,guard,nullptr);
    }
    if (!ForwardRemote(command)) RemoteAck(command,AC_CONTROL_UART,0,now);
    return;
  }
  bool disarmed = stmStatus.state == AC_MANUAL_DISARMED && !intent.HasPermission() && !intent.ArmPending() &&
      remoteGate.State() == RemoteAutonomyGate::IDLE && !remoteStopPending;
  if (command.op == AC_CONTROL_LIDAR_START || command.op == AC_CONTROL_LIDAR_STOP ||
      command.op == AC_CONTROL_LIDAR_RENEW) {
    const bool stop = command.op == AC_CONTROL_LIDAR_STOP;
    if (command.b || command.c || (stop ? command.a != 0U : command.a == 0U)) {
      if (command.op != AC_CONTROL_LIDAR_RENEW) RemoteAck(command,AC_CONTROL_RANGE,0,now);
      return;
    }
    if (command.op == AC_CONTROL_LIDAR_START && (!disarmed || !AckHealthy(now))) {
      RemoteAck(command,AC_CONTROL_STATE,0,now); return;
    }
    // Sensor STOP/RENEW remains available during manual motion. This branch
    // neither claims motor ownership nor changes the Xbox deadman/lease.
    if (!ForwardRemote(command) && command.op != AC_CONTROL_LIDAR_RENEW)
      RemoteAck(command,AC_CONTROL_UART,0,now);
    return;
  }
  if (command.op == AC_CONTROL_PID) {
    const uint32_t gains[3] = {command.a,command.b,command.c};
    for (uint32_t bits : gains) {
      if ((bits & UINT32_C(0x80000000)) || !AcControl_FiniteFloatBits(bits) || AcControl_BitsFloat(bits) > 10.0f) {
        RemoteAck(command,AC_CONTROL_RANGE,0,now); return;
      }
    }
    if (!disarmed || !AckHealthy(now)) { RemoteAck(command,AC_CONTROL_STATE,0,now); return; }
  } else if (command.op == AC_CONTROL_NAV_START || command.op == AC_CONTROL_PATH_START) {
    if (!disarmed || !RemoteGuard(now,guard) || !haveRemoteNavigation ||
        now - remoteNavigationMs >= 500U || remoteNavigation.boot_id != command.boot_id ||
        (remoteNavigation.flags & 31U) != 31U) {
      RemoteAck(command,AC_CONTROL_GUARD,0,now); return;
    }
    if (command.op==AC_CONTROL_NAV_START &&
        (command.a!=1000U || command.b!=100U || command.c!=0U)) {
      RemoteAck(command,AC_CONTROL_RANGE,0,now); return;
    }
    if (command.op==AC_CONTROL_PATH_START && (!remotePath.Have() ||
        !PathStartRequest::RouteReady(remotePath.Value(),remotePath.ReceivedMs(),
            remoteNavigation,remoteNavigationMs,now) ||
        command.a!=remotePath.Value().route_token || command.b!=remotePath.Value().frame_seq)) {
      RemoteAck(command,AC_CONTROL_GUARD,0,now); return;
    }
    if (!Send('D',0,0,guard,nullptr)) { RemoteAck(command,AC_CONTROL_UART,0,now); return; }
  } else if (command.op == AC_CONTROL_HEARTBEAT) {
    if (!remoteGate.HeartbeatAllowed(command,now,RemoteGuard(now,guard),haveRemoteNavigation,remoteNavigationMs)) {
      RemoteAck(command,AC_CONTROL_GUARD,0,now); return;
    }
  } else if (!disarmed || !AckHealthy(now)) { RemoteAck(command,AC_CONTROL_STATE,0,now); return; }
  if (!ForwardRemote(command)) { RemoteAck(command,AC_CONTROL_UART,0,now); return; }
  if (command.op == AC_CONTROL_NAV_START || command.op == AC_CONTROL_PATH_START) {
    remoteGate.Begin(command,now);
    lastDriveMs = now;
  }
}

void RejectPathStart(uint8_t result) {
  pathStartFeedback.Cancel();
  gestureDiagnostics.Note(ControllerGestureDiagnostics::START,'P',result,0);
  if(IsConnected())gamepad->playDualRumble(0,180U,0U,128U);
  Serial.printf("event=path_start_rejected source=xbox result=%u\n",(unsigned)result);
}

void ProcessPathButton(bool edge,uint32_t now,const BtLinkGuard::State &guard) {
  if (!edge) return;
  if (remoteGate.State()!=RemoteAutonomyGate::IDLE) {
    gestureDiagnostics.Note(ControllerGestureDiagnostics::STOP,'S',ControllerGestureDiagnostics::BEGAN,0);
    RevokeRemoteMotion(); intent.StopMotion(); return;
  }
  if(!IsConnected()||!guard.safe||!BtLinkGuard::LoopFresh(now,guard.bt_loop_ms)){
    RejectPathStart(ControllerGestureDiagnostics::REJECT_START_LINK);return;
  }
  if(!AckHealthy(now)){RejectPathStart(ControllerGestureDiagnostics::REJECT_START_ACK);return;}
  if(!LocalAutoGuard(now,guard)){
    uint8_t result=stmStatus.session!=session||stmStatus.faults||stmStatus.valid!=15U?
        ControllerGestureDiagnostics::REJECT_START_NAV_INVALID:ControllerGestureDiagnostics::REJECT_START_CONTROLS;
    RejectPathStart(result);return;
  }
  if(!haveRemoteNavigation||now-remoteNavigationMs>=500U){
    RejectPathStart(ControllerGestureDiagnostics::REJECT_START_NAV_STALE);return;
  }
  if((remoteNavigation.flags&7U)!=7U){RejectPathStart(ControllerGestureDiagnostics::REJECT_START_NAV_INVALID);return;}
  if(!PathStartRequest::LocalStartStateAllowed(remoteNavigation.state,remoteNavigation.reason)){
    RejectPathStart(ControllerGestureDiagnostics::REJECT_START_NAV_STATE);return;
  }
  if(!taughtRoute.Have()){RejectPathStart(ControllerGestureDiagnostics::REJECT_START_ROUTE_MISSING);return;}
  if(now-taughtRoute.ReceivedMs()>=500U){RejectPathStart(ControllerGestureDiagnostics::REJECT_START_ROUTE_STALE);return;}
  if(taughtRoute.Meta().count<2U){RejectPathStart(ControllerGestureDiagnostics::REJECT_START_ROUTE_COUNT);return;}
  if(taughtRoute.Meta().boot_id!=remoteNavigation.boot_id||taughtRoute.Meta().frame_seq!=remoteNavigation.frame_seq){
    RejectPathStart(ControllerGestureDiagnostics::REJECT_START_FRAME);return;
  }
  const unsigned last=taughtRoute.Meta().count-1U;
  if(!PathStartRequest::NearLastPoint(remoteNavigation.x_mm,remoteNavigation.y_mm,taughtRoute.X(last),taughtRoute.Y(last))){
    RejectPathStart(ControllerGestureDiagnostics::REJECT_START_LAST_POINT);return;
  }
  if(!PathStartRequest::DirectReturnAllowed(taughtRoute.X(last),taughtRoute.Y(last),taughtRoute.X(0),taughtRoute.Y(0))){
    RejectPathStart(ControllerGestureDiagnostics::REJECT_START_CLOSURE_DISTANCE);return;
  }
  intent.StopMotion();
  (void)intent.TakeStopRequest();
  if (!Send('P',0,0,guard,nullptr)) {
    RejectPathStart(ControllerGestureDiagnostics::TX_FAILED);
    remoteStopPending=true; return;
  }
  gestureDiagnostics.Note(ControllerGestureDiagnostics::START,'P',ControllerGestureDiagnostics::SENT,commandSequence);
  pathStartFeedback.Begin(session,remoteNavigation.boot_id,remoteNavigation.frame_seq,taughtRoute.Meta().revision,
      taughtRoute.Meta().count,commandSequence,remoteNavigation.seq,remoteNavigation.time_ms,now);
  remoteGate.BeginController(session,remoteNavigation.boot_id,remoteNavigation.frame_seq,
      taughtRoute.Meta().revision,now);
  lastDriveMs=now;
  Serial.printf("event=path_start_requested source=xbox token=%lu\n",
      (unsigned long)taughtRoute.Meta().revision);
}

void ProcessHeldRequest(ControllerHoldRequest::Action action,char operation,uint32_t now,
    const BtLinkGuard::State &guard) {
  if(action==ControllerHoldRequest::NONE)return;
  const uint8_t gesture=operation=='K'?ControllerGestureDiagnostics::MENU:ControllerGestureDiagnostics::CLEAR;
  if(action==ControllerHoldRequest::BEGIN){
    intent.StopMotion();(void)intent.TakeStopRequest();
    const bool sent=Send('S',0,0,guard,nullptr);
    gestureDiagnostics.Note(gesture,'S',sent?ControllerGestureDiagnostics::BEGAN:ControllerGestureDiagnostics::TX_FAILED,
        sent?commandSequence:0U);
    if(!sent)remoteStopPending=true;
    return;
  }
  const bool quiet=stmStatus.state==AC_MANUAL_DISARMED&&!intent.HasPermission()&&!intent.ArmPending();
  if(!quiet||!AckHealthy(now)||!taughtRoute.Have()||now-taughtRoute.ReceivedMs()>=500U||
      (operation=='K'&&taughtRoute.Meta().count!=0U)){
    const uint8_t result=!quiet?ControllerGestureDiagnostics::REJECT_QUIET:
        !AckHealthy(now)?ControllerGestureDiagnostics::RESET_ACK:
        (!taughtRoute.Have()||now-taughtRoute.ReceivedMs()>=500U)?ControllerGestureDiagnostics::REJECT_ROUTE:
        ControllerGestureDiagnostics::REJECT_NONEMPTY;
    gestureDiagnostics.Note(gesture,(uint8_t)operation,result,0);
    Serial.println("event=xbox_gesture_rejected reason=quiet_or_route");return;
  }
  const bool sent=Send(operation,0,0,guard,nullptr);
  gestureDiagnostics.Note(gesture,(uint8_t)operation,sent?ControllerGestureDiagnostics::SENT:ControllerGestureDiagnostics::TX_FAILED,
      sent?commandSequence:0U);
  if(!sent)remoteStopPending=true;
}

bool AckHealthy(uint32_t now) {
  return haveHandshake && haveAck && now - lastAckMs <= statusTimeoutMs;
}

bool MayRequestArm(uint32_t now, const BtLinkGuard::State &guard) {
  return IsConnected() && guard.safe && intent.HasInput() && AckHealthy(now) &&
         stmStatus.session == session && stmStatus.state == AC_MANUAL_DISARMED &&
         stmStatus.faults == 0 && stmStatus.valid == 15 &&
         stmStatus.reason != AC_MANUAL_REASON_CALIBRATION &&
         stmStatus.reason != AC_MANUAL_REASON_USB_OWNER;
}

bool MayRequestRecovery(uint32_t now, const BtLinkGuard::State &guard) {
  return IsConnected() && guard.safe && intent.HasInput() && AckHealthy(now) &&
         stmStatus.session == session && stmStatus.state == AC_MANUAL_FAULT &&
         stmStatus.faults != 0 && stmStatus.valid == 15 &&
         !intent.HasPermission() && !intent.ArmPending();
}

uint8_t Flags(const BtLinkGuard::State &guard) {
  return (intent.HasInput() && intent.Input().rb ? 1U : 0U) |
         (IsConnected() && guard.safe ? 2U : 0U) |
         (IsConnected() && intent.HasInput() ? 4U : 0U) |
         (intent.FullPower() ? AC_MANUAL_FLAG_FULL_POWER : 0U);
}

bool Send(char operation, int16_t left, int16_t right,
          const BtLinkGuard::State &guard, uint32_t *sentSequence) {
  AcManualCommand command = {};
  command.session = session;
  command.seq = ++commandSequence;
  command.input = ControllerGuard_CommandInput(operation,inputSequence,guard.bt_loop_ms);
  command.flags = Flags(guard);
  if(operation=='P'||operation=='G'||operation=='X'||operation=='C'||operation=='K')
    command.flags&=(uint8_t)~AC_MANUAL_FLAG_FULL_POWER;
  if (operation == 'H' && intent.HasInput() &&
      (intent.Input().a || intent.Input().b || !ManualDrive_Centered(intent.Input()))) {
    command.flags &= (uint8_t)~1U;
  }
  command.op = operation;
  command.left = left;
  command.right = right;
  char frame[AC_MANUAL_FRAME_BYTES];
  size_t length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  const uint32_t sentAt = millis();
  if (length == 0 || Serial2.write((const uint8_t *)frame, length) != length) {
    ++txFailedFrames;
    return false;
  }
  imuTelemetry.SentCommand(command.seq, sentAt);
  lastOperation = operation;
  if (sentSequence != nullptr) { *sentSequence = command.seq; }
  return true;
}

const char *CaptureReason(uint8_t reason) {
  switch (reason) {
    case AC_NAV_CAPTURE_OK: return "ok";
    case AC_NAV_CAPTURE_NO_POSE: return "pose_missing";
    case AC_NAV_CAPTURE_STALE: return "pose_stale";
    default: return "pose_or_link_invalid";
  }
}

void RelayCapture(const AcNavigationCapture &capture) {
  char frame[AC_NAVIGATION_FRAME_BYTES];
  size_t length = AcNavigation_FormatCapture(frame, sizeof(frame), &capture);
  bool sent = false;
  // Metadata uses its own sequence and never calls Send(), renews a manual
  // lease, or waits for UART room. Wi-Fi history retains even an unsent event.
  if (length && Serial2.availableForWrite() >= (int)length) {
    sent = Serial2.write((const uint8_t *)frame, length) == length;
  }
  if (!sent) { ++navigationRelayDropped; }
  ++navigationCaptureEvents;
  Serial.printf("event=waypoint_capture accepted=%u reason=%s seq=%lu usb_relay=%u\n",
      (unsigned)capture.accepted, CaptureReason(capture.reason), (unsigned long)capture.seq, (unsigned)sent);
  WifiTelemetry::UpdateNavigation(navigation.Snapshot(), millis());
}

void OnStatus(const char *line, size_t length, uint32_t now) {
  AcManualStatus status;
  if (!AcManual_ParseStatus(line, length, &status)) {
    ++rxBadFrames;
    return;
  }
  if (status.session != session) {
    // A boot status (session zero) or changed owner revokes local permission.
    intent.Cancel();
    RevokeRemoteMotion(); haveRemoteNavigation = false;
    recovery.Cancel();
    navigation.Invalidate();
    haveHandshake = false;
    haveAck = false;
    haveStatusUptime = false;
    telemetry.Reset();
    imuTelemetry.Invalidate();
    WifiTelemetry::Invalidate();
    stmStatus = status;
    return;
  }
  if (haveStatusUptime && status.uptime < lastStatusUptime) {
    intent.Cancel();
    RevokeRemoteMotion(); haveRemoteNavigation = false;
    recovery.Cancel();
    navigation.Invalidate();
    haveHandshake = false;
    haveAck = false;
    telemetry.Reset();
    imuTelemetry.Invalidate();
    WifiTelemetry::Invalidate();
  }
  lastStatusUptime = status.uptime;
  haveStatusUptime = true;
  if (status.faults != 0 || status.valid != 15 || status.state == AC_MANUAL_FAULT ||
      (intent.HasPermission() && status.state == AC_MANUAL_DISARMED)) {
    // Revoke motion, but allow an explicit B hold to request safe recovery.
    intent.StopMotion();
    RevokeRemoteMotion();
  }
  // CRC-valid duplicate/replayed ACKs never renew the link deadline.
  if ((haveAck && !AcManual_SequenceNewer(status.ackseq, lastAckSequence)) ||
      AcManual_SequenceNewer(status.ackseq, commandSequence)) {
    return;
  }
  stmStatus = status;
  lastAckSequence = status.ackseq;
  lastAckMs = now;
  haveAck = true;
  haveHandshake = true;
  if (lidarRxFreshness.AcceptClock(lidarRxLineFresh))
    WifiTelemetry::UpdateLidarClock(status.uptime, now);
  navigation.ObserveStmStatus(status.uptime, now);
  imuTelemetry.ObserveStmStatus(status.uptime, status.ackseq, now);
  RecoveryRequest::Result recoveryResult = recovery.Observe(status, now);
  if (recoveryResult != RecoveryRequest::NONE) {
    Serial.printf("event=manual_recovery_ack accepted=%u result=%u state=%lu reason=%lu\n",
        recoveryResult == RecoveryRequest::ACCEPTED, (unsigned)recoveryResult,
        (unsigned long)status.state, (unsigned long)status.reason);
  }
  if (intent.ArmPending() &&
      (status.ackseq == armSequence || AcManual_SequenceNewer(status.ackseq, armSequence))) {
    if (status.state == AC_MANUAL_READY && status.faults == 0 && status.valid == 15) {
      intent.ConfirmArm();
      Serial.println("event=manual_authorized");
    } else {
      intent.Cancel();
      Serial.printf("event=manual_arm_rejected state=%lu reason=%lu\n",
                    (unsigned long)status.state, (unsigned long)status.reason);
    }
  }
}

void ReceiveStatus(uint32_t now) {
  if (lidarRxFreshness.Begin((unsigned)Serial2.available())) {
    WifiTelemetry::InvalidateLidarRx();
    lidarRxLineFresh = false;
  }
  if (rxUsed != 0 && now - rxLastByteMs > 100) {
    rxUsed = 0;
    rxOverflow = false;
    ++rxBadFrames;
  }
  unsigned budget = 1024;
  while (budget-- != 0 && Serial2.available()) {
    int value = Serial2.read();
    if (value < 0) { break; }
    rxLastByteMs = now;
    if (value == '\n') {
      if (!rxOverflow && rxUsed != 0) {
        if (rxUsed >= 4 && memcmp(rxLine, "@L3,", 4) == 0) {
          if (lidarRxFreshness.SensorAllowed(lidarRxLineFresh))
            WifiTelemetry::UpdateLidarPart(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@L4,", 4) == 0) {
          if (lidarRxFreshness.SensorAllowed(lidarRxLineFresh))
            WifiTelemetry::UpdateLidarStatus(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@A1,", 4) == 0) {
          OnRemoteAck(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@R1,", 4) == 0) {
          OnRouteMeta(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@V1,", 4) == 0) {
          OnRouteChunk(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@W1,", 4) == 0) {
          OnAuthoritativeCapture(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@N1,", 4) == 0) {
          OnAutonomy(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@Q1,", 4) == 0) {
          OnPath(rxLine,rxUsed,now);
        } else if (rxUsed >= 4 && memcmp(rxLine, "@I1,", 4) == 0) {
          AcImuFrame frame;
          if (!AcImu_Parse(rxLine, rxUsed, &frame)) { ++imuBadFrames; }
          else if (imuTelemetry.Accept(frame, now)) {
            WifiTelemetry::UpdateImu(imuTelemetry.Snapshot());
            ++imuFrames;
          }
        } else if (rxUsed >= 4 && memcmp(rxLine, "@P1,", 4) == 0) {
          AcNavigationPose pose;
          if (AcNavigation_ParsePose(rxLine, rxUsed, &pose)) {
            if (navigation.AcceptPose(pose, now)) { ++navigationPoseFrames; }
          } else { ++navigationBadFrames; }
        } else if (rxUsed >= 4 && memcmp(rxLine, "@T1,", 4) == 0) {
          AcTelemetryWheel wheel;
          if (!AcTelemetry_ParseWheel(rxLine, rxUsed, &wheel)) { ++telemetryBadFrames; }
          else if (telemetry.Accept(wheel, now)) {
            WifiTelemetry::Publish(telemetry.Wheels(), telemetry.StartedMs());
            ++telemetrySnapshots;
          }
        } else if (rxUsed >= 4 && memcmp(rxLine, "@D1,", 4) == 0) {
          AcDiagnostic diagnostic;
          if (AcDiagnostic_Parse(rxLine, rxUsed, &diagnostic)) {
            ++diagnosticFrames;
            WifiTelemetry::UpdateDiagnostic(diagnostic, now);
            Serial.write((const uint8_t *)rxLine, rxUsed);
            Serial.println();
          } else { ++diagnosticBadFrames; }
        } else { OnStatus(rxLine, rxUsed, now); }
      }
      else if (rxOverflow) { ++rxBadFrames; }
      rxUsed = 0;
      rxOverflow = false;
    } else if (!rxOverflow) {
      if (rxUsed == 0U) lidarRxLineFresh = lidarRxFreshness.LineMayStart();
      if (rxUsed < sizeof(rxLine) - 1) { rxLine[rxUsed++] = (char)value; }
      else { rxOverflow = true; }
    }
  }
  lidarRxFreshness.End((unsigned)Serial2.available());
}

void onConnectedController(ControllerPtr controller) {
  if (!controller->isGamepad() ||
      controller->getModel() != Controller::CONTROLLER_TYPE_XBoxOneController ||
      (gamepad != nullptr && gamepad != controller)) {
    int index = controller->index();
    if (index >= 0 && index < BP32_MAX_CONTROLLERS) { rejectedControllers[index] = controller; }
    Serial.printf("event=rejected index=%d\n", index);
    return;
  }
  gamepad = controller;
  intent.ResetController();
  RevokeRemoteMotion();
  recovery.Cancel();
  navigation.Invalidate();
  const ControllerProperties properties = controller->getProperties();
  BtLinkGuard::SetOwner(properties.btaddr);
  Serial.printf("event=connected model=\"%s\" vid=0x%04x pid=0x%04x\n",
                controller->getModelName().c_str(), properties.vendor_id, properties.product_id);
}

void onDisconnectedController(ControllerPtr controller) {
  int index = controller->index();
  if (index >= 0 && index < BP32_MAX_CONTROLLERS) { rejectedControllers[index] = nullptr; }
  if (controller != gamepad) { return; }
  intent.ResetController();
  RevokeRemoteMotion();
  recovery.Cancel();
  navigation.Invalidate();
  BtLinkGuard::ClearOwner();
  gamepad = nullptr;
  Serial.println("event=disconnected");
}

void setup() {
  pinMode(led2Pin, OUTPUT);
  digitalWrite(led2Pin, LOW);
  Serial.begin(115200);
  Serial2.setRxBufferSize(4096);
  Serial2.setTxBufferSize(512);
  Serial2.begin(stmUartBaud, SERIAL_8N1, 16, 17);
  session = esp_random();
  if (session == 0) { session = 1; }
  navigation.SetSession(session);
  taughtRoute.SetSession(session);
#if ACAR_ESPNOW_TELEMETRY
  constexpr unsigned firmwareVersion = AcarFirmware::kEspNowVersion;
  const char *transportName = "espnow";
  const char *transportFailure = "event=espnow_task_failed";
#else
  constexpr unsigned firmwareVersion = AcarFirmware::kWifiVersion;
  const char *transportName = "wifi";
  const char *transportFailure = "event=wifi_task_failed";
#endif
  if (!WifiTelemetry::Begin(session)) { Serial.println(transportFailure); }
  BP32.setup(&onConnectedController, &onDisconnectedController);
  BtLinkGuard::Begin();
  Serial.printf("identity profile=xbox-manual version=%u transport=%s capture_button=X autonomy_button=LB session=%lu reset_reason=%u normal_rpm=%u max_rpm=%u high_output_limit_pct=100 uart2_rx=16 uart2_tx=17 led2_gpio=27\n",
                firmwareVersion, transportName, (unsigned long)session,
                (unsigned)esp_reset_reason(), (unsigned)AC_MANUAL_NORMAL_MAX_RPM,
                (unsigned)AC_MANUAL_FULL_MAX_RPM);
  Serial.println("event=ready manual=disarmed");
  Serial.printf("uart2 configured_baud=%u actual_baud=%lu lidar_backlog_bytes=%u\n",
                stmUartBaud, (unsigned long)Serial2.baudRate(), lidarMaximumQueuedBytes);
}

void loop() {
  bool dataUpdated = BP32.update();
  for (ControllerPtr &rejected : rejectedControllers) {
    if (rejected == nullptr) { continue; }
    ControllerPtr controller = rejected;
    rejected = nullptr;
    controller->disconnect();
    break;
  }
  uint32_t now = millis();
  bool captureReady = false;
  bool pathButtonEdge = false;
  BtLinkGuard::State guard = BtLinkGuard::Read(now);
  static uint32_t lastGuardInvalidation;
  if (guard.invalidation_counter != lastGuardInvalidation) {
    NoteHeldReset(ControllerGestureDiagnostics::RESET_LINK);
    // Recovery between two application iterations must not restore old permission.
    intent.Cancel();
    RevokeRemoteMotion();
    recovery.Cancel();
    navigation.Invalidate();
    pathButton.Reset();
    captureButton.Reset();clearButton.Reset();calibrateButton.Reset();
    lastGuardInvalidation = guard.invalidation_counter;
  }
  ReceiveStatus(now);
  if (IsConnected() && dataUpdated && gamepad->hasData()) {
    ++inputSequence;
    lastInputMs = now;
    ManualDriveInput input = {
        (int16_t)gamepad->axisX(), (int16_t)gamepad->axisY(),
        gamepad->a(), gamepad->b(), gamepad->r1(), gamepad->y()};
    intent.NewInput(input, remoteGate.State() == RemoteAutonomyGate::IDLE && MayRequestArm(now, guard));
    const bool usable=ControllerGuard_Ready(now,ControllerEvidence(now,guard));
    pathButtonEdge=pathButton.Edge(gamepad->l1(),usable);
    captureReady=captureButton.Edge(gamepad->x(),usable&&remoteGate.State()==RemoteAutonomyGate::IDLE&&!gamepad->miscSelect());
  }
  if (!IsConnected() || !guard.safe || !AckHealthy(now)) {
    intent.Cancel();
    recovery.Cancel();
  }
  if (!IsConnected() || !guard.safe || !AckHealthy(now)) {
    NoteHeldReset((!IsConnected()||!guard.safe)?ControllerGestureDiagnostics::RESET_LINK:
        ControllerGestureDiagnostics::RESET_ACK);
    navigation.ResetInput(); pathButton.Reset();captureButton.Reset();clearButton.Reset();calibrateButton.Reset();
  }
  if (recovery.Expire(now) == RecoveryRequest::TIMED_OUT) {
    Serial.println("event=manual_recovery_timeout accepted=0");
  }
  intent.TickRecovery(now, MayRequestRecovery(now, guard));

  if(pathStartFeedback.TimedOut(now)){
    gestureDiagnostics.Note(ControllerGestureDiagnostics::START,'P',ControllerGestureDiagnostics::START_TIMED_OUT,
        pathStartFeedback.Request());
    if(IsConnected())gamepad->playDualRumble(0,180U,0U,128U);
  }

  const bool localAutoSafe=LocalAutoGuard(now,guard);
  if (remoteGate.MustStop(now,remoteGate.Owner()==2U?localAutoSafe:RemoteGuard(now,guard),haveRemoteNavigation,remoteNavigationMs)) {
    RevokeRemoteMotion();
  }
  ProcessRemote(now,guard);
  ProcessPathButton(pathButtonEdge,now,guard);
  const bool gestureSafe=ControllerGuard_GestureReady(now,ControllerEvidence(now,guard),
      intent.Input(),remoteGate.State()==RemoteAutonomyGate::IDLE);
  const bool clearHeld=IsConnected()&&gamepad->miscSelect()&&gamepad->x();
  const bool calHeld=IsConnected()&&gamepad->miscStart()&&!gamepad->x();
  const uint8_t unsafeReason=(!IsConnected()||!guard.safe||!BtLinkGuard::LoopFresh(now,guard.bt_loop_ms))?
      ControllerGestureDiagnostics::RESET_LINK:
      !AckHealthy(now)?ControllerGestureDiagnostics::RESET_ACK:
      remoteGate.State()!=RemoteAutonomyGate::IDLE?ControllerGestureDiagnostics::RESET_REMOTE:
      ControllerGestureDiagnostics::RESET_CONDITION;
  if(!gestureSafe)NoteHeldReset(unsafeReason);
  const uint8_t buttons=GestureButtons();
  if(calHeld&&!(previousGestureButtons&1U)&&calibrateButton.State()==0U)
    gestureDiagnostics.Note(ControllerGestureDiagnostics::MENU,'K',gestureSafe?
        ControllerGestureDiagnostics::NEEDS_RELEASE:unsafeReason,0);
  if(clearHeld&&(previousGestureButtons&6U)!=6U&&clearButton.State()==0U)
    gestureDiagnostics.Note(ControllerGestureDiagnostics::CLEAR,'C',gestureSafe?
        ControllerGestureDiagnostics::NEEDS_RELEASE:unsafeReason,0);
  previousGestureButtons=buttons;
  ProcessHeldRequest(clearButton.Poll(clearHeld,gestureSafe&&!calHeld,now,1000U),'C',now,guard);
  ProcessHeldRequest(calibrateButton.Poll(calHeld,gestureSafe&&!clearHeld,now,2000U),'K',now,guard);

  if (remoteStopPending || intent.TakeStopRequest()) {
    remoteStopPending = false;
    recovery.Cancel();
    Send('S', 0, 0, guard, nullptr);
    lastHelloMs = now;
    Serial.println("event=manual_stop");
  } else if (remoteGate.State() != RemoteAutonomyGate::IDLE) {
    // Centered D frames carry only the fresh physical Xbox permission. STM32
    // intercepts them while autonomous, without replacing its control output.
    if (now - lastDriveMs >= drivePeriodMs) {
      if (!Send(remoteGate.Owner()==2U?'G':'D',0,0,guard,nullptr)) RevokeRemoteMotion();
      lastDriveMs = now;
    }
  } else if (intent.TakeArmRequest()) {
    if (MayRequestArm(now, guard) &&
        Send('A', 0, 0, guard, &armSequence)) {
      intent.MarkArmSent();
      Serial.printf("event=manual_arm_requested seq=%lu\n", (unsigned long)armSequence);
    } else { intent.Cancel(); }
  } else if (intent.TakeRecoveryRequest()) {
    if (MayRequestRecovery(now, guard) &&
        Send('R', 0, 0, guard, &recoverySequence)) {
      recovery.Begin(recoverySequence, now);
      Serial.printf("event=manual_recovery_requested seq=%lu\n", (unsigned long)recoverySequence);
    }
  } else if (intent.HasPermission() && now - lastDriveMs >= drivePeriodMs) {
    ManualDriveTargets targets = intent.Targets();
    if (!Send('D', targets.left, targets.right, guard, nullptr)) { intent.Cancel(); }
    lastDriveMs = now;
  } else if (!intent.HasPermission() && !intent.ArmPending() && RemoteGuard(now,guard) &&
             now - lastDriveMs >= drivePeriodMs) {
    Send('D',0,0,guard,nullptr);
    lastDriveMs = now;
  } else if (!intent.HasPermission() && !intent.ArmPending() && !recovery.Pending() &&
             !RemoteGuard(now,guard) &&
             now - lastHelloMs >= helloPeriodMs) {
    Send('H', 0, 0, guard, nullptr);
    lastHelloMs = now;
  }

  // STOP/drive/authorization traffic wins UART priority over observational X.
  if(captureReady&&remoteGate.State()==RemoteAutonomyGate::IDLE&&!clearHeld&&!calHeld){
    const bool sent=Send('X',0,0,guard,nullptr);
    gestureDiagnostics.Note(ControllerGestureDiagnostics::CAPTURE,'X',sent?
        ControllerGestureDiagnostics::SENT:ControllerGestureDiagnostics::TX_FAILED,sent?commandSequence:0U);
    if(!sent)++navigationRelayDropped;
  }

  digitalWrite(led2Pin, IsConnected() || ((now / 250U) & 1U) ? HIGH : LOW);
  static uint32_t lastGuardEvent = UINT32_MAX;
  if (guard.event_counter != lastGuardEvent) {
    lastGuardEvent = guard.event_counter;
    Serial.printf("bt_guard t=%lu safe=%u ble=%u verified=%u handle=%u interval_units=%u latency=%u timeout_ms=%u attempts=%u request_result=%d update_status=%u invalidations=%lu\n",
                  (unsigned long)now, guard.safe, guard.ble_connected, guard.parameters_verified,
                  guard.handle, guard.interval_units, guard.latency, guard.timeout_units * 10U,
                  guard.attempts, guard.request_result, guard.update_status,
                  (unsigned long)guard.invalidation_counter);
  }
  static uint32_t lastReportMs;
  if (now - lastReportMs >= 100) {
    lastReportMs = now;
    WifiTelemetry::ManualState wirelessState = {
        IsConnected(), guard.safe, (uint8_t)intent.State(), stmStatus.state,
        stmStatus.faults, stmStatus.valid, stmStatus.reason,
        haveAck ? now - lastAckMs : UINT32_C(1000000),GestureRecord(now,guard)};
    WifiTelemetry::UpdateManual(wirelessState, now);
    WifiTelemetry::UpdateNavigation(NavigationObservation(), now);
#if !ACAR_ESPNOW_TELEMETRY
    ManualDriveTargets targets = intent.Targets();
    const ManualDriveInput &input = intent.Input();
    Serial.printf("manual t=%lu connected=%u ble_guard=%u bt_loop_age=%lu input=%lu input_age=%lu permission=%u x=%d y=%d a=%u b=%u rb=%u y_button=%u full_power=%u left=%d right=%d txseq=%lu ackseq=%lu ack_age=%lu stm_state=%lu faults=%lu valid=%lu reason=%lu op=%c rx_bad=%lu tx_failed=%lu\n",
                  (unsigned long)now, IsConnected(), guard.safe,
                  (unsigned long)(now - guard.bt_loop_ms), (unsigned long)inputSequence,
                  (unsigned long)(intent.HasInput() ? now - lastInputMs : 0),
                  (unsigned)intent.State(), input.x, input.y, input.a, input.b, input.rb,
                  input.y_button, intent.FullPower(),
                  targets.left, targets.right,
                  (unsigned long)commandSequence, (unsigned long)lastAckSequence,
                  (unsigned long)(haveAck ? now - lastAckMs : 0),
                  (unsigned long)stmStatus.state, (unsigned long)stmStatus.faults,
                  (unsigned long)stmStatus.valid, (unsigned long)stmStatus.reason,
                  lastOperation, (unsigned long)rxBadFrames, (unsigned long)txFailedFrames);
#endif
  }
#if !ACAR_ESPNOW_TELEMETRY
  static uint32_t lastTelemetryReportMs;
  if (now - lastTelemetryReportMs >= 2000) {
    lastTelemetryReportMs = now;
    const BtLinkGuard::DiscoveryDiagnostics &diagnostic = guard.discovery;
    Serial.printf("bt_discovery t=%lu setup_ready=%u hci_state=%u properties_sampled=%u ble_enabled=%u allowlist_enabled=%u allowlist_entries=%u ble_bonds_boot=%d configured=%u scan_requested=%u general_discovery=%u advertisements=%lu advert_age_ms=%lu scan_params_count=%lu scan_params_status=%u scan_enable_count=%lu scan_enable_status=%u create_count=%lu create_status=%u connection_count=%lu connection_failures=%lu connection_status=%u disconnect_count=%lu disconnect_reason=%u gap_connect_calls=%lu gap_connect_result=%u gap_address_type=%u hid_pending=%u hid_ready=%u pending_states=0x%lx pending_protocols=0x%x connect_default_free=%lu connect_default_largest=%lu connect_internal_free=%lu connect_internal_largest=%lu hci_connection_bytes=%lu\n",
        (unsigned long)now, diagnostic.setup_ready, diagnostic.hci_state,
        diagnostic.properties_sampled, diagnostic.ble_enabled, diagnostic.allowlist_enabled,
        diagnostic.allowlist_entries, diagnostic.ble_bonds_boot,
        diagnostic.configured, diagnostic.scan_requested, diagnostic.general_discovery,
        (unsigned long)diagnostic.advertisements,
        (unsigned long)(diagnostic.advertisements ? now - diagnostic.last_advertisement_ms : UINT32_MAX),
        (unsigned long)diagnostic.scan_parameter_completions, diagnostic.scan_parameter_status,
        (unsigned long)diagnostic.scan_enable_completions, diagnostic.scan_enable_status,
        (unsigned long)diagnostic.create_command_statuses, diagnostic.create_command_status,
        (unsigned long)diagnostic.connection_completions, (unsigned long)diagnostic.connection_failures,
        diagnostic.connection_status, (unsigned long)diagnostic.disconnections, diagnostic.disconnect_reason,
        (unsigned long)diagnostic.gap_connect_calls, diagnostic.gap_connect_result,
        diagnostic.gap_connect_address_type, diagnostic.hid_pending, diagnostic.hid_ready,
        (unsigned long)diagnostic.pending_state_mask, (unsigned)diagnostic.pending_protocol_mask,
        (unsigned long)diagnostic.connect_heap_default_free,
        (unsigned long)diagnostic.connect_heap_default_largest,
        (unsigned long)diagnostic.connect_heap_internal_free,
        (unsigned long)diagnostic.connect_heap_internal_largest,
        (unsigned long)diagnostic.hci_connection_bytes);
#if ACAR_ESPNOW_TELEMETRY
    Serial.printf("bt_classic pending=%u exit_confirmed=%u stop_calls=%lu stop_result=%d retry_timeouts=%lu periodic_count=%lu periodic_status=%u exit_count=%lu exit_status=%u\n",
        diagnostic.classic_stop_pending, diagnostic.classic_exit_confirmed,
        (unsigned long)diagnostic.classic_stop_calls, diagnostic.classic_stop_result,
        (unsigned long)diagnostic.classic_stop_timeouts,
        (unsigned long)diagnostic.classic_periodic_completions, diagnostic.classic_periodic_status,
        (unsigned long)diagnostic.classic_exit_completions, diagnostic.classic_exit_status);
#endif
    Serial.printf("telemetry snapshots=%lu bad=%lu diagnostics=%lu diagnostic_bad=%lu poses=%lu navigation_bad=%lu captures=%lu capture_relay_dropped=%lu imu_frames=%lu imu_bad=%lu\n",
                  (unsigned long)telemetrySnapshots, (unsigned long)telemetryBadFrames,
                  (unsigned long)diagnosticFrames, (unsigned long)diagnosticBadFrames,
                  (unsigned long)navigationPoseFrames, (unsigned long)navigationBadFrames,
                  (unsigned long)navigationCaptureEvents, (unsigned long)navigationRelayDropped,
                  (unsigned long)imuFrames, (unsigned long)imuBadFrames);
    const WifiTelemetry::TransportStats transport = WifiTelemetry::GetTransportStats();
#if ACAR_ESPNOW_TELEMETRY
    Serial.printf("espnow_transport snapshots_sent=%lu snapshots_aborted=%lu packets_sent=%lu packets_failed=%lu callback_timeouts=%lu radio_init_attempts=%lu radio_init_errors=%lu radio_ready=%lu packet_pending=%lu last_error=%ld source_age_ms=%lu publisher_stack_hwm_bytes=%lu ps_mode=%lu wifi_mode=%lu channel=%lu config_errors=%lu config_result=%ld send_call_last_ms=%lu send_call_max_ms=%lu packet_callback_last_ms=%lu packet_callback_max_ms=%lu callback_consume_last_ms=%lu callback_consume_max_ms=%lu frame_duration_last_ms=%lu frame_duration_max_ms=%lu abort_stage=%lu last_fragment=%lu\n",
                  (unsigned long)transport.espnow_snapshots_sent,
                  (unsigned long)transport.espnow_snapshots_aborted,
                  (unsigned long)transport.espnow_packets_sent,
                  (unsigned long)transport.espnow_packets_failed,
                  (unsigned long)transport.espnow_callback_timeouts,
                  (unsigned long)transport.espnow_radio_init_attempts,
                  (unsigned long)transport.espnow_radio_init_errors,
                  (unsigned long)transport.espnow_radio_ready,
                  (unsigned long)transport.espnow_packet_pending,
                  (long)transport.espnow_last_error,
                  (unsigned long)transport.last_source_age_ms,
                  (unsigned long)transport.publisher_stack_hwm_bytes,
                  (unsigned long)transport.espnow_ps_mode,
                  (unsigned long)transport.espnow_wifi_mode,
                  (unsigned long)transport.espnow_channel,
                  (unsigned long)transport.espnow_config_errors,
                  (long)transport.espnow_config_result,
                  (unsigned long)transport.espnow_send_call_last_ms,
                  (unsigned long)transport.espnow_send_call_max_ms,
                  (unsigned long)transport.espnow_packet_callback_last_ms,
                  (unsigned long)transport.espnow_packet_callback_max_ms,
                  (unsigned long)transport.espnow_callback_consume_last_ms,
                  (unsigned long)transport.espnow_callback_consume_max_ms,
                  (unsigned long)transport.espnow_frame_duration_last_ms,
                  (unsigned long)transport.espnow_frame_duration_max_ms,
                  (unsigned long)transport.espnow_last_abort_stage,
                  (unsigned long)transport.espnow_last_fragment_index);
#else
    Serial.printf("wifi_transport api=%lu ws_accepts=%lu ws_rejects=%lu ws_sends=%lu ws_errors=%lu tx_timeouts=%lu rx_timeouts=%lu source_age_ms=%lu tx_errors=%lu last_tx_errno=%ld last_tx_requested_length=%lu last_tx_bytes_written=%lu nodelay_set=%lu socket_config_errors=%lu\n",
                  (unsigned long)transport.api_requests, (unsigned long)transport.ws_accepts,
                  (unsigned long)transport.ws_rejects, (unsigned long)transport.ws_sends,
                  (unsigned long)transport.ws_send_errors, (unsigned long)transport.tx_timeouts,
                  (unsigned long)transport.rx_timeouts, (unsigned long)transport.last_source_age_ms,
                  (unsigned long)transport.tx_errors, (long)transport.last_tx_errno,
                  (unsigned long)transport.last_tx_requested_length, (unsigned long)transport.last_tx_bytes_written,
                  (unsigned long)transport.nodelay_set, (unsigned long)transport.socket_config_errors);
#endif
    Serial.printf("bt_memory_recovery waiting=%u checks=%lu waits=%lu resumes=%lu free=%lu largest=%lu\n",
        diagnostic.recovery_waiting, (unsigned long)diagnostic.recovery_checks,
        (unsigned long)diagnostic.recovery_memory_waits,
        (unsigned long)diagnostic.recovery_resumes,
        (unsigned long)diagnostic.recovery_heap_free,
        (unsigned long)diagnostic.recovery_heap_largest);
  }
#endif
  delay(1);
}
