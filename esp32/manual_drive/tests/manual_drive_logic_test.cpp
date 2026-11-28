#include "../ManualDriveLogic.h"
#include "../BtLinkGuard.h"
#include "../RecoveryRequest.h"
#include <assert.h>
#include <stdio.h>
#include <AcManualProtocol.h>

static void TestPathManualCommand() {
  AcManualCommand command={};command.op='P';command.session=1;command.input=1;
  command.flags=7;char wire[AC_MANUAL_FRAME_BYTES];AcManualCommand got={};
  size_t n=AcManual_FormatCommand(wire,sizeof(wire),&command);
  assert(n && AcManual_ParseCommand(wire,n,&got));
  assert(got.op=='P' && got.flags==7 && got.left==0 && got.right==0);
  for (unsigned flags=0;flags<16;++flags) {
    command.flags=flags;n=AcManual_FormatCommand(wire,sizeof(wire),&command);
    assert(AcManual_ParseCommand(wire,n,&got)==(flags==6||flags==7));
  }
  command.flags=7;command.left=1;n=AcManual_FormatCommand(wire,sizeof(wire),&command);
  assert(!AcManual_ParseCommand(wire,n,&got));command.left=0;
  command.session=0;n=AcManual_FormatCommand(wire,sizeof(wire),&command);
  assert(!AcManual_ParseCommand(wire,n,&got));command.session=1;command.input=0;
  n=AcManual_FormatCommand(wire,sizeof(wire),&command);assert(!AcManual_ParseCommand(wire,n,&got));
  command.input=1;
  const char extra_ops[]={'G','X','C','K'};
  for(char op : extra_ops){
    command.op=op;
    for(unsigned flags=0;flags<16;flags++){
      command.flags=(uint8_t)flags;n=AcManual_FormatCommand(wire,sizeof(wire),&command);
      assert(AcManual_ParseCommand(wire,n,&got)==(flags==6||flags==7));
    }
  }
}

static_assert(AC_MANUAL_NORMAL_MAX_RPM == 80, "Normal mode keeps its 80 RPM reference ceiling");
static_assert(AC_MANUAL_FULL_MAX_RPM == 330, "Y high mode must use the 100 percent reference ceiling");
static_assert(AC_MANUAL_HIGH_OUTPUT_LIMIT == 1.0f, "Y high mode permits a 100 percent PWM ceiling");

static ManualDriveInput Input(int x, int y, bool a = false, bool b = false,
                              bool rb = true, bool y_button = false) {
  return {(int16_t)x, (int16_t)y, a, b, rb, y_button};
}

static void TestMix() {
  ManualDriveTargets targets = ManualDrive_Mix(Input(56, -6));
  assert(targets.left == 0 && targets.right == 0);
  targets = ManualDrive_Mix(Input(0, -512));
  assert(targets.left == AC_MANUAL_NORMAL_MAX_RPM && targets.right == AC_MANUAL_NORMAL_MAX_RPM);
  targets = ManualDrive_Mix(Input(0, 511));
  assert(targets.left == -AC_MANUAL_NORMAL_MAX_RPM && targets.right == -AC_MANUAL_NORMAL_MAX_RPM);
  targets = ManualDrive_Mix(Input(511, 0));
  assert(targets.left == AC_MANUAL_NORMAL_MAX_RPM && targets.right == -AC_MANUAL_NORMAL_MAX_RPM);
  targets = ManualDrive_Mix(Input(-512, 0));
  assert(targets.left == -AC_MANUAL_NORMAL_MAX_RPM && targets.right == AC_MANUAL_NORMAL_MAX_RPM);
  targets = ManualDrive_Mix(Input(511, -512));
  assert(targets.left == AC_MANUAL_NORMAL_MAX_RPM && targets.right == 0);
  targets = ManualDrive_Mix(Input(0, -512), true);
  assert(targets.left == AC_MANUAL_FULL_MAX_RPM && targets.right == AC_MANUAL_FULL_MAX_RPM);
  targets = ManualDrive_Mix(Input(0, 511), true);
  assert(targets.left == -AC_MANUAL_FULL_MAX_RPM && targets.right == -AC_MANUAL_FULL_MAX_RPM);
  targets = ManualDrive_Mix(Input(511, 0), true);
  assert(targets.left == AC_MANUAL_FULL_MAX_RPM && targets.right == -AC_MANUAL_FULL_MAX_RPM);
  targets = ManualDrive_Mix(Input(-512, 0), true);
  assert(targets.left == -AC_MANUAL_FULL_MAX_RPM && targets.right == AC_MANUAL_FULL_MAX_RPM);
  targets = ManualDrive_Mix(Input(511, -512), true);
  assert(targets.left == AC_MANUAL_FULL_MAX_RPM && targets.right == 0);
  for (int x = -600; x <= 600; x += 13) {
    for (int y = -600; y <= 600; y += 17) {
      targets = ManualDrive_Mix(Input(x, y));
      assert(targets.left >= -AC_MANUAL_NORMAL_MAX_RPM && targets.left <= AC_MANUAL_NORMAL_MAX_RPM);
      assert(targets.right >= -AC_MANUAL_NORMAL_MAX_RPM && targets.right <= AC_MANUAL_NORMAL_MAX_RPM);
      targets = ManualDrive_Mix(Input(x, y), true);
      assert(targets.left >= -AC_MANUAL_FULL_MAX_RPM && targets.left <= AC_MANUAL_FULL_MAX_RPM);
      assert(targets.right >= -AC_MANUAL_FULL_MAX_RPM && targets.right <= AC_MANUAL_FULL_MAX_RPM);
    }
  }
}

static void TestPowerToggle() {
  ManualDriveIntent intent;
  // Y held through connection and authorization is never a new press.
  intent.NewInput(Input(0, 0, false, false, true, true), true);
  intent.NewInput(Input(0, 0, true, false, true, true), true);
  assert(intent.TakeArmRequest());
  intent.MarkArmSent();
  intent.ConfirmArm();
  intent.NewInput(Input(0, -512, false, false, true, true), false);
  assert(!intent.FullPower() && intent.Targets().left == AC_MANUAL_NORMAL_MAX_RPM);
  intent.NewInput(Input(0, -512), false);
  intent.NewInput(Input(0, -512, false, false, true, true), false);
  assert(intent.FullPower() && intent.Targets().left == AC_MANUAL_FULL_MAX_RPM);
  assert(intent.Targets().right == AC_MANUAL_FULL_MAX_RPM);
  for (int report = 0; report < 20; ++report) {
    intent.NewInput(Input(0, -512, false, false, true, true), false);
    assert(intent.FullPower() && intent.Targets().left == AC_MANUAL_FULL_MAX_RPM &&
           intent.Targets().right == AC_MANUAL_FULL_MAX_RPM);
  }
  intent.NewInput(Input(0, -512), false);
  intent.NewInput(Input(0, -512, false, false, true, true), false);
  assert(!intent.FullPower() && intent.Targets().left == AC_MANUAL_NORMAL_MAX_RPM);
  intent.NewInput(Input(0, -512), false);
  intent.NewInput(Input(0, -512, false, false, true, true), false);
  assert(intent.FullPower());
  intent.NewInput(Input(0, -512, false, false, false, true), false);
  assert(!intent.FullPower() && !intent.HasPermission());
  assert(intent.Targets().left == 0 && intent.TakeStopRequest());

  intent.NewInput(Input(0, 0), true);
  intent.NewInput(Input(0, 0, true), true);
  assert(intent.TakeArmRequest());
  intent.MarkArmSent();
  intent.ConfirmArm();
  intent.NewInput(Input(0, 0, false, true, true, true), false);
  assert(!intent.FullPower() && !intent.HasPermission());
  assert(intent.TakeStopRequest());  // B wins over a simultaneous Y edge.
  intent.ResetController();
  intent.NewInput(Input(0, 0, false, false, true, true), true);
  assert(!intent.FullPower());
}

static void TestIntent() {
  ManualDriveIntent intent;
  intent.NewInput(Input(0, 0, true), true);
  assert(!intent.TakeArmRequest());  // A held while connecting is not an edge.
  intent.NewInput(Input(0, 0, false), true);
  intent.NewInput(Input(0, 0, true), false);
  assert(!intent.TakeArmRequest());  // Missing guard/handshake cannot authorize.
  intent.NewInput(Input(0, 0, true), true);
  assert(!intent.TakeArmRequest());  // Recovery never replays the old A press.
  intent.NewInput(Input(0, 0, false), true);
  intent.NewInput(Input(0, -512, true), true);
  assert(intent.TakeArmRequest() && !intent.TakeArmRequest());
  assert(intent.ArmPending() && !intent.HasPermission());
  intent.NewInput(Input(0, -512, false), true);
  assert(intent.Targets().left == 0);  // Still waiting for STM acknowledgement.
  intent.MarkArmSent();
  intent.ConfirmArm();
  assert(intent.HasPermission());
  assert(intent.Targets().left == AC_MANUAL_NORMAL_MAX_RPM && intent.Targets().right == AC_MANUAL_NORMAL_MAX_RPM);
  intent.NewInput(Input(0, -512, false, false, false), true);
  assert(!intent.HasPermission() && intent.Targets().left == 0);
  assert(intent.TakeStopRequest() && !intent.TakeStopRequest());
  intent.NewInput(Input(0, 0, true), true);
  assert(intent.TakeArmRequest());
  intent.MarkArmSent();
  intent.ConfirmArm();
  intent.NewInput(Input(0, 0, false, true), true);
  assert(!intent.HasPermission() && intent.TakeStopRequest());
  intent.NewInput(Input(0, 0, true, true), true);
  assert(!intent.TakeArmRequest());  // B wins even when A rises.
}

static void TestFullPowerStopSequencing() {
  const bool stop_with_b[] = {false, true};
  for (bool b : stop_with_b) {
    ManualDriveIntent intent;
    intent.NewInput(Input(0, -512), true);
    intent.NewInput(Input(0, -512, true), true);
    assert(intent.TakeArmRequest());
    intent.MarkArmSent();
    intent.ConfirmArm();
    intent.NewInput(Input(0, -512, false, false, true, true), false);
    assert(intent.FullPower() && intent.Targets().left == 330 && intent.Targets().right == 330);
    intent.NewInput(Input(0, -512, true, false, true, true), false);
    intent.NewInput(Input(0, -512, true, b, b, true), false);
    assert(!intent.HasPermission() && !intent.FullPower());
    assert(intent.Targets().left == 0 && intent.Targets().right == 0);
    assert(intent.TakeStopRequest());
    intent.NewInput(Input(0, -512, true, false, true, true), true);
    assert(!intent.TakeArmRequest() && !intent.HasPermission());  // Held A cannot rearm.
    intent.NewInput(Input(0, -512), true);
    intent.NewInput(Input(0, -512, true), true);
    assert(intent.TakeArmRequest());
    intent.MarkArmSent();
    intent.ConfirmArm();
    assert(!intent.FullPower() && intent.Targets().left == 80 && intent.Targets().right == 80);
  }
}

static void TestArmWithDeflectedStick() {
  const ManualDriveInput positions[] = {
      Input(0, -512), Input(0, 511), Input(511, 0),
      Input(-512, 0), Input(511, -512), Input(-512, 511)};
  for (ManualDriveInput input : positions) {
    ManualDriveIntent intent;
    input.rb = false;
    intent.NewInput(input, true);
    input.a = true;
    intent.NewInput(input, true);
    assert(!intent.TakeArmRequest());  // A without RB cannot enable motion.
    input.rb = true;
    intent.NewInput(input, true);
    assert(!intent.TakeArmRequest());  // Holding A while pressing RB is no new A edge.
    input.a = false;
    intent.NewInput(input, true);
    input.a = true;
    intent.NewInput(input, true);
    assert(intent.TakeArmRequest() && intent.ArmPending());
    assert(intent.Targets().left == 0 && intent.Targets().right == 0);
    intent.MarkArmSent();
    intent.ConfirmArm();
    const ManualDriveTargets expected = ManualDrive_Mix(input);
    assert(intent.Targets().left == expected.left && intent.Targets().right == expected.right);
    input.a = false;
    intent.NewInput(input, true);
    assert(intent.HasPermission() && intent.Targets().left == expected.left &&
           intent.Targets().right == expected.right);  // A need not remain held.
    input.rb = false;
    intent.NewInput(input, true);
    assert(!intent.HasPermission() && intent.TakeStopRequest());
    assert(intent.Targets().left == 0 && intent.Targets().right == 0);
    input.rb = true;
    intent.NewInput(input, true);
    assert(!intent.TakeArmRequest() && !intent.HasPermission());
    input.a = true;
    input.b = true;
    intent.NewInput(input, true);
    assert(!intent.TakeArmRequest() && !intent.HasPermission());  // B wins.
    intent.ResetController();
    input.b = false;
    intent.NewInput(input, true);
    assert(!intent.TakeArmRequest());  // Reconnect with A held cannot enable motion.
  }

  const bool stop_modes[] = {false, true};
  for (bool stop_with_b : stop_modes) {
    ManualDriveIntent pending;
    pending.NewInput(Input(511, -512), true);
    pending.NewInput(Input(511, -512, true), true);
    assert(pending.TakeArmRequest());
    pending.MarkArmSent();
    pending.NewInput(Input(511, -512, true, stop_with_b, stop_with_b), true);
    assert(pending.TakeStopRequest());
    pending.ConfirmArm();
    assert(!pending.HasPermission() && pending.Targets().left == 0);
    pending.NewInput(Input(511, -512, true), true);
    assert(!pending.TakeArmRequest());  // Held A cannot rearm after either stop.
    pending.NewInput(Input(511, -512), true);
    pending.NewInput(Input(511, -512, true), true);
    assert(pending.TakeArmRequest());
  }
}

static void TestCancellation() {
  ManualDriveIntent intent;
  intent.NewInput(Input(0, 0), true);
  intent.NewInput(Input(0, 0, true), true);
  assert(intent.TakeArmRequest());
  intent.MarkArmSent();
  intent.Cancel();  // Link loss while the remote A may already be accepted.
  intent.NewInput(Input(0, 0, false), true);
  intent.NewInput(Input(0, 0, true), true);
  assert(!intent.TakeArmRequest());  // STOP stays latched across intervening input.
  assert(intent.TakeStopRequest());
  intent.ConfirmArm();  // A late READY reply cannot resurrect permission.
  assert(!intent.HasPermission());
  intent.NewInput(Input(0, 0, true), true);
  assert(!intent.TakeArmRequest());
  intent.NewInput(Input(0, 0, false), true);
  intent.NewInput(Input(0, 0, true), true);
  assert(intent.TakeArmRequest());
  intent.MarkArmSent();
  intent.ConfirmArm();
  intent.ResetController();
  assert(!intent.HasInput() && !intent.HasPermission() && intent.TakeStopRequest());
  intent.NewInput(Input(0, 0, true), true);
  assert(!intent.TakeArmRequest());
  intent.Cancel();
  assert(!intent.TakeStopRequest());  // Idle STOP frames are not generated repeatedly.
}

static void TestBleGuardRules() {
  assert(BtLinkGuard::ParametersAcceptable(0, 12, 0, 50));
  assert(BtLinkGuard::ParametersAcceptable(0, 24, 0, 10));
  assert(!BtLinkGuard::ParametersAcceptable(1, 24, 0, 50));
  assert(!BtLinkGuard::ParametersAcceptable(0, 11, 0, 50));
  assert(!BtLinkGuard::ParametersAcceptable(0, 25, 0, 50));
  assert(!BtLinkGuard::ParametersAcceptable(0, 24, 1, 50));
  assert(!BtLinkGuard::ParametersAcceptable(0, 24, 0, 51));
  assert(!BtLinkGuard::ParametersAcceptable(0, 24, 0, 0));
  assert(BtLinkGuard::LoopFresh(200, 0));
  assert(!BtLinkGuard::LoopFresh(201, 0));
  assert(BtLinkGuard::LoopFresh(50, UINT32_MAX - 49));  // Wrap-safe 100 ms.
}

static void TestRecoveryGesture() {
  ManualDriveIntent intent;
  intent.NewInput(Input(0, 0, false, true, false), false);
  intent.TickRecovery(0, true);
  intent.TickRecovery(2000, true);
  assert(!intent.TakeRecoveryRequest());  // B held at connection is not consent.
  intent.NewInput(Input(0, 0, false, false, false), false);
  intent.NewInput(Input(0, 0, false, true, false), false);
  intent.TickRecovery(2100, true);
  intent.TickRecovery(3099, true);
  assert(!intent.TakeRecoveryRequest());
  intent.TickRecovery(3100, true);
  assert(intent.TakeRecoveryRequest() && !intent.TakeRecoveryRequest());
  intent.TickRecovery(6000, true);
  assert(!intent.TakeRecoveryRequest());  // One request per deliberate hold.
  assert(!intent.HasPermission() && intent.Targets().left == 0);
  intent.NewInput(Input(0, 0, false, false, false), false);
  intent.NewInput(Input(100, 0, false, true, false), false);
  intent.TickRecovery(7000, true);
  intent.TickRecovery(9000, true);
  assert(!intent.TakeRecoveryRequest());  // Joystick must be neutral.
  intent.NewInput(Input(0, 0, false, true, true), false);
  intent.TickRecovery(10000, true);
  intent.TickRecovery(12000, true);
  assert(!intent.TakeRecoveryRequest());  // RB must be released.
  intent.NewInput(Input(0, 0, false, false, false), false);
  intent.NewInput(Input(0, 0, false, true, false), false);
  intent.TickRecovery(13000, true);
  intent.Cancel();  // A lost link invalidates a partially held gesture.
  intent.TickRecovery(15000, true);
  intent.TickRecovery(17000, true);
  assert(!intent.TakeRecoveryRequest());
  intent.NewInput(Input(0, 0, false, false, false), false);
  intent.NewInput(Input(0, 0, false, true, false), false);
  intent.TickRecovery(UINT32_MAX - 499U, true);
  intent.TickRecovery(500U, true);
  assert(intent.TakeRecoveryRequest());  // Wrap-safe one-second hold.
  intent.ResetController();
  assert(!intent.TakeRecoveryRequest() && !intent.HasPermission());

  intent.NewInput(Input(0, 0, false, false, false), false);
  intent.NewInput(Input(0, 0, false, true, false), false);
  intent.TickRecovery(20000, true);
  intent.StopMotion();
  intent.TickRecovery(20500, true);
  intent.StopMotion();  // Repeated FAULT status must not restart a safe B hold.
  intent.TickRecovery(21000, true);
  assert(intent.TakeRecoveryRequest());
  intent.NewInput(Input(0, 0, false, false, false), false);
  intent.NewInput(Input(0, 0, false, true, false), false);
  intent.TickRecovery(22000, true);
  intent.TickRecovery(22500, false);
  intent.TickRecovery(23000, true);
  intent.TickRecovery(23999, true);
  assert(!intent.TakeRecoveryRequest());
  intent.TickRecovery(24000, true);
  // Releasing B before dispatch cancels an unsent request.
  intent.NewInput(Input(0, 0, false, false, false), false);
  assert(!intent.TakeRecoveryRequest());
  intent.NewInput(Input(0, 0, true, true, false), false);
  intent.TickRecovery(25000, true);
  intent.TickRecovery(27000, true);
  assert(!intent.TakeRecoveryRequest());  // A+B cannot recover or arm.
  intent.NewInput(Input(0, 0, false, true, false, true), false);
  intent.TickRecovery(28000, true);
  intent.TickRecovery(30000, true);
  assert(!intent.TakeRecoveryRequest());  // Y+B cannot recover either.
}

static void TestRecoveryAcknowledgement() {
  RecoveryRequest request;
  AcManualStatus status = {};
  status.ackseq = 10;
  status.state = AC_MANUAL_DISARMED;
  status.valid = 15;
  status.reason = AC_MANUAL_REASON_RECOVERED;
  request.Begin(10, 0);
  assert(request.Observe(status, 0) == RecoveryRequest::ACCEPTED);
  assert(!request.Pending() && request.Observe(status, 0) == RecoveryRequest::NONE);
  request.Begin(10, 0);
  status.ackseq = 11;  // A later HELLO or USB reset cannot prove R was accepted.
  assert(request.Observe(status, 0) == RecoveryRequest::UNCONFIRMED);
  request.Begin(10, 0);
  status.ackseq = 9;
  assert(request.Observe(status, 0) == RecoveryRequest::NONE && request.Pending());
  status.ackseq = 10;
  status.reason = AC_MANUAL_REASON_HELLO;
  assert(request.Observe(status, 0) == RecoveryRequest::UNCONFIRMED);
  request.Begin(10, 0);
  status.reason = AC_MANUAL_REASON_RECOVERY_REJECTED;
  status.state = AC_MANUAL_FAULT;
  assert(request.Observe(status, 0) == RecoveryRequest::REJECTED);
  request.Begin(10, 0);
  status.reason = AC_MANUAL_REASON_RECOVERED;
  assert(request.Observe(status, 0) == RecoveryRequest::UNCONFIRMED);
  request.Begin(10, 0);
  status.state = AC_MANUAL_DISARMED;
  status.reason = AC_MANUAL_REASON_RECOVERED;
  assert(request.Observe(status, 300) == RecoveryRequest::TIMED_OUT);
  assert(!request.Pending());  // A late exact ACK cannot confirm recovery.
  request.Begin(10, 100);
  assert(request.Expire(399) == RecoveryRequest::NONE && request.Pending());
  assert(request.Expire(400) == RecoveryRequest::TIMED_OUT && !request.Pending());
  request.Begin(10, UINT32_MAX - 99U);
  assert(request.Expire(200) == RecoveryRequest::TIMED_OUT);
  request.Begin(10, 0);
  request.Cancel();
  assert(request.Observe(status, 0) == RecoveryRequest::NONE);
}

int main() {
  TestPathManualCommand();
  TestMix();
  TestIntent();
  TestFullPowerStopSequencing();
  TestArmWithDeflectedStick();
  TestCancellation();
  TestPowerToggle();
  TestBleGuardRules();
  TestRecoveryGesture();
  TestRecoveryAcknowledgement();
  puts("manual drive logic tests passed");
  return 0;
}
