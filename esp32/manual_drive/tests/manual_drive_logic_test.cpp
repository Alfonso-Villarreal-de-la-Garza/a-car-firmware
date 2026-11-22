#include "../ManualDriveLogic.h"
#include "../BtLinkGuard.h"
#include <assert.h>
#include <stdio.h>

static ManualDriveInput Input(int x, int y, bool a = false, bool b = false,
                              bool rb = true, bool y_button = false) {
  return {(int16_t)x, (int16_t)y, a, b, rb, y_button};
}

static void TestMix() {
  ManualDriveTargets targets = ManualDrive_Mix(Input(56, -6));
  assert(targets.left == 0 && targets.right == 0);
  targets = ManualDrive_Mix(Input(0, -512));
  assert(targets.left == 80 && targets.right == 80);
  targets = ManualDrive_Mix(Input(0, 511));
  assert(targets.left == -80 && targets.right == -80);
  targets = ManualDrive_Mix(Input(511, 0));
  assert(targets.left == 80 && targets.right == -80);
  targets = ManualDrive_Mix(Input(-512, 0));
  assert(targets.left == -80 && targets.right == 80);
  targets = ManualDrive_Mix(Input(511, -512));
  assert(targets.left == 80 && targets.right == 0);
  for (int x = -600; x <= 600; x += 13) {
    for (int y = -600; y <= 600; y += 17) {
      targets = ManualDrive_Mix(Input(x, y));
      assert(targets.left >= -80 && targets.left <= 80);
      assert(targets.right >= -80 && targets.right <= 80);
      targets = ManualDrive_Mix(Input(x, y), true);
      assert(targets.left >= -330 && targets.left <= 330);
      assert(targets.right >= -330 && targets.right <= 330);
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
  assert(!intent.FullPower() && intent.Targets().left == 80);
  intent.NewInput(Input(0, -512), false);
  intent.NewInput(Input(0, -512, false, false, true, true), false);
  assert(intent.FullPower() && intent.Targets().left == 330);
  assert(intent.Targets().right == 330);
  for (int report = 0; report < 20; ++report) {
    intent.NewInput(Input(0, -512, false, false, true, true), false);
    assert(intent.FullPower());
  }
  intent.NewInput(Input(0, -512), false);
  intent.NewInput(Input(0, -512, false, false, true, true), false);
  assert(!intent.FullPower() && intent.Targets().left == 80);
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
  assert(!intent.TakeArmRequest());  // Arming requires a centered joystick.
  intent.NewInput(Input(0, 0, false), true);
  intent.NewInput(Input(0, 0, true), true);
  assert(intent.TakeArmRequest() && !intent.TakeArmRequest());
  assert(intent.ArmPending() && !intent.HasPermission());
  intent.NewInput(Input(0, -512, false), true);
  assert(intent.Targets().left == 0);  // Still waiting for STM acknowledgement.
  intent.MarkArmSent();
  intent.ConfirmArm();
  assert(intent.HasPermission());
  assert(intent.Targets().left == 80 && intent.Targets().right == 80);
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

int main() {
  TestMix();
  TestIntent();
  TestCancellation();
  TestPowerToggle();
  TestBleGuardRules();
  puts("manual drive logic tests passed");
  return 0;
}
