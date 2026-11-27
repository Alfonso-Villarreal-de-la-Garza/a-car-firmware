#ifndef ACAR_MANUAL_DRIVE_LOGIC_H
#define ACAR_MANUAL_DRIVE_LOGIC_H

#include <stdint.h>
#include <AcManualProtocol.h>

struct ManualDriveInput {
  int16_t x;
  int16_t y;
  bool a;
  bool b;
  bool rb;
  bool y_button;
};

struct ManualDriveTargets {
  int16_t left;
  int16_t right;
};

static inline int ManualDrive_Abs(int value) { return value < 0 ? -value : value; }

static inline bool ManualDrive_Centered(const ManualDriveInput &input) {
  return ManualDrive_Abs(input.x) <= 80 && ManualDrive_Abs(input.y) <= 80;
}

static inline int ManualDrive_Axis(int value) {
  if (value < -512) { value = -512; }
  if (value > 511) { value = 511; }
  int magnitude = ManualDrive_Abs(value);
  if (magnitude <= 80) { return 0; }
  int scaled = (magnitude - 80) * 512 / (value < 0 ? 432 : 431);
  return value < 0 ? -scaled : scaled;
}

static inline ManualDriveTargets ManualDrive_Mix(const ManualDriveInput &input,
                                                 bool full_power = false) {
  int forward = -ManualDrive_Axis(input.y);
  int turn = ManualDrive_Axis(input.x);
  int left = forward + turn;
  int right = forward - turn;
  int scale = 512;
  if (ManualDrive_Abs(left) > scale) { scale = ManualDrive_Abs(left); }
  if (ManualDrive_Abs(right) > scale) { scale = ManualDrive_Abs(right); }
  int maximum_rpm = full_power ? AC_MANUAL_FULL_MAX_RPM : AC_MANUAL_NORMAL_MAX_RPM;
  return {
      (int16_t)(left * maximum_rpm / scale),
      (int16_t)(right * maximum_rpm / scale)};
}

// Gesture and permission state are independent of the Bluetooth/UART drivers.
class ManualDriveIntent {
 public:
  enum Permission { DISARMED, REQUESTED, AUTHORIZED };

  void ResetController() {
    Cancel();
    input_ = {};
    have_input_ = false;
    a_released_ = false;
    last_a_ = false;
    y_released_ = false;
    last_y_ = false;
    b_released_ = false;
  }

  void NewInput(const ManualDriveInput &input, bool may_request_arm) {
    bool rising_a = have_input_ && a_released_ && input.a && !last_a_;
    bool rising_y = have_input_ && y_released_ && input.y_button && !last_y_;
    have_input_ = true;
    input_ = input;
    if (!input.a) { a_released_ = true; }
    last_a_ = input.a;
    if (!input.y_button) { y_released_ = true; }
    last_y_ = input.y_button;
    if (!input.b) {
      b_released_ = true;
      recovery_tracking_ = false;
      recovery_sent_ = false;
      recovery_request_ = false;
    }
    if (input.b || !input.rb) {
      StopMotion();
      return;
    }
    if (rising_y && HasPermission()) { full_power_ = !full_power_; }
    // A is a deliberate enable edge; RB alone must stay held while driving.
    // A deflected stick is allowed and takes effect after the STM32 ACK.
    if (rising_a && may_request_arm && !stop_request_ && !remote_activity_ &&
        permission_ == DISARMED) {
      permission_ = REQUESTED;
      arm_request_ = true;
    }
  }

  void Cancel() {
    StopMotion();
    // A broken link invalidates a held recovery gesture as well as motion.
    b_released_ = false;
    recovery_tracking_ = false;
    recovery_sent_ = false;
    recovery_request_ = false;
  }

  void StopMotion() {
    if (remote_activity_) { stop_request_ = true; }
    permission_ = DISARMED;
    arm_request_ = false;
    full_power_ = false;
  }

  void TickRecovery(uint32_t now, bool may_request_recovery) {
    bool eligible = may_request_recovery && have_input_ && b_released_ &&
        input_.b && !input_.rb && !input_.a && !input_.y_button &&
        ManualDrive_Centered(input_) && permission_ == DISARMED &&
        !remote_activity_ && !stop_request_;
    if (!eligible) {
      recovery_tracking_ = false;
      recovery_request_ = false;
      return;
    }
    if (recovery_sent_) { return; }
    if (!recovery_tracking_) {
      recovery_tracking_ = true;
      recovery_since_ms_ = now;
    } else if (now - recovery_since_ms_ >= 1000U) {
      recovery_request_ = true;
      recovery_sent_ = true;
    }
  }

  bool TakeRecoveryRequest() {
    bool requested = recovery_request_;
    recovery_request_ = false;
    return requested;
  }

  bool TakeArmRequest() {
    bool requested = arm_request_;
    arm_request_ = false;
    return requested;
  }

  void MarkArmSent() {
    if (permission_ == REQUESTED) { remote_activity_ = true; }
  }

  void ConfirmArm() {
    if (permission_ == REQUESTED && remote_activity_) { permission_ = AUTHORIZED; }
  }

  bool TakeStopRequest() {
    bool requested = stop_request_;
    if (requested) {
      stop_request_ = false;
      remote_activity_ = false;
      permission_ = DISARMED;
      arm_request_ = false;
    }
    return requested;
  }

  bool HasInput() const { return have_input_; }
  bool HasPermission() const { return permission_ == AUTHORIZED; }
  bool ArmPending() const { return permission_ == REQUESTED; }
  bool RemoteActivity() const { return remote_activity_; }
  bool FullPower() const { return full_power_; }
  Permission State() const { return permission_; }
  const ManualDriveInput &Input() const { return input_; }
  ManualDriveTargets Targets() const {
    if (!HasPermission() || !input_.rb || input_.b) { return {0, 0}; }
    return ManualDrive_Mix(input_, full_power_);
  }

 private:
  ManualDriveInput input_ = {};
  Permission permission_ = DISARMED;
  bool have_input_ = false;
  bool a_released_ = false;
  bool last_a_ = false;
  bool y_released_ = false;
  bool last_y_ = false;
  bool full_power_ = false;
  bool arm_request_ = false;
  bool remote_activity_ = false;
  bool stop_request_ = false;
  bool b_released_ = false;
  bool recovery_tracking_ = false;
  bool recovery_sent_ = false;
  bool recovery_request_ = false;
  uint32_t recovery_since_ms_ = 0;
};

#endif
