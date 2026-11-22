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

static inline ManualDriveTargets ManualDrive_Mix(const ManualDriveInput &input) {
  int forward = -ManualDrive_Axis(input.y);
  int turn = ManualDrive_Axis(input.x);
  int left = forward + turn;
  int right = forward - turn;
  int scale = 512;
  if (ManualDrive_Abs(left) > scale) { scale = ManualDrive_Abs(left); }
  if (ManualDrive_Abs(right) > scale) { scale = ManualDrive_Abs(right); }
  return {
      (int16_t)(left * AC_MANUAL_MAX_RPM / scale),
      (int16_t)(right * AC_MANUAL_MAX_RPM / scale)};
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
  }

  void NewInput(const ManualDriveInput &input, bool may_request_arm) {
    bool rising_a = have_input_ && a_released_ && input.a && !last_a_;
    have_input_ = true;
    input_ = input;
    if (!input.a) { a_released_ = true; }
    last_a_ = input.a;
    if (input.b || !input.rb) {
      Cancel();
      return;
    }
    if (rising_a && may_request_arm && !stop_request_ && !remote_activity_ &&
        ManualDrive_Centered(input) &&
        permission_ == DISARMED) {
      permission_ = REQUESTED;
      arm_request_ = true;
    }
  }

  void Cancel() {
    if (remote_activity_) { stop_request_ = true; }
    permission_ = DISARMED;
    arm_request_ = false;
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
  Permission State() const { return permission_; }
  const ManualDriveInput &Input() const { return input_; }
  ManualDriveTargets Targets() const {
    if (!HasPermission() || !input_.rb || input_.b) { return {0, 0}; }
    return ManualDrive_Mix(input_);
  }

 private:
  ManualDriveInput input_ = {};
  Permission permission_ = DISARMED;
  bool have_input_ = false;
  bool a_released_ = false;
  bool last_a_ = false;
  bool arm_request_ = false;
  bool remote_activity_ = false;
  bool stop_request_ = false;
};

#endif
