#include "manual_drive.h"

#include <math.h>
#include <string.h>

void ManualDrive_Init(ManualDrive *manual)
{
  *manual = (ManualDrive){0};
}

void ManualDrive_UsbStop(ManualDrive *manual)
{
  ManualDrive_Init(manual);
  manual->reason = AC_MANUAL_REASON_STOPPED;
}

bool ManualDrive_UsbAllowed(const ManualDrive *manual)
{
  return !manual->authorized;
}

void ManualDrive_ClaimUsb(ManualDrive *manual)
{
  manual->usb_owner = true;
}

static void Revoke(ManualDrive *manual, MotorSupervisor *motor, AcManualReason reason)
{
  manual->authorized = false;
  manual->full_power = false;
  manual->configuration = manual->normal_configuration;
  memset(manual->requested, 0, sizeof(manual->requested));
  if (motor->status != MOTOR_FAULT) { MotorSupervisor_Stop(motor); }
  manual->state = motor->status == MOTOR_FAULT ? AC_MANUAL_FAULT : AC_MANUAL_DISARMED;
  manual->reason = reason;
}

static void SetPowerMode(ManualDrive *manual, MotorSupervisor *motor, bool full_power)
{
  if (manual->full_power == full_power) { return; }
  manual->full_power = full_power;
  manual->configuration = manual->normal_configuration;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    float limit = full_power ? AC_MANUAL_HIGH_OUTPUT_LIMIT :
                               manual->normal_configuration.speed[wheel].output_limit;
    manual->configuration.speed[wheel].output_limit = limit;
    if (motor->enabled) {
      // The manual power selector changes only the cap, not gains or phases.
      // Reset accumulated PID state and apply a reduced cap immediately.
      motor->config.speed[wheel].output_limit = limit;
      motor->duty[wheel] = fminf(motor->duty[wheel], limit);
      SpeedController_Reset(&motor->controller[wheel]);
    }
  }
}

void ManualDrive_LinkFault(ManualDrive *manual, MotorSupervisor *motor)
{
  if (!manual->usb_owner && manual->authorized) {
    Revoke(manual, motor, AC_MANUAL_REASON_FRAME);
  }
}

static bool StandstillReady(const MotorSupervisor *motor, uint32_t now)
{
  return motor->tracking_standstill &&
         now - motor->standstill_since_ms >= MOTOR_STANDSTILL_MS &&
         now - motor->last_update_ms <= 50U;
}

static bool HasTarget(const ManualDrive *manual)
{
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    if (manual->requested[wheel] != 0.0f) { return true; }
  }
  return false;
}

void ManualDrive_Tick(ManualDrive *manual, MotorSupervisor *motor, uint32_t now)
{
  if (!manual->authorized) { return; }
  if (motor->status == MOTOR_FAULT) {
    Revoke(manual, motor, AC_MANUAL_REASON_FAULT);
    return;
  }
  if (now - manual->last_drive_ms >= MANUAL_LEASE_MS) {
    Revoke(manual, motor, AC_MANUAL_REASON_TIMEOUT);
    return;
  }
  if (!HasTarget(manual)) {
    manual->state = AC_MANUAL_READY;
    return;
  }
  if (!motor->enabled) {
    manual->state = AC_MANUAL_WAITING_REVERSAL;
    if (StandstillReady(motor, now) &&
        MotorSupervisor_Arm(motor, &manual->configuration, now)) {
      manual->state = AC_MANUAL_RUNNING;
      manual->reason = AC_MANUAL_REASON_NONE;
    }
  } else {
    manual->state = AC_MANUAL_RUNNING;
  }
}

bool ManualDrive_Command(ManualDrive *manual, MotorSupervisor *motor,
                         const MotorSupervisorConfig *configuration,
                         const AcManualCommand *command, uint32_t now,
                         bool calibrated)
{
  int limit = command->op == 'D' && (command->flags & AC_MANUAL_FLAG_FULL_POWER) != 0U ?
      AC_MANUAL_FULL_MAX_RPM : AC_MANUAL_NORMAL_MAX_RPM;
  if (command->left < -limit || command->left > limit ||
      command->right < -limit || command->right > limit) {
    manual->reason = command->op == 'R' ? AC_MANUAL_REASON_RECOVERY_REJECTED :
                                         AC_MANUAL_REASON_INPUT;
    return false;
  }
  if (command->op == 'H') {
    if (manual->usb_owner || motor->enabled) {
      manual->reason = AC_MANUAL_REASON_USB_OWNER;
      return false;
    }
    if (command->session == 0U || command->left != 0 || command->right != 0) {
      manual->reason = AC_MANUAL_REASON_SESSION;
      return false;
    }
    if (manual->session == command->session && manual->have_sequence &&
        !AcManual_SequenceNewer(command->seq, manual->sequence)) {
      return command->seq == manual->sequence;
    }
    manual->authorized = false;
    manual->full_power = false;
    manual->normal_configuration = *configuration;
    manual->configuration = *configuration;
    memset(manual->requested, 0, sizeof(manual->requested));
    manual->state = motor->status == MOTOR_FAULT ? AC_MANUAL_FAULT : AC_MANUAL_DISARMED;
    manual->reason = AC_MANUAL_REASON_HELLO;
    manual->session = command->session;
    manual->sequence = command->seq;
    manual->have_sequence = true;
    manual->have_input = false;
    return true;
  }
  if (manual->usb_owner) {
    manual->reason = command->op == 'R' ? AC_MANUAL_REASON_RECOVERY_REJECTED :
                                         AC_MANUAL_REASON_USB_OWNER;
    return false;
  }
  if (command->session == 0U || command->session != manual->session ||
      !manual->have_sequence) {
    manual->reason = command->op == 'R' ? AC_MANUAL_REASON_RECOVERY_REJECTED :
                                         AC_MANUAL_REASON_SESSION;
    return false;
  }
  if (!AcManual_SequenceNewer(command->seq, manual->sequence)) {
    if (command->op == 'R') {
      manual->reason = AC_MANUAL_REASON_RECOVERY_REJECTED;
      return false;
    }
    return command->seq == manual->sequence;
  }
  manual->sequence = command->seq;
  if (command->op == 'S') {
    Revoke(manual, motor, AC_MANUAL_REASON_STOPPED);
    return true;
  }
  if (command->op == 'R') {
    if (manual->authorized || motor->enabled ||
        command->flags != AC_MANUAL_RECOVERY_FLAGS ||
        command->left != 0 || command->right != 0 ||
        !MotorSupervisor_Recover(motor, now)) {
      manual->reason = AC_MANUAL_REASON_RECOVERY_REJECTED;
      return false;
    }
    manual->full_power = false;
    manual->normal_configuration = *configuration;
    manual->configuration = *configuration;
    memset(manual->requested, 0, sizeof(manual->requested));
    manual->have_input = false;
    manual->state = AC_MANUAL_DISARMED;
    manual->reason = AC_MANUAL_REASON_RECOVERED;
    return true;
  }
  if ((command->flags & AC_MANUAL_REQUIRED_FLAGS) != AC_MANUAL_REQUIRED_FLAGS ||
      (command->flags & (uint8_t)~AC_MANUAL_KNOWN_FLAGS) != 0U) {
    Revoke(manual, motor, AC_MANUAL_REASON_FLAGS);
    return false;
  }
  if (motor->status == MOTOR_FAULT) {
    Revoke(manual, motor, AC_MANUAL_REASON_FAULT);
    return false;
  }
  if (command->op == 'A') {
    if (manual->authorized || motor->enabled || command->left != 0 || command->right != 0) {
      manual->reason = AC_MANUAL_REASON_NOT_AUTHORIZED;
      return false;
    }
    if (!calibrated) {
      manual->reason = AC_MANUAL_REASON_CALIBRATION;
      return false;
    }
    if (!StandstillReady(motor, now)) {
      manual->reason = AC_MANUAL_REASON_FEEDBACK;
      return false;
    }
    manual->configuration = *configuration;
    manual->normal_configuration = *configuration;
    manual->full_power = false;
    manual->authorized = true;
    manual->last_drive_ms = now;
    manual->input = command->input;
    manual->have_input = true;
    manual->state = AC_MANUAL_READY;
    manual->reason = AC_MANUAL_REASON_AUTHORIZED;
    return true;
  }
  if (command->op != 'D' || !manual->authorized) {
    manual->reason = AC_MANUAL_REASON_NOT_AUTHORIZED;
    return false;
  }
  if (manual->have_input && command->input != manual->input &&
      !AcManual_SequenceNewer(command->input, manual->input)) {
    manual->reason = AC_MANUAL_REASON_INPUT;
    return false;
  }
  manual->input = command->input;
  manual->have_input = true;
  SetPowerMode(manual, motor, (command->flags & AC_MANUAL_FLAG_FULL_POWER) != 0U);
  float requested[4] = {command->left, command->right, command->left, command->right};
  bool reversal = false;
  bool neutral = command->left == 0 && command->right == 0;
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    int direction = requested[wheel] < 0.0f ? -1 : 1;
    reversal = reversal || (requested[wheel] != 0.0f &&
                            direction != motor->direction[wheel]);
  }
  if (motor->enabled && (neutral || reversal)) {
    MotorSupervisor_Stop(motor);
    manual->state = neutral ? AC_MANUAL_READY : AC_MANUAL_WAITING_REVERSAL;
    manual->reason = reversal ? AC_MANUAL_REASON_REVERSAL : AC_MANUAL_REASON_NONE;
  }
  memcpy(manual->requested, requested, sizeof(requested));
  if (!MotorSupervisor_Command(motor, requested, now)) {
    Revoke(manual, motor, AC_MANUAL_REASON_FAULT);
    return false;
  }
  manual->last_drive_ms = now;
  ManualDrive_Tick(manual, motor, now);
  return true;
}
