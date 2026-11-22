#include "../manual_drive.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static MotorSupervisorConfig configuration(void)
{
  MotorSupervisorConfig config = {.ramp_rpm_per_second = 200.0f};
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    config.speed[wheel] = (SpeedControllerConfig){
      .kp = 0.001f, .feedforward_gain = 0.003f,
      .output_limit = 0.25f, .derivative_filter_seconds = 0.03f
    };
    config.forward_phase[wheel] = wheel == 0U || wheel == 2U;
  }
  return config;
}

static void sample(MotorSupervisor *motor, uint32_t now)
{
  const float rpm[4] = {0, 0, 0, 0};
  const bool valid[4] = {true, true, true, true};
  MotorSupervisor_Update(motor, rpm, valid, 0, now, 0.01f);
}

static void settle(MotorSupervisor *motor)
{
  for (uint32_t now = 10; now <= 600; now += 10) { sample(motor, now); }
}

static void protocol(void)
{
  assert(AcManual_Crc16("123456789", 9) == 0x29b1U);
  assert(AcManual_SequenceNewer(0, UINT32_MAX));
  assert(!AcManual_SequenceNewer(42, 42));
  assert(!AcManual_SequenceNewer(0x80000000U, 0));
  char frame[AC_MANUAL_FRAME_BYTES];
  AcManualCommand command = {123, UINT32_MAX, 0, 7, 'D', -80, 80};
  size_t length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(length > 0 && frame[length - 1] == '\n');
  AcManualCommand parsed;
  assert(AcManual_ParseCommand(frame, length, &parsed));
  assert(parsed.left == -80 && parsed.right == 80 && parsed.seq == UINT32_MAX);
  assert(!AcManual_ParseCommand(frame, length - 2, &parsed));
  frame[5] ^= 1;
  assert(!AcManual_ParseCommand(frame, length, &parsed));
  assert(AcManual_FormatCommand(frame, 8, &command) == 0);
  AcManualStatus status = {123, UINT32_MAX, AC_MANUAL_READY, 0, 15, 2, UINT32_MAX};
  length = AcManual_FormatStatus(frame, sizeof(frame), &status);
  AcManualStatus received;
  assert(AcManual_ParseStatus(frame, length, &received));
  assert(received.uptime == UINT32_MAX && received.state == AC_MANUAL_READY);
  command.flags = 8;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(!AcManual_ParseCommand(frame, length, &parsed));
  command.flags = 7;
  command.left = 81;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(!AcManual_ParseCommand(frame, length, &parsed));
}

static void authorize(ManualDrive *manual, MotorSupervisor *motor,
                      const MotorSupervisorConfig *config)
{
  ManualDrive_Init(manual);
  MotorSupervisor_Init(motor);
  settle(motor);
  AcManualCommand command = {123, 1, 0, 0, 'H', 0, 0};
  assert(ManualDrive_Command(manual, motor, config, &command, 600, true));
  command.seq = 2;
  command.flags = 7;
  command.op = 'A';
  assert(!ManualDrive_Command(manual, motor, config, &command, 600, false));
  assert(!manual->authorized && !motor->enabled);
  command.seq = 3;
  assert(ManualDrive_Command(manual, motor, config, &command, 600, true));
  assert(manual->state == AC_MANUAL_READY && !motor->enabled);
}

static void reversal_and_neutral(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  authorize(&manual, &motor, &config);
  AcManualCommand command = {123, 4, 1, 7, 'D', 60, 40};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  assert(motor.enabled && motor.targets[0] == 60 && motor.targets[2] == 60);
  assert(motor.targets[1] == 40 && motor.targets[3] == 40);
  assert(motor.phase[0] && !motor.phase[1] && motor.phase[2] && !motor.phase[3]);
  sample(&motor, 620);
  command.seq++;
  command.left = -60;
  command.right = -40;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 630, true));
  assert(!motor.enabled && manual.state == AC_MANUAL_WAITING_REVERSAL);
  for (uint32_t now = 640; now <= 1150; now += 10) {
    sample(&motor, now);
    if (now % 100U == 0U) {
      command.seq++;
      assert(ManualDrive_Command(&manual, &motor, &config, &command, now, true));
    }
    ManualDrive_Tick(&manual, &motor, now);
    if (now < 1140) { assert(!motor.enabled); }
  }
  assert(motor.enabled && !motor.phase[0] && motor.phase[1]);
  command.seq++;
  command.left = 0;
  command.right = 0;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 1160, true));
  assert(!motor.enabled && manual.authorized);
  for (uint32_t now = 1170; now <= 1750; now += 10) {
    sample(&motor, now);
    if (now % 100U == 0U) {
      command.seq++;
      assert(ManualDrive_Command(&manual, &motor, &config, &command, now, true));
    }
    ManualDrive_Tick(&manual, &motor, now);
  }
  assert(motor.tracking_standstill && motor.standstill_since_ms == 1170);
}

static void watchdog_ownership_and_faults(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  authorize(&manual, &motor, &config);
  AcManualCommand command = {123, 4, 0, 7, 'D', 50, 50};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 800, true));
  assert(manual.last_drive_ms == 610);
  ManualDrive_Tick(&manual, &motor, 910);
  assert(!motor.enabled && !manual.authorized && manual.reason == AC_MANUAL_REASON_TIMEOUT);
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 920, true));
  assert(!manual.authorized && !motor.enabled);
  ManualDrive_UsbStop(&manual);
  command.seq++;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 930, true));
  ManualDrive_ClaimUsb(&manual);
  motor.enabled = true;
  command.op = 'S';
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 940, true));
  assert(motor.enabled && manual.usb_owner);
  command.op = 'H';
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 950, true));
  assert(motor.enabled);

  authorize(&manual, &motor, &config);
  motor.faults = MOTOR_FAULT_DRIVER;
  motor.status = MOTOR_FAULT;
  ManualDrive_Tick(&manual, &motor, 610);
  assert(!manual.authorized && motor.faults == MOTOR_FAULT_DRIVER);
  command = (AcManualCommand){123, 4, 0, 7, 'A', 0, 0};
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 620, true));
  assert(motor.status == MOTOR_FAULT);

  authorize(&manual, &motor, &config);
  command = (AcManualCommand){123, 4, 0, 6, 'D', 50, 50};
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  assert(!manual.authorized && !motor.enabled);
}

static void authorization_edges_and_wrap(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  ManualDrive_Init(&manual);
  MotorSupervisor_Init(&motor);
  settle(&motor);
  AcManualCommand command = {123, 1, 0, 7, 'A', 0, 0};
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 600, true));
  command.op = 'H';
  command.seq = UINT32_MAX;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 600, true));
  command.op = 'A';
  command.seq = 0;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 600, true));
  assert(manual.authorized && !motor.enabled && manual.sequence == 0);
  command.op = 'D';
  command.seq = 1;
  command.left = 81;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  assert(manual.last_drive_ms == 600 && !motor.enabled);
  command.left = 80;
  command.right = -80;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 620, true));
  assert(motor.enabled);
  command.session = 456;
  command.op = 'S';
  command.seq = 2;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 630, true));
  assert(motor.enabled && manual.authorized);
  command.session = 123;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 640, true));
  assert(!motor.enabled && !manual.authorized);
}

int main(void)
{
  protocol();
  reversal_and_neutral();
  watchdog_ownership_and_faults();
  authorization_edges_and_wrap();
  puts("Manual protocol, ownership, reversal and watchdog checks passed");
  return 0;
}
