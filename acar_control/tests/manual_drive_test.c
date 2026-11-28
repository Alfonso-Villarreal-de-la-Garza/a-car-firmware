#include "../manual_drive.h"
#include "../pcb_diagnostic_guard.h"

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
  assert(AC_MANUAL_NORMAL_MAX_RPM == 80);
  assert(AC_MANUAL_FULL_MAX_RPM == 330);
  assert(AC_MANUAL_HIGH_OUTPUT_LIMIT == 1.0f);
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
  command.flags = 16;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(!AcManual_ParseCommand(frame, length, &parsed));
  command.flags = 7;
  command.left = 81;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(!AcManual_ParseCommand(frame, length, &parsed));
  command.flags = AC_MANUAL_REQUIRED_FLAGS | AC_MANUAL_FLAG_FULL_POWER;
  command.left = -AC_MANUAL_FULL_MAX_RPM;
  command.right = AC_MANUAL_FULL_MAX_RPM;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(AcManual_ParseCommand(frame, length, &parsed));
  assert(parsed.flags == 15 && parsed.left == -330 && parsed.right == 330);
  const int16_t excessive[] = {-331, 331};
  for (unsigned index = 0; index < sizeof(excessive) / sizeof(excessive[0]); ++index) {
    command.left = excessive[index];
    command.right = 0;
    length = AcManual_FormatCommand(frame, sizeof(frame), &command);
    assert(length > 0 && !AcManual_ParseCommand(frame, length, &parsed));
    command.left = 0;
    command.right = excessive[index];
    length = AcManual_FormatCommand(frame, sizeof(frame), &command);
    assert(length > 0 && !AcManual_ParseCommand(frame, length, &parsed));
  }
  command.left = AC_MANUAL_FULL_MAX_RPM;
  command.op = 'A';
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(!AcManual_ParseCommand(frame, length, &parsed));
  command.op = 'R';
  command.flags = AC_MANUAL_RECOVERY_FLAGS;
  command.left = command.right = 0;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(AcManual_ParseCommand(frame, length, &parsed));
  assert(parsed.op == 'R' && parsed.flags == 6 && parsed.left == 0 && parsed.right == 0);
  // These frames have valid CRCs: recovery grammar must reject their payload,
  // independently of the supervisor's additional authorization checks.
  for (unsigned flags = 0; flags <= AC_MANUAL_KNOWN_FLAGS; ++flags) {
    if (flags == AC_MANUAL_RECOVERY_FLAGS) { continue; }
    command.flags = (uint8_t)flags;
    length = AcManual_FormatCommand(frame, sizeof(frame), &command);
    assert(length > 0 && !AcManual_ParseCommand(frame, length, &parsed));
    assert(parsed.op == 'R' && parsed.flags == 6 && parsed.left == 0 && parsed.right == 0);
  }
  command.flags = AC_MANUAL_RECOVERY_FLAGS;
  const int16_t nonzero[] = {-AC_MANUAL_FULL_MAX_RPM, -80, -1, 1, 80, AC_MANUAL_FULL_MAX_RPM};
  for (unsigned index = 0; index < sizeof(nonzero) / sizeof(nonzero[0]); ++index) {
    command.left = nonzero[index];
    command.right = 0;
    length = AcManual_FormatCommand(frame, sizeof(frame), &command);
    assert(length > 0 && !AcManual_ParseCommand(frame, length, &parsed));
    command.left = 0;
    command.right = nonzero[index];
    length = AcManual_FormatCommand(frame, sizeof(frame), &command);
    assert(length > 0 && !AcManual_ParseCommand(frame, length, &parsed));
  }
  command.left = command.right = 0;
  command.session = command.seq = command.input = UINT32_MAX;
  length = AcManual_FormatCommand(frame, sizeof(frame), &command);
  assert(AcManual_ParseCommand(frame, length, &parsed));
  assert(parsed.session == UINT32_MAX && parsed.seq == UINT32_MAX && parsed.input == UINT32_MAX);
  status.reason = AC_MANUAL_REASON_RECOVERY_REJECTED;
  length = AcManual_FormatStatus(frame, sizeof(frame), &status);
  assert(AcManual_ParseStatus(frame, length, &received));
  status.reason = AC_MANUAL_REASON_RECOVERY_REJECTED + 1U;
  length = AcManual_FormatStatus(frame, sizeof(frame), &status);
  assert(!AcManual_ParseStatus(frame, length, &received));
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

static void full_power_modes_and_replays(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  config.speed[1].output_limit = 0.20f;
  config.speed[2].output_limit = 0.15f;
  authorize(&manual, &motor, &config);
  assert(!manual.full_power);
  AcManualCommand command = {123, 4, 1, 15, 'D', AC_MANUAL_FULL_MAX_RPM, 240};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  assert(manual.full_power && motor.enabled);
  // Exercise the same owner-aware guard used by the actual SysTick path.
  assert(!PcbDiagnostic_StopDueForOwner(motor.config.speed, motor.armed_ms, 611,
      manual.authorized, manual.full_power, manual.usb_owner));
  assert(PcbDiagnostic_StopDueForOwner(motor.config.speed, motor.armed_ms, 611,
      false, manual.full_power, false));
  assert(PcbDiagnostic_StopDueForOwner(motor.config.speed, motor.armed_ms, 611,
      manual.authorized, manual.full_power, true));
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(motor.config.speed[wheel].output_limit == AC_MANUAL_HIGH_OUTPUT_LIMIT);
    assert(manual.configuration.speed[wheel].output_limit == AC_MANUAL_HIGH_OUTPUT_LIMIT);
    assert(motor.duty[wheel] <= AC_MANUAL_HIGH_OUTPUT_LIMIT);
    assert(manual.normal_configuration.speed[wheel].output_limit == config.speed[wheel].output_limit);
  }
  motor.controller[0].integral = 0.123f;
  motor.controller[0].initialized = true;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 620, true));
  assert(manual.last_drive_ms == 610 && manual.full_power);
  assert(motor.controller[0].integral == 0.123f);  // Duplicate cannot reset PID.

  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) { motor.duty[wheel] = 0.90f; }
  command.seq = 5;
  command.input = 2;
  command.flags = 7;
  command.left = 80;
  command.right = 70;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 630, true));
  assert(!manual.full_power && motor.enabled);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(motor.config.speed[wheel].output_limit == config.speed[wheel].output_limit);
    assert(motor.duty[wheel] == config.speed[wheel].output_limit);
    assert(!motor.controller[wheel].initialized && motor.controller[wheel].integral == 0.0f);
  }
  command.flags = 15;
  command.left = AC_MANUAL_FULL_MAX_RPM;
  command.right = 240;
  command.seq = 4;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 640, true));
  assert(!manual.full_power && manual.last_drive_ms == 630);
  command.seq = 5;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 640, true));
  assert(!manual.full_power && manual.last_drive_ms == 630);  // Same seq, changed payload.
  command.seq = 6;
  command.input = 3;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 650, true));
  assert(manual.full_power);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(motor.config.speed[wheel].output_limit == AC_MANUAL_HIGH_OUTPUT_LIMIT);
    assert(motor.duty[wheel] <= AC_MANUAL_HIGH_OUTPUT_LIMIT);
    assert(!motor.controller[wheel].initialized && motor.controller[wheel].integral == 0.0f);
  }
  command.seq = 7;
  command.op = 'S';
  command.left = command.right = 0;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 660, true));
  assert(!manual.full_power && !manual.authorized && !motor.enabled);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(manual.configuration.speed[wheel].output_limit == config.speed[wheel].output_limit);
  }

  authorize(&manual, &motor, &config);
  command = (AcManualCommand){123, 4, 1, 15, 'D', 0, 0};
  const int16_t excessive[] = {331, -331, INT16_MAX, INT16_MIN};
  for (unsigned index = 0; index < sizeof(excessive) / sizeof(excessive[0]); ++index) {
    command.left = excessive[index];
    assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
    command.left = 0;
    command.right = excessive[index];
    assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
    command.right = 0;
    assert(!manual.full_power && !motor.enabled && manual.last_drive_ms == 600);
  }
  command.left = 81;
  command.flags = 7;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  command.flags = 31;
  command.left = 80;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  assert(!manual.authorized && !manual.full_power);
}

static void full_power_reversal_and_timeout(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  config.ramp_rpm_per_second = 100000.0f;
  authorize(&manual, &motor, &config);
  AcManualCommand command = {123, 4, 1, 15, 'D', AC_MANUAL_FULL_MAX_RPM, AC_MANUAL_FULL_MAX_RPM};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  sample(&motor, 620);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(motor.duty[wheel] == AC_MANUAL_HIGH_OUTPUT_LIMIT);
  }
  command.seq++;
  command.input++;
  command.left = command.right = -AC_MANUAL_FULL_MAX_RPM;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 630, true));
  assert(!motor.enabled && manual.full_power && manual.state == AC_MANUAL_WAITING_REVERSAL);
  for (uint32_t now = 640; now <= 1150; now += 10) {
    sample(&motor, now);
    if (now % 100U == 0U) {
      command.seq++;
      assert(ManualDrive_Command(&manual, &motor, &config, &command, now, true));
    }
    ManualDrive_Tick(&manual, &motor, now);
    for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
      assert(motor.duty[wheel] <= AC_MANUAL_HIGH_OUTPUT_LIMIT);
    }
  }
  assert(motor.enabled && manual.full_power);
  for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(motor.config.speed[wheel].output_limit == AC_MANUAL_HIGH_OUTPUT_LIMIT);
    assert(motor.targets[wheel] == -AC_MANUAL_FULL_MAX_RPM);
    assert(motor.duty[wheel] == AC_MANUAL_HIGH_OUTPUT_LIMIT);
  }
  ManualDrive_Tick(&manual, &motor, 1400);
  assert(!manual.authorized && !manual.full_power && !motor.enabled);
  assert(manual.reason == AC_MANUAL_REASON_TIMEOUT);
  command.op = 'H';
  command.seq++;
  command.left = command.right = 0;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 1410, true));
  assert(!manual.full_power);
  assert(manual.configuration.speed[0].output_limit == 0.25f);
}

static void full_power_reference_boundaries(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  const int16_t boundaries[] = {-330, 330};
  for (unsigned index = 0; index < sizeof(boundaries) / sizeof(boundaries[0]); ++index) {
    authorize(&manual, &motor, &config);
    AcManualCommand command = {123, 4, 1, AC_MANUAL_REQUIRED_FLAGS | AC_MANUAL_FLAG_FULL_POWER,
                               'D', boundaries[index], boundaries[index]};
    assert(ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
    assert(manual.full_power && motor.enabled);
    for (unsigned wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
      assert(motor.targets[wheel] == boundaries[index]);
      assert(motor.config.speed[wheel].output_limit == 1.0f);
    }
  }
  const int16_t normal_excessive[] = {-330, -81, 81, 330};
  for (unsigned index = 0; index < sizeof(normal_excessive) / sizeof(normal_excessive[0]); ++index) {
    authorize(&manual, &motor, &config);
    AcManualCommand command = {123, 4, 1, AC_MANUAL_REQUIRED_FLAGS,
                               'D', normal_excessive[index], 0};
    assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
    command.left = 0;
    command.right = normal_excessive[index];
    assert(!ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
    assert(!manual.full_power && !motor.enabled && manual.last_drive_ms == 600);
  }
}

static void explicit_recovery_then_fresh_arm(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  authorize(&manual, &motor, &config);
  AcManualCommand command = {123, 4, 1, 7, 'D', 80, 80};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 610, true));
  const float stopped[4] = {0};
  const bool valid[4] = {true, true, true, true};
  MotorSupervisor_Update(&motor, stopped, valid, 8, 620, 0.01f);
  ManualDrive_Tick(&manual, &motor, 620);
  assert(motor.faults == MOTOR_FAULT_DRIVER && !manual.authorized);

  // Neither B/S nor reconnecting/restarting only the ESP32 clears a fault.
  command = (AcManualCommand){123, 5, 2, 6, 'S', 0, 0};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 630, true));
  assert(motor.status == MOTOR_FAULT && motor.faults == MOTOR_FAULT_DRIVER);
  command = (AcManualCommand){456, 1, 0, 0, 'H', 0, 0};
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 640, true));
  command = (AcManualCommand){456, 2, 1, 7, 'A', 0, 0};
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 650, true));
  assert(motor.status == MOTOR_FAULT);
  command = (AcManualCommand){456, 3, 2, 6, 'R', 0, 0};
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 660, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED);

  // Once the cause has cleared, valid quiet feedback keeps accumulating while
  // faulted. Recovery requires RB released and is separate from authorization.
  for (uint32_t now = 670; now <= 1170; now += 10) { sample(&motor, now); }
  command.seq = 4;
  command.flags = 7;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1170, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED);
  command.seq = 5;
  command.flags = 14;  // FULL must not be smuggled into a recovery frame.
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1170, true));
  command.seq = 6;
  command.flags = 6;
  command.left = 1;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1170, true));
  command.seq = 7;
  command.left = 0;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 1170, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERED);
  assert(manual.state == AC_MANUAL_DISARMED && !manual.authorized && !manual.full_power);
  assert(motor.status == MOTOR_DISARMED && motor.faults == 0 && !motor.enabled);
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    assert(motor.targets[wheel] == 0 && motor.duty[wheel] == 0);
  }

  // Replaying the successful R after another fault cannot recover it again.
  MotorSupervisor_Update(&motor, stopped, valid, 2, 1180, 0.01f);
  for (uint32_t now = 1190; now <= 1690; now += 10) { sample(&motor, now); }
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1690, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED);
  assert(motor.status == MOTOR_FAULT && motor.faults == MOTOR_FAULT_DRIVER);
  command.seq = 6;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1690, true));
  command.seq = 8;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 1690, true));
  command.seq = 9;
  command.op = 'D'; command.flags = 7; command.left = command.right = 60;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1690, true));
  assert(!motor.enabled && !manual.authorized);
  command.seq = 10;
  command.op = 'A'; command.left = command.right = 0;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 1690, true));
  assert(manual.authorized && !motor.enabled);
  command.seq = 11;
  command.op = 'D'; command.left = command.right = 60;
  assert(ManualDrive_Command(&manual, &motor, &config, &command, 1700, true));
  assert(motor.enabled);
  command.seq = 12;
  command.op = 'R'; command.flags = 6; command.left = command.right = 0;
  assert(!ManualDrive_Command(&manual, &motor, &config, &command, 1700, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED && motor.enabled);
}

static void recovery_rejects_wrong_owner_and_stale_feedback(void)
{
  ManualDrive manual;
  MotorSupervisor motor;
  MotorSupervisorConfig config = configuration();
  ManualDrive_Init(&manual);
  MotorSupervisor_Init(&motor);
  settle(&motor);
  const float stopped[4] = {0};
  const bool valid[4] = {true, true, true, true};
  MotorSupervisor_Update(&motor, stopped, valid, 1, 610, 0.01f);
  for (uint32_t now = 620; now <= 1120; now += 10) { sample(&motor, now); }
  AcManualCommand hello = {123, 1, 0, 0, 'H', 0, 0};
  assert(ManualDrive_Command(&manual, &motor, &config, &hello, 1120, true));
  AcManualCommand recovery = {999, 2, 0, 6, 'R', 0, 0};
  assert(!ManualDrive_Command(&manual, &motor, &config, &recovery, 1120, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED);
  assert(manual.session == 123 && !motor.enabled);
  recovery.session = 123;
  assert(MotorSupervisor_RecoveryReady(&motor, 1120));
  assert(!ManualDrive_Command(&manual, &motor, &config, &recovery, 1171, true));
  assert(manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED);
  sample(&motor, 1180);
  ManualDrive_ClaimUsb(&manual);
  recovery.seq++;
  assert(!ManualDrive_Command(&manual, &motor, &config, &recovery, 1180, true));
  assert(manual.usb_owner && manual.reason == AC_MANUAL_REASON_RECOVERY_REJECTED);
}

int main(void)
{
  protocol();
  reversal_and_neutral();
  watchdog_ownership_and_faults();
  authorization_edges_and_wrap();
  full_power_modes_and_replays();
  full_power_reversal_and_timeout();
  full_power_reference_boundaries();
  explicit_recovery_then_fresh_arm();
  recovery_rejects_wrong_owner_and_stale_feedback();
  puts("Manual protocol, ownership, reversal and watchdog checks passed");
  return 0;
}
