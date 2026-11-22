#ifndef MANUAL_DRIVE_H
#define MANUAL_DRIVE_H

#include "motor_supervisor.h"
#include "../shared/AcManualProtocol/src/AcManualProtocol.h"

#define MANUAL_LEASE_MS 300U

typedef struct {
  uint32_t session, sequence, input, last_drive_ms;
  bool have_sequence, have_input, authorized, usb_owner, full_power;
  AcManualState state;
  AcManualReason reason;
  float requested[MOTOR_COUNT];
  MotorSupervisorConfig normal_configuration;
  MotorSupervisorConfig configuration;
} ManualDrive;

void ManualDrive_Init(ManualDrive *manual);
void ManualDrive_UsbStop(ManualDrive *manual);
bool ManualDrive_UsbAllowed(const ManualDrive *manual);
void ManualDrive_ClaimUsb(ManualDrive *manual);
bool ManualDrive_Command(ManualDrive *manual, MotorSupervisor *motor,
                         const MotorSupervisorConfig *configuration,
                         const AcManualCommand *command, uint32_t now,
                         bool calibrated);
void ManualDrive_Tick(ManualDrive *manual, MotorSupervisor *motor, uint32_t now);
void ManualDrive_LinkFault(ManualDrive *manual, MotorSupervisor *motor);

#endif
