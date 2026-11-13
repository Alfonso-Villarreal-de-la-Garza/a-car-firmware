#ifndef MOTOR_SUPERVISOR_H
#define MOTOR_SUPERVISOR_H

#include "speed_controller.h"

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_COUNT 4U
#define MOTOR_COMMAND_TIMEOUT_MS 500U
#define MOTOR_STANDSTILL_MS 500U
#define MOTOR_WAKE_MS 2U
#define MOTOR_MAX_TARGET_RPM 330.0f
#define MOTOR_MAX_SAMPLE_SECONDS 0.05f

typedef enum
{
  MOTOR_DISARMED = 0,
  MOTOR_WAKING,
  MOTOR_ACTIVE,
  MOTOR_FAULT
} MotorSupervisorStatus;

enum
{
  MOTOR_FAULT_COMMAND = 1U << 0,
  MOTOR_FAULT_FEEDBACK = 1U << 1,
  MOTOR_FAULT_DRIVER = 1U << 2,
  MOTOR_FAULT_TIMEOUT = 1U << 3,
  MOTOR_FAULT_REVERSAL = 1U << 4,
  MOTOR_FAULT_TIMING = 1U << 5,
  MOTOR_FAULT_CONTROLLER = 1U << 6
};

typedef struct
{
  SpeedControllerConfig speed[MOTOR_COUNT];
  bool forward_phase[MOTOR_COUNT];
  float ramp_rpm_per_second;
} MotorSupervisorConfig;

typedef struct
{
  /* Apply enabled before changing phases when disabling the hardware. */
  float duty[MOTOR_COUNT];
  bool phase[MOTOR_COUNT];
  bool enabled;
  MotorSupervisorStatus status;
  uint32_t faults;
  uint8_t driver_fault_mask;

  float targets[MOTOR_COUNT];
  float ramped_target[MOTOR_COUNT];
  int8_t direction[MOTOR_COUNT];
  SpeedControllerState controller[MOTOR_COUNT];
  MotorSupervisorConfig config;
  uint32_t last_command_ms;
  uint32_t armed_ms;
  uint32_t standstill_since_ms;
  uint32_t last_update_ms;
  bool tracking_standstill;
} MotorSupervisor;

void MotorSupervisor_Init(MotorSupervisor *state);
void MotorSupervisor_Stop(MotorSupervisor *state);

/* Signed targets use positive = vehicle forward. Send a negative target
 * while disarmed before arming to choose the reverse direction. */
bool MotorSupervisor_Command(MotorSupervisor *state,
                              const float targets[MOTOR_COUNT],
                              uint32_t now_ms);

/* Requires 500 ms of fresh valid feedback with every wheel below 10 RPM.
 * Config is copied and held fixed until STOP. */
bool MotorSupervisor_Arm(MotorSupervisor *state,
                          const MotorSupervisorConfig *config,
                          uint32_t now_ms);

/* Call at the acquisition cadence with signed, forward-aligned RPM.
 * Driver mask bit order and all arrays are LF, RF, LB, RB. */
void MotorSupervisor_Update(MotorSupervisor *state,
                             const float rpm[MOTOR_COUNT],
                             const bool valid[MOTOR_COUNT],
                             uint8_t driver_fault_mask,
                             uint32_t now_ms,
                             float elapsed_seconds);

#endif
