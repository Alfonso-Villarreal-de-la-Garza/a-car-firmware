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
  MOTOR_FAULT_CONTROLLER = 1U << 6,
  MOTOR_FAULT_RESPONSE = 1U << 7
};

typedef struct
{
  /* Optional motion-response check, distinct from measured current limits. */
  bool enabled;
  float min_target_rpm, min_ramped_rpm, min_duty, min_revolutions;
  uint32_t window_ms;
} MotorResponseConfig;

typedef struct
{
  SpeedControllerConfig speed[MOTOR_COUNT];
  bool forward_phase[MOTOR_COUNT];
  float ramp_rpm_per_second;
  MotorResponseConfig response;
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
  uint8_t live_driver_fault_mask;
  uint8_t live_feedback_valid_mask;
  uint8_t response_fault_mask;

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
  uint32_t last_driver_update_ms, driver_clear_since_ms;
  bool tracking_driver_clear;
  uint32_t response_started_ms[MOTOR_COUNT];
  float response_revolutions[MOTOR_COUNT];
  bool response_monitoring[MOTOR_COUNT];
} MotorSupervisor;

void MotorSupervisor_Init(MotorSupervisor *state);
void MotorSupervisor_Stop(MotorSupervisor *state);

/* Explicit acknowledgement only: requires disabled outputs, fresh valid
 * stationary feedback and continuously clear live driver inputs for 500 ms.
 * Operational fault latches are cleared; callers retain historical diagnostics
 * separately. Success remains disarmed with zero targets and outputs. */
bool MotorSupervisor_Recover(MotorSupervisor *state, uint32_t now_ms);
bool MotorSupervisor_RecoveryReady(const MotorSupervisor *state, uint32_t now_ms);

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
