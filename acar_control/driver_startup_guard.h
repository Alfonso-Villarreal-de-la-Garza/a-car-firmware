#ifndef DRIVER_STARTUP_GUARD_H
#define DRIVER_STARTUP_GUARD_H

#include <stdbool.h>
#include <stdint.h>

/* The DRV8874 may pulse nFAULT during wake-up. Keep PWM at zero for this
 * bounded interval after an actual successful nSLEEP rising transition.
 * This is not a fault debounce while driving. */
#define DRIVER_STARTUP_SETTLE_MS 2U

typedef enum
{
  DRIVER_STARTUP_OFF = 0,
  DRIVER_STARTUP_SETTLING,
  DRIVER_STARTUP_READY,
  DRIVER_STARTUP_FAULT
} DriverStartupPhase;

typedef struct
{
  uint32_t wake_ms;
  DriverStartupPhase phase;
  uint8_t faults;
} DriverStartupGuard;

/* Call at initialization and only after the hardware is physically asleep.
 * Clearing this guard does not clear the motor supervisor's fault latch or
 * grant motor permission. */
void DriverStartupGuard_Init(DriverStartupGuard *guard);

/* Call only after a successful hardware wake. A repeated call cannot extend
 * the interval, and returns false without changing the guard. */
bool DriverStartupGuard_OnWake(DriverStartupGuard *guard, uint32_t now_ms);

/* Sample raw nFAULT before every possible nonzero PWM update. During SETTLING
 * every output must remain zero. At the deadline, raw faults are checked
 * before READY; subsequent active faults latch immediately without delay. */
DriverStartupPhase DriverStartupGuard_Sample(DriverStartupGuard *guard,
                                            uint32_t now_ms,
                                            uint8_t raw_fault_mask);

bool DriverStartupGuard_CanDrive(const DriverStartupGuard *guard);
uint8_t DriverStartupGuard_Faults(const DriverStartupGuard *guard);

#endif
