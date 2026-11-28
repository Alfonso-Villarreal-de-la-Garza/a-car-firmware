#include "driver_startup_guard.h"

#include <stddef.h>

void DriverStartupGuard_Init(DriverStartupGuard *guard)
{
  if (guard != NULL) { *guard = (DriverStartupGuard){0}; }
}

bool DriverStartupGuard_OnWake(DriverStartupGuard *guard, uint32_t now_ms)
{
  if (guard == NULL || guard->phase != DRIVER_STARTUP_OFF) { return false; }
  guard->wake_ms = now_ms;
  guard->faults = 0;
  guard->phase = DRIVER_STARTUP_SETTLING;
  return true;
}

DriverStartupPhase DriverStartupGuard_Sample(DriverStartupGuard *guard,
                                            uint32_t now_ms,
                                            uint8_t raw_fault_mask)
{
  if (guard == NULL) { return DRIVER_STARTUP_FAULT; }
  if (guard->phase == DRIVER_STARTUP_SETTLING &&
      now_ms - guard->wake_ms < DRIVER_STARTUP_SETTLE_MS) {
    return DRIVER_STARTUP_SETTLING;
  }
  if (raw_fault_mask != 0U) {
    guard->faults |= raw_fault_mask;
    guard->phase = DRIVER_STARTUP_FAULT;
  } else if (guard->phase == DRIVER_STARTUP_SETTLING) {
    guard->phase = DRIVER_STARTUP_READY;
  }
  return guard->phase;
}

bool DriverStartupGuard_CanDrive(const DriverStartupGuard *guard)
{
  return guard != NULL && guard->phase == DRIVER_STARTUP_READY;
}

uint8_t DriverStartupGuard_Faults(const DriverStartupGuard *guard)
{
  return guard != NULL ? guard->faults : UINT8_MAX;
}
