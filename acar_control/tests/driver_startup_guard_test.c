#include "../driver_startup_guard.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>

static void StartupPulseNeverEnablesPwm(void)
{
  DriverStartupGuard guard;
  DriverStartupGuard_Init(&guard);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Sample(&guard, 10U, 0U) == DRIVER_STARTUP_OFF);
  assert(DriverStartupGuard_OnWake(&guard, 100U));
  assert(DriverStartupGuard_Sample(&guard, 100U, 3U) == DRIVER_STARTUP_SETTLING);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Faults(&guard) == 0U);
  assert(DriverStartupGuard_Sample(&guard, 101U, 3U) == DRIVER_STARTUP_SETTLING);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Sample(&guard, 102U, 0U) == DRIVER_STARTUP_READY);
  assert(DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Faults(&guard) == 0U);
}

static void PersistentFaultAtDeadlineNeverEnablesPwm(void)
{
  DriverStartupGuard guard;
  DriverStartupGuard_Init(&guard);
  assert(DriverStartupGuard_OnWake(&guard, 50U));
  assert(DriverStartupGuard_Sample(&guard, 50U, 1U) == DRIVER_STARTUP_SETTLING);
  assert(DriverStartupGuard_Sample(&guard, 51U, 1U) == DRIVER_STARTUP_SETTLING);
  assert(DriverStartupGuard_Sample(&guard, 52U, 1U) == DRIVER_STARTUP_FAULT);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Faults(&guard) == 1U);
  assert(DriverStartupGuard_Sample(&guard, 53U, 0U) == DRIVER_STARTUP_FAULT);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(!DriverStartupGuard_OnWake(&guard, 1000U));
}

static void ActiveFaultIsImmediateAndLatched(void)
{
  DriverStartupGuard guard;
  DriverStartupGuard_Init(&guard);
  assert(DriverStartupGuard_OnWake(&guard, 10U));
  assert(DriverStartupGuard_Sample(&guard, 12U, 0U) == DRIVER_STARTUP_READY);
  assert(DriverStartupGuard_Sample(&guard, 12U, 4U) == DRIVER_STARTUP_FAULT);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Faults(&guard) == 4U);
  assert(DriverStartupGuard_Sample(&guard, 13U, 8U) == DRIVER_STARTUP_FAULT);
  assert(DriverStartupGuard_Faults(&guard) == 12U);
  assert(DriverStartupGuard_Sample(&guard, 1000U, 0U) == DRIVER_STARTUP_FAULT);
}

static void RepeatedWakeCannotRenewWindow(void)
{
  DriverStartupGuard guard;
  DriverStartupGuard_Init(&guard);
  assert(DriverStartupGuard_OnWake(&guard, 20U));
  assert(!DriverStartupGuard_OnWake(&guard, 21U));
  assert(guard.wake_ms == 20U);
  assert(DriverStartupGuard_Sample(&guard, 22U, 2U) == DRIVER_STARTUP_FAULT);
  DriverStartupGuard_Init(&guard); /* Represents actual physical sleep. */
  assert(DriverStartupGuard_OnWake(&guard, 30U));
  assert(DriverStartupGuard_Sample(&guard, 32U, 0U) == DRIVER_STARTUP_READY);
  assert(!DriverStartupGuard_OnWake(&guard, 33U));
  assert(DriverStartupGuard_Sample(&guard, 33U, 1U) == DRIVER_STARTUP_FAULT);
}

static void TimerWrapAndLateSampleRemainBounded(void)
{
  DriverStartupGuard guard;
  DriverStartupGuard_Init(&guard);
  assert(DriverStartupGuard_OnWake(&guard, UINT32_MAX));
  assert(DriverStartupGuard_Sample(&guard, UINT32_MAX, 15U) == DRIVER_STARTUP_SETTLING);
  assert(DriverStartupGuard_Sample(&guard, 0U, 15U) == DRIVER_STARTUP_SETTLING);
  assert(!DriverStartupGuard_CanDrive(&guard));
  assert(DriverStartupGuard_Sample(&guard, 1U, 8U) == DRIVER_STARTUP_FAULT);
  assert(DriverStartupGuard_Faults(&guard) == 8U);
  DriverStartupGuard_Init(&guard);
  assert(DriverStartupGuard_OnWake(&guard, 100U));
  assert(DriverStartupGuard_Sample(&guard, 1000U, 4U) == DRIVER_STARTUP_FAULT);
  assert(!DriverStartupGuard_CanDrive(&guard));
}

static void OffAndNullAreFailClosed(void)
{
  DriverStartupGuard guard;
  DriverStartupGuard_Init(&guard);
  assert(DriverStartupGuard_Sample(&guard, 0U, 2U) == DRIVER_STARTUP_FAULT);
  assert(DriverStartupGuard_Faults(&guard) == 2U);
  assert(!DriverStartupGuard_OnWake(&guard, 1U));
  DriverStartupGuard_Init(NULL);
  assert(!DriverStartupGuard_OnWake(NULL, 0U));
  assert(DriverStartupGuard_Sample(NULL, 0U, 0U) == DRIVER_STARTUP_FAULT);
  assert(!DriverStartupGuard_CanDrive(NULL));
  assert(DriverStartupGuard_Faults(NULL) == UINT8_MAX);
}

int main(void)
{
  StartupPulseNeverEnablesPwm();
  PersistentFaultAtDeadlineNeverEnablesPwm();
  ActiveFaultIsImmediateAndLatched();
  RepeatedWakeCannotRenewWindow();
  TimerWrapAndLateSampleRemainBounded();
  OffAndNullAreFailClosed();
  puts("driver startup guard tests passed (6 groups)");
  return 0;
}
