#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../imu_bus_recovery.h"
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  bool scl_released, sda_released, scl_observed_high;
  bool scl_held, sda_held, sda_reassert_on_stop;
  unsigned release_after_rises, stretch_ms, fail_on_rise;
  unsigned rises, low_commands, stops, delay_calls;
  uint32_t milliseconds, high_at, initial_scl_release_at;
} FakeBus;

static bool ClockHigh(void *context)
{
  FakeBus *bus = context;
  bool high = bus->scl_released && !bus->scl_held &&
      bus->milliseconds >= bus->high_at && bus->milliseconds >= bus->initial_scl_release_at;
  if (high && !bus->scl_observed_high) {
    bus->scl_observed_high = true;
    ++bus->rises;
  }
  return high;
}

static bool DataHigh(void *context)
{
  FakeBus *bus = context;
  return bus->sda_released && !bus->sda_held &&
      (bus->release_after_rises == 0U || bus->rises >= bus->release_after_rises);
}

static void ClockRelease(void *context, bool released)
{
  FakeBus *bus = context;
  if (!released) {
    ++bus->low_commands;
    bus->scl_observed_high = false;
  } else if (!bus->scl_released) {
    bus->high_at = bus->milliseconds + bus->stretch_ms;
    if (bus->fail_on_rise != 0U && bus->rises + 1U == bus->fail_on_rise) bus->scl_held = true;
  }
  bus->scl_released = released;
}

static void DataRelease(void *context, bool released)
{
  FakeBus *bus = context;
  if (!released) {
    /* Recovery's only deliberate SDA LOW must be entered with SCL LOW. */
    assert(!ClockHigh(bus));
  } else if (!bus->sda_released && ClockHigh(bus)) {
    ++bus->stops;
    if (bus->sda_reassert_on_stop) bus->sda_held = true;
  }
  bus->sda_released = released;
}

static void Delay(void *context, uint32_t milliseconds)
{
  FakeBus *bus = context;
  assert(milliseconds == 1U);
  ++bus->milliseconds;
  ++bus->delay_calls;
}

static FakeBus FreeBus(void)
{
  return (FakeBus){.scl_released = true, .sda_released = true, .scl_observed_high = true};
}

static ImuBusRecoveryReport Run(FakeBus *bus)
{
  ImuBusRecoveryIo io = {
    .context = bus, .scl_release = ClockRelease, .sda_release = DataRelease,
    .scl_high = ClockHigh, .sda_high = DataHigh, .delay_ms = Delay
  };
  ImuBusRecoveryReport report = ImuBusRecovery_Run(&io);
  assert(report.pulses <= IMU_BUS_RECOVERY_MAX_PULSES);
  assert(report.requested_delay_ms == bus->delay_calls);
  assert(report.requested_delay_ms <= IMU_BUS_RECOVERY_MAX_DELAY_MS);
  assert(bus->low_commands <= IMU_BUS_RECOVERY_MAX_PULSES + 1U); /* STOP may add one LOW. */
  assert(bus->scl_released && bus->sda_released);
  return report;
}

static void FreeBusNeedsNoClocksOrStop(void)
{
  FakeBus bus = FreeBus();
  ImuBusRecoveryReport report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_FREE && report.pulses == 0U);
  assert(bus.low_commands == 0U && bus.stops == 0U && bus.delay_calls == 1U);
}

static void DataReleasedAfterThreeOrNineClocksThenStop(void)
{
  const unsigned release_counts[] = {3U, 9U};
  for (unsigned i = 0U; i < 2U; ++i) {
    FakeBus bus = FreeBus(); bus.release_after_rises = release_counts[i];
    ImuBusRecoveryReport report = Run(&bus);
    assert(report.result == IMU_BUS_RECOVERY_CLEARED);
    assert(report.pulses == release_counts[i] && bus.stops == 1U);
    assert(bus.low_commands == release_counts[i] + 1U && ClockHigh(&bus) && DataHigh(&bus));
  }
}

static void PermanentlyHeldLinesNeverBecomeSuccess(void)
{
  FakeBus bus = FreeBus(); bus.scl_held = true;
  ImuBusRecoveryReport report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_SCL_HELD && report.pulses == 0U);
  assert(bus.low_commands == 0U && bus.stops == 0U && bus.delay_calls == 4U);
  bus = FreeBus(); bus.sda_held = true;
  report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_SDA_HELD && report.pulses == 9U);
  assert(bus.stops == 1U);
}

static void ClockStretchingHasAnExplicitLimit(void)
{
  for (unsigned stretch = 1U; stretch <= 4U; ++stretch) {
    FakeBus bus = FreeBus(); bus.release_after_rises = 3U; bus.stretch_ms = stretch;
    ImuBusRecoveryReport report = Run(&bus);
    if (stretch <= IMU_BUS_RECOVERY_STRETCH_MS) {
      assert(report.result == IMU_BUS_RECOVERY_CLEARED && report.pulses == 3U && bus.stops == 1U);
    } else {
      assert(report.result == IMU_BUS_RECOVERY_SCL_HELD && report.pulses == 1U && bus.stops == 0U);
    }
  }
  FakeBus bus = FreeBus(); bus.initial_scl_release_at = 3U;
  ImuBusRecoveryReport report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_FREE && report.pulses == 0U && bus.delay_calls == 3U);
}

static void FailedStopAndClockLossStillReleaseOutputs(void)
{
  FakeBus bus = FreeBus(); bus.release_after_rises = 3U; bus.fail_on_rise = 4U;
  ImuBusRecoveryReport report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_SCL_HELD && report.pulses == 3U && bus.stops == 0U);
  bus = FreeBus(); bus.release_after_rises = 3U; bus.sda_reassert_on_stop = true;
  report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_SDA_HELD && report.pulses == 3U && bus.stops == 1U);
}

static void WorstCaseDelayAndInvalidCallbacksAreBounded(void)
{
  FakeBus bus = FreeBus(); bus.sda_held = true; bus.stretch_ms = 3U;
  bus.initial_scl_release_at = 4U;
  ImuBusRecoveryReport report = Run(&bus);
  assert(report.result == IMU_BUS_RECOVERY_SDA_HELD && report.pulses == 9U);
  assert(report.requested_delay_ms == IMU_BUS_RECOVERY_MAX_DELAY_MS);
  report = ImuBusRecovery_Run(NULL);
  assert(report.result == IMU_BUS_RECOVERY_ARGUMENT && report.pulses == 0U && report.requested_delay_ms == 0U);
  ImuBusRecoveryIo missing = {.context = &bus};
  report = ImuBusRecovery_Run(&missing);
  assert(report.result == IMU_BUS_RECOVERY_ARGUMENT && report.pulses == 0U);
}

int main(void)
{
  FreeBusNeedsNoClocksOrStop();
  DataReleasedAfterThreeOrNineClocksThenStop();
  PermanentlyHeldLinesNeverBecomeSuccess();
  ClockStretchingHasAnExplicitLimit();
  FailedStopAndClockLossStillReleaseOutputs();
  WorstCaseDelayAndInvalidCallbacksAreBounded();
  puts("imu_bus_recovery_test: PASS");
  return 0;
}
