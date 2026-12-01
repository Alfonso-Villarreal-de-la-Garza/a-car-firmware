#ifdef ACAR_LIDAR_TIMED_STREAM
#include "imu_bus_recovery.h"
#include <stddef.h>

static void Delay(const ImuBusRecoveryIo *io, ImuBusRecoveryReport *report)
{
  io->delay_ms(io->context, 1U);
  ++report->requested_delay_ms;
}

static bool WaitClockReleased(const ImuBusRecoveryIo *io, ImuBusRecoveryReport *report)
{
  for (unsigned waited = 0U; waited < IMU_BUS_RECOVERY_STRETCH_MS; ++waited) {
    if (io->scl_high(io->context)) { return true; }
    Delay(io, report);
  }
  return io->scl_high(io->context);
}

ImuBusRecoveryReport ImuBusRecovery_Run(const ImuBusRecoveryIo *io)
{
  ImuBusRecoveryReport report = {.result = IMU_BUS_RECOVERY_ARGUMENT};
  if (io == NULL || io->scl_release == NULL || io->sda_release == NULL ||
      io->scl_high == NULL || io->sda_high == NULL || io->delay_ms == NULL) { return report; }

  io->scl_release(io->context, true);
  io->sda_release(io->context, true);
  Delay(io, &report);
  if (!WaitClockReleased(io, &report)) {
    report.result = IMU_BUS_RECOVERY_SCL_HELD;
    goto release;
  }
  if (io->sda_high(io->context)) {
    report.result = IMU_BUS_RECOVERY_FREE;
    goto release;
  }

  for (unsigned pulse = 0U; pulse < IMU_BUS_RECOVERY_MAX_PULSES; ++pulse) {
    io->scl_release(io->context, false);
    Delay(io, &report);
    io->scl_release(io->context, true);
    ++report.pulses;
    if (!WaitClockReleased(io, &report)) {
      report.result = IMU_BUS_RECOVERY_SCL_HELD;
      goto release;
    }
    Delay(io, &report);
    if (io->sda_high(io->context)) { break; }
  }

  /* SDA changes LOW only after SCL is LOW. The final SDA release while SCL
   * is observed HIGH creates STOP without driving either line HIGH. */
  io->scl_release(io->context, false);
  Delay(io, &report);
  io->sda_release(io->context, false);
  Delay(io, &report);
  io->scl_release(io->context, true);
  if (!WaitClockReleased(io, &report)) {
    report.result = IMU_BUS_RECOVERY_SCL_HELD;
    goto release;
  }
  Delay(io, &report);
  io->sda_release(io->context, true);
  Delay(io, &report);
  report.result = io->scl_high(io->context) ?
      (io->sda_high(io->context) ? IMU_BUS_RECOVERY_CLEARED : IMU_BUS_RECOVERY_SDA_HELD) :
      IMU_BUS_RECOVERY_SCL_HELD;

release:
  io->scl_release(io->context, true);
  io->sda_release(io->context, true);
  return report;
}
#endif
