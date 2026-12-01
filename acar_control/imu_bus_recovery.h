#ifndef ACAR_IMU_BUS_RECOVERY_H
#define ACAR_IMU_BUS_RECOVERY_H

#include <stdbool.h>
#include <stdint.h>

#define IMU_BUS_RECOVERY_MAX_PULSES 9U
#define IMU_BUS_RECOVERY_STRETCH_MS 3U
#define IMU_BUS_RECOVERY_MAX_DELAY_MS 56U

typedef struct {
  void *context;
  /* true releases an open-drain line; false pulls it LOW. The adapter must
   * never implement true as an actively driven HIGH level. */
  void (*scl_release)(void *context, bool released);
  void (*sda_release)(void *context, bool released);
  bool (*scl_high)(void *context);
  bool (*sda_high)(void *context);
  void (*delay_ms)(void *context, uint32_t milliseconds);
} ImuBusRecoveryIo;

typedef enum {
  IMU_BUS_RECOVERY_FREE,
  IMU_BUS_RECOVERY_CLEARED,
  IMU_BUS_RECOVERY_SCL_HELD,
  IMU_BUS_RECOVERY_SDA_HELD,
  IMU_BUS_RECOVERY_ARGUMENT
} ImuBusRecoveryResult;

typedef struct {
  ImuBusRecoveryResult result;
  uint8_t pulses;
  uint32_t requested_delay_ms;
} ImuBusRecoveryReport;

/* Foreground-only, explicitly invoked while drive is disarmed. At most nine
 * recovery clocks plus a STOP; at most 56 one-ms requested delays, including
 * all bounded clock-stretch waits. Both lines are released on every exit.
 * A successful bus clear does not imply a responding/configured sensor. */
ImuBusRecoveryReport ImuBusRecovery_Run(const ImuBusRecoveryIo *io);

#endif
