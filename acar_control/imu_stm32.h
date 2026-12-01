#ifndef ACAR_IMU_STM32_H
#define ACAR_IMU_STM32_H

#include "bmi088.h"
#include "../shared/AcImuProtocol/src/AcImuProtocol.h"
#include <math.h>

#define IMU_STM32_YAW_AXIS 2U
#define IMU_STM32_YAW_SIGN (-1)

/* Pure conversion for the stored sample: no I2C, IRQ lock, or transport.
 * Never convert non-finite/out-of-range floats into integer wire fields. */
static inline AcImuFrame ImuStm32_MakeFrame(const Bmi088Sample *sample,
    uint32_t boot_id, uint32_t origin_seq, uint32_t seq, uint32_t now_ms)
{
  AcImuFrame frame = {.boot_id = boot_id, .origin_seq = origin_seq, .seq = seq};
  if (sample == NULL) { frame.age_ms = UINT32_MAX; frame.fault = BMI088_FAULT_ARGUMENT; return frame; }
  frame.time_ms = sample->timestamp_ms;
  frame.age_ms = now_ms - sample->timestamp_ms;
  frame.flags = (sample->present ? AC_IMU_FLAG_PRESENT : 0U) |
      (sample->configured ? AC_IMU_FLAG_CONFIGURED : 0U) |
      (sample->sample_valid ? AC_IMU_FLAG_SAMPLE_VALID : 0U) |
      (sample->bias_valid ? AC_IMU_FLAG_BIAS_VALID : 0U);
  frame.calibration = (uint8_t)sample->calibration;
  frame.fault = (uint8_t)sample->fault;
  float yaw = sample->yaw_degrees;
  float rate = (sample->gyro_dps[IMU_STM32_YAW_AXIS] - sample->bias_dps[IMU_STM32_YAW_AXIS]) *
      (float)IMU_STM32_YAW_SIGN;
  if (!isfinite(yaw) || !isfinite(rate) || yaw < -180.0f || yaw > 180.0f ||
      rate < -500.0f || rate > 500.0f) {
    frame.flags &= (uint8_t)~AC_IMU_FLAG_SAMPLE_VALID;
    frame.fault = BMI088_FAULT_ARGUMENT;
    return frame;
  }
  frame.yaw_mdeg = (int32_t)(yaw * 1000.0f);
  frame.rate_mdps = (int32_t)(rate * 1000.0f);
  if (sample->yaw_valid && frame.flags == 15U &&
      frame.calibration == BMI088_CALIBRATED && frame.fault == BMI088_FAULT_NONE &&
      frame.age_ms <= AC_IMU_MAX_SOURCE_AGE_MS && boot_id != 0U && origin_seq != 0U) {
    frame.flags |= AC_IMU_FLAG_YAW_VALID;
  }
  return frame;
}

typedef struct {
  uint32_t kernel_hz, bus_errors, last_hal_error, berr_cleared;
  bool bus_initialized;
  uint8_t scl, sda;
#ifdef ACAR_LIDAR_TIMED_STREAM
  uint32_t bus_clear_attempts, bus_clear_successes, bus_clear_failures;
#endif
} ImuStm32Info;

bool ImuStm32_Init(void);
void ImuStm32_Process(void);
bool ImuStm32_Calibrate(void);
bool ImuStm32_Zero(void);
Bmi088Sample ImuStm32_Sample(void);
ImuStm32Info ImuStm32_Info(void);
AcImuFrame ImuStm32_Frame(uint32_t boot_id, uint32_t now_ms);

#endif
