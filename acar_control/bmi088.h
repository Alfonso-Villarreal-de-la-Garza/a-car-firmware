#ifndef ACAR_BMI088_H
#define ACAR_BMI088_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BMI088_POLL_PERIOD_MS 10U
#define BMI088_MAX_SAMPLE_AGE_MS 30U
#define BMI088_CALIBRATION_SAMPLES 200U

/* Addresses are unshifted 7-bit I2C addresses. Transport callbacks must have
 * their own finite timeout and execute outside the motor sampling interrupt. */
typedef struct {
  void *context;
  bool (*read)(void *context, uint8_t address, uint8_t reg,
               uint8_t *bytes, size_t length);
  bool (*write)(void *context, uint8_t address, uint8_t reg, uint8_t value);
  void (*delay_ms)(void *context, uint32_t milliseconds);
} Bmi088Bus;

typedef enum {
  BMI088_UNCALIBRATED = 0,
  BMI088_CALIBRATING = 1,
  BMI088_CALIBRATED = 2,
  BMI088_CALIBRATION_FAILED = 3
} Bmi088Calibration;

typedef enum {
  BMI088_FAULT_NONE = 0,
  BMI088_FAULT_ARGUMENT = 1,
  BMI088_FAULT_IO = 2,
  BMI088_FAULT_ID = 3,
  BMI088_FAULT_CONFIGURATION = 4,
  BMI088_FAULT_GAP = 5,
  BMI088_FAULT_SATURATION = 6
} Bmi088Fault;

typedef struct {
  uint32_t timestamp_ms, samples, read_errors, write_errors, discontinuities;
  uint32_t calibration_samples, calibration_rejections;
  int16_t raw_accel[3], raw_gyro[3];
  float accel_mps2[3], gyro_dps[3], bias_dps[3];
  float yaw_degrees;
  bool present, configured, sample_valid, bias_valid, yaw_valid;
  uint8_t accel_id, gyro_id;
  Bmi088Calibration calibration;
  Bmi088Fault fault;
} Bmi088Sample;

typedef struct {
  Bmi088Bus bus;
  Bmi088Sample sample;
  uint8_t accel_address, gyro_address, yaw_axis;
  int8_t yaw_sign;
  uint32_t last_poll_ms, last_sample_ms, last_health_ms;
  uint32_t calibration_started_ms, calibration_first_ms;
  bool poll_started, have_previous_rate, reference_valid;
  float previous_rate_dps;
  float calibration_mean[3], calibration_m2[3];
} Bmi088;

/* Fixed initial configuration: accelerometer +/-6 g at 100 Hz, gyroscope
 * +/-500 degrees/s at 100 Hz with 32 Hz bandwidth. Synchronous startup delays
 * total less than 100 ms; no calibration or heading is assumed at startup.
 * yaw_axis is the sensor axis normal to the vehicle plane (normally 2=Z).
 * yaw_sign is +1 or -1 after checking the physical mounting. */
bool Bmi088_Init(Bmi088 *device, const Bmi088Bus *bus,
                 uint8_t accel_address, uint8_t gyro_address,
                 uint8_t yaw_axis, int8_t yaw_sign);

/* Poll from the foreground loop with a millisecond monotonic clock. Returns
 * true only when a fresh complete read was accepted; false also means not due.
 * Acceleration and gyro devices have separate clocks; this is not a hardware-
 * synchronized six-axis acquisition. A failed read invalidates the heading
 * reference until an explicit zero or successful stationary calibration. */
bool Bmi088_Poll(Bmi088 *device, uint32_t now_ms);

/* Caller must first establish that the vehicle is stationary. Gravity, gyro
 * magnitude and variance checks reject detectable motion, but a constant slow
 * rotation cannot be distinguished from gyro bias by this six-axis IMU alone.
 * Success estimates bias and sets the current heading to zero. */
bool Bmi088_StartCalibration(Bmi088 *device, uint32_t now_ms);
bool Bmi088_ZeroYaw(Bmi088 *device, uint32_t now_ms);

/* Copy with age-based validity. Use this for telemetry instead of retaining a
 * previously valid structure indefinitely when polling has stopped. */
Bmi088Sample Bmi088_GetSample(const Bmi088 *device, uint32_t now_ms);

#endif
