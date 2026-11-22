#include "bmi088.h"

#include <math.h>
#include <string.h>

/* Register definitions and timing follow Bosch BMI088 DS000-19, revision 1.9.
 * This driver is I2C-only. No SPI dummy byte or interrupt pulse polling is used. */
#define ACC_ID 0x1eU
#define GYRO_ID 0x0fU
#define ACC_CONF_VALUE 0xa8U
#define ACC_RANGE_VALUE 0x01U
#define GYRO_RANGE_VALUE 0x02U
#define GYRO_BANDWIDTH_VALUE 0x07U
#define GRAVITY_MPS2 9.80665f
#define ACCEL_SCALE (6.0f * GRAVITY_MPS2 / 32768.0f)
#define GYRO_SCALE (500.0f / 32768.0f)
#define CALIBRATION_TIMEOUT_MS 10000U
#define CALIBRATION_MIN_SPAN_MS 2000U
#define CALIBRATION_GYRO_LIMIT_DPS 3.0f
#define CALIBRATION_ACCEL_TOLERANCE_MPS2 0.8f
#define CALIBRATION_MAX_VARIANCE 0.04f

static void ResetCalibrationWindow(Bmi088 *device)
{
  device->sample.calibration_samples = 0;
  memset(device->calibration_mean, 0, sizeof(device->calibration_mean));
  memset(device->calibration_m2, 0, sizeof(device->calibration_m2));
}

static void InvalidateReference(Bmi088 *device, Bmi088Fault fault)
{
  device->sample.sample_valid = false;
  device->sample.yaw_valid = false;
  device->sample.fault = fault;
  device->reference_valid = false;
  device->have_previous_rate = false;
  if (device->sample.calibration == BMI088_CALIBRATING) {
    ++device->sample.calibration_rejections;
    ResetCalibrationWindow(device);
  }
}

static bool Read(Bmi088 *device, uint8_t address, uint8_t reg,
                 uint8_t *bytes, size_t length)
{
  if (device->bus.read(device->bus.context, address, reg, bytes, length)) { return true; }
  ++device->sample.read_errors;
  InvalidateReference(device, BMI088_FAULT_IO);
  return false;
}

static bool Write(Bmi088 *device, uint8_t address, uint8_t reg,
                  uint8_t value, uint32_t delay_ms)
{
  if (!device->bus.write(device->bus.context, address, reg, value)) {
    ++device->sample.write_errors;
    InvalidateReference(device, BMI088_FAULT_IO);
    return false;
  }
  /* At least 1 ms also covers the 450 us suspend-mode write spacing. */
  device->bus.delay_ms(device->bus.context, delay_ms);
  return true;
}

static bool ReadIds(Bmi088 *device)
{
  uint8_t acc = 0, gyro = 0;
  if (!Read(device, device->accel_address, 0x00, &acc, 1)) { return false; }
  device->sample.accel_id = acc;
  if (!Read(device, device->gyro_address, 0x00, &gyro, 1)) { return false; }
  device->sample.gyro_id = gyro;
  device->sample.present = acc == ACC_ID && gyro == GYRO_ID;
  if (!device->sample.present) {
    device->sample.configured = false;
    InvalidateReference(device, BMI088_FAULT_ID);
    return false;
  }
  return true;
}

static bool CheckConfiguration(Bmi088 *device)
{
  uint8_t power[2], gyro[3];
  if (!Read(device, device->accel_address, 0x7c, power, sizeof(power)) ||
      !Read(device, device->gyro_address, 0x0f, gyro, sizeof(gyro))) { return false; }
  /* Check every sample: an unnoticed sensor reset would change gyro scale and
   * disable the accelerometer even if the I2C bus still acknowledges. */
  if (power[0] != 0 || power[1] != 4 || gyro[0] != GYRO_RANGE_VALUE ||
      (gyro[1] & 0x7fU) != GYRO_BANDWIDTH_VALUE || gyro[2] != 0) {
    device->sample.configured = false;
    InvalidateReference(device, BMI088_FAULT_CONFIGURATION);
    return false;
  }
  return true;
}

static bool CheckHealth(Bmi088 *device)
{
  uint8_t configuration[2], error = 0;
  if (!ReadIds(device) ||
      !Read(device, device->accel_address, 0x40, configuration, sizeof(configuration)) ||
      !Read(device, device->accel_address, 0x02, &error, 1)) { return false; }
  if (configuration[0] != ACC_CONF_VALUE ||
      (configuration[1] & 3U) != ACC_RANGE_VALUE || (error & 0x1dU) != 0) {
    device->sample.configured = false;
    InvalidateReference(device, BMI088_FAULT_CONFIGURATION);
    return false;
  }
  return true;
}

bool Bmi088_Init(Bmi088 *device, const Bmi088Bus *bus,
                 uint8_t accel_address, uint8_t gyro_address,
                 uint8_t yaw_axis, int8_t yaw_sign)
{
  if (device == NULL) { return false; }
  Bmi088Bus callbacks = bus != NULL ? *bus : (Bmi088Bus){0};
  memset(device, 0, sizeof(*device));
  device->sample.fault = BMI088_FAULT_ARGUMENT;
  if (callbacks.read == NULL || callbacks.write == NULL || callbacks.delay_ms == NULL ||
      (accel_address != 0x18 && accel_address != 0x19) ||
      (gyro_address != 0x68 && gyro_address != 0x69) ||
      yaw_axis > 2 || (yaw_sign != 1 && yaw_sign != -1)) { return false; }
  device->bus = callbacks;
  device->accel_address = accel_address;
  device->gyro_address = gyro_address;
  device->yaw_axis = yaw_axis;
  device->yaw_sign = yaw_sign;
  device->sample.fault = BMI088_FAULT_NONE;
  device->bus.delay_ms(device->bus.context, 30);
  if (!ReadIds(device)) { return false; }

  /* Put the accelerometer in suspend/off before reset so I2C ACK remains
   * explicit; the datasheet permits SDA release during reset in active mode. */
  if (!Write(device, accel_address, 0x7c, 0x03, 1) ||
      !Write(device, accel_address, 0x7d, 0x00, 1) ||
      !Write(device, accel_address, 0x7e, 0xb6, 2) ||
      !Write(device, gyro_address, 0x14, 0xb6, 30) ||
      !ReadIds(device) ||
      !Write(device, accel_address, 0x7c, 0x00, 5) ||
      !Write(device, accel_address, 0x7d, 0x04, 5) ||
      !Write(device, accel_address, 0x40, ACC_CONF_VALUE, 1) ||
      !Write(device, accel_address, 0x41, ACC_RANGE_VALUE, 1) ||
      !Write(device, gyro_address, 0x0f, GYRO_RANGE_VALUE, 1) ||
      !Write(device, gyro_address, 0x10, GYRO_BANDWIDTH_VALUE, 1) ||
      !Write(device, gyro_address, 0x11, 0x00, 1) ||
      !CheckConfiguration(device) || !CheckHealth(device)) { return false; }
  device->sample.configured = true;
  return true;
}

static int16_t DecodeSigned(const uint8_t *bytes)
{
  int32_t value = (int32_t)bytes[0] | ((int32_t)bytes[1] << 8);
  return (int16_t)(value >= 32768 ? value - 65536 : value);
}

static float WrapAngle(float angle)
{
  angle = fmodf(angle + 180.0f, 360.0f);
  if (angle < 0) { angle += 360.0f; }
  return angle - 180.0f;
}

static float CorrectedRate(const Bmi088 *device)
{
  unsigned axis = device->yaw_axis;
  return (device->sample.gyro_dps[axis] - device->sample.bias_dps[axis]) *
         (float)device->yaw_sign;
}

static void Calibrate(Bmi088 *device, uint32_t now_ms)
{
  Bmi088Sample *sample = &device->sample;
  if (now_ms - device->calibration_started_ms >= CALIBRATION_TIMEOUT_MS) {
    sample->calibration = BMI088_CALIBRATION_FAILED;
    ResetCalibrationWindow(device);
    return;
  }
  float acceleration_squared = 0, rotation_squared = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    acceleration_squared += sample->accel_mps2[axis] * sample->accel_mps2[axis];
    rotation_squared += sample->gyro_dps[axis] * sample->gyro_dps[axis];
  }
  if (fabsf(sqrtf(acceleration_squared) - GRAVITY_MPS2) > CALIBRATION_ACCEL_TOLERANCE_MPS2 ||
      rotation_squared > CALIBRATION_GYRO_LIMIT_DPS * CALIBRATION_GYRO_LIMIT_DPS) {
    ++sample->calibration_rejections;
    ResetCalibrationWindow(device);
    return;
  }
  if (sample->calibration_samples == 0) { device->calibration_first_ms = now_ms; }
  ++sample->calibration_samples;
  for (unsigned axis = 0; axis < 3; ++axis) {
    float difference = sample->gyro_dps[axis] - device->calibration_mean[axis];
    device->calibration_mean[axis] += difference / (float)sample->calibration_samples;
    device->calibration_m2[axis] += difference *
        (sample->gyro_dps[axis] - device->calibration_mean[axis]);
  }
  if (sample->calibration_samples < BMI088_CALIBRATION_SAMPLES ||
      now_ms - device->calibration_first_ms < CALIBRATION_MIN_SPAN_MS) { return; }
  for (unsigned axis = 0; axis < 3; ++axis) {
    float variance = device->calibration_m2[axis] / (float)(sample->calibration_samples - 1U);
    if (variance > CALIBRATION_MAX_VARIANCE) {
      ++sample->calibration_rejections;
      ResetCalibrationWindow(device);
      return;
    }
  }
  memcpy(sample->bias_dps, device->calibration_mean, sizeof(sample->bias_dps));
  sample->bias_valid = true;
  sample->calibration = BMI088_CALIBRATED;
  sample->yaw_degrees = 0;
  device->reference_valid = true;
  device->previous_rate_dps = CorrectedRate(device);
  device->have_previous_rate = true;
}

bool Bmi088_Poll(Bmi088 *device, uint32_t now_ms)
{
  if (device == NULL || !device->sample.configured) { return false; }
  if (device->poll_started && now_ms - device->last_poll_ms < BMI088_POLL_PERIOD_MS) {
    return false;
  }
  bool had_sample = device->sample.samples != 0;
  uint32_t elapsed = now_ms - device->last_sample_ms;
  device->last_poll_ms = now_ms;
  if (!device->poll_started) { device->last_health_ms = now_ms; }
  device->poll_started = true;
  if (device->sample.calibration == BMI088_CALIBRATING &&
      now_ms - device->calibration_started_ms >= CALIBRATION_TIMEOUT_MS) {
    device->sample.calibration = BMI088_CALIBRATION_FAILED;
    ResetCalibrationWindow(device);
  }
  if (had_sample && elapsed > BMI088_MAX_SAMPLE_AGE_MS) {
    ++device->sample.discontinuities;
    InvalidateReference(device, BMI088_FAULT_GAP);
  }
  uint8_t acceleration[6], rotation[6];
  if (!Read(device, device->accel_address, 0x12, acceleration, sizeof(acceleration)) ||
      !Read(device, device->gyro_address, 0x02, rotation, sizeof(rotation)) ||
      !CheckConfiguration(device)) { return false; }
  if (now_ms - device->last_health_ms >= 1000U) {
    device->last_health_ms = now_ms;
    if (!CheckHealth(device)) { return false; }
  }
  bool saturated = false;
  for (unsigned axis = 0; axis < 3; ++axis) {
    int16_t acc = DecodeSigned(acceleration + 2U * axis);
    int16_t gyro = DecodeSigned(rotation + 2U * axis);
    device->sample.raw_accel[axis] = acc;
    device->sample.raw_gyro[axis] = gyro;
    device->sample.accel_mps2[axis] = (float)acc * ACCEL_SCALE;
    device->sample.gyro_dps[axis] = (float)gyro * GYRO_SCALE;
    saturated = saturated || acc == INT16_MIN || acc == INT16_MAX ||
                gyro == INT16_MIN || gyro == INT16_MAX;
  }
  if (saturated) {
    InvalidateReference(device, BMI088_FAULT_SATURATION);
    return false;
  }
  device->sample.timestamp_ms = now_ms;
  device->last_sample_ms = now_ms;
  ++device->sample.samples;
  device->sample.sample_valid = true;
  device->sample.fault = BMI088_FAULT_NONE;
  if (device->sample.calibration == BMI088_CALIBRATING) {
    Calibrate(device, now_ms);
  } else if (device->sample.bias_valid && device->reference_valid) {
    float rate = CorrectedRate(device);
    if (device->have_previous_rate && had_sample) {
      device->sample.yaw_degrees = WrapAngle(device->sample.yaw_degrees +
          0.5f * (device->previous_rate_dps + rate) * ((float)elapsed / 1000.0f));
    }
    device->previous_rate_dps = rate;
    device->have_previous_rate = true;
  }
  device->sample.yaw_valid = device->sample.bias_valid && device->reference_valid;
  return true;
}

bool Bmi088_StartCalibration(Bmi088 *device, uint32_t now_ms)
{
  if (device == NULL || !device->sample.configured) { return false; }
  device->sample.calibration = BMI088_CALIBRATING;
  device->sample.bias_valid = false;
  device->sample.yaw_valid = false;
  device->reference_valid = false;
  device->have_previous_rate = false;
  device->sample.yaw_degrees = 0;
  memset(device->sample.bias_dps, 0, sizeof(device->sample.bias_dps));
  device->calibration_started_ms = now_ms;
  ResetCalibrationWindow(device);
  return true;
}

bool Bmi088_ZeroYaw(Bmi088 *device, uint32_t now_ms)
{
  if (device == NULL || !device->sample.configured || !device->sample.sample_valid ||
      !device->sample.bias_valid ||
      now_ms - device->sample.timestamp_ms > BMI088_MAX_SAMPLE_AGE_MS) { return false; }
  device->sample.yaw_degrees = 0;
  device->reference_valid = true;
  device->previous_rate_dps = CorrectedRate(device);
  device->have_previous_rate = true;
  device->sample.yaw_valid = true;
  return true;
}

Bmi088Sample Bmi088_GetSample(const Bmi088 *device, uint32_t now_ms)
{
  Bmi088Sample sample = {0};
  if (device == NULL) { sample.fault = BMI088_FAULT_ARGUMENT; return sample; }
  sample = device->sample;
  if (!sample.configured || !sample.sample_valid ||
      now_ms - sample.timestamp_ms > BMI088_MAX_SAMPLE_AGE_MS) {
    sample.sample_valid = false;
    sample.yaw_valid = false;
  }
  return sample;
}
