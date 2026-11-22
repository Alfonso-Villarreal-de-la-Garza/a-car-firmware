#include "../bmi088.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  uint8_t acc[256], gyro[256], acc_address, gyro_address;
  uint32_t delay_total, reads;
  bool fail_read, fail_write, ignore_gyro_range;
} BusFixture;

static void Defaults(BusFixture *fixture)
{
  memset(fixture, 0, sizeof(*fixture));
  fixture->acc_address = 0x18;
  fixture->gyro_address = 0x68;
  fixture->acc[0] = 0x1e;
  fixture->acc[0x40] = 0xa8;
  fixture->acc[0x41] = 1;
  fixture->acc[0x7c] = 3;
  fixture->gyro[0] = 0x0f;
  fixture->gyro[0x10] = 0x80;
}

static bool Read(void *context, uint8_t address, uint8_t reg,
                 uint8_t *bytes, size_t length)
{
  BusFixture *fixture = context;
  ++fixture->reads;
  if (fixture->fail_read) { return false; }
  uint8_t *bank = address == fixture->acc_address ? fixture->acc :
                  address == fixture->gyro_address ? fixture->gyro : NULL;
  if (bank == NULL || (size_t)reg + length > 256) { return false; }
  memcpy(bytes, bank + reg, length);
  return true;
}

static bool Write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
  BusFixture *fixture = context;
  if (fixture->fail_write) { return false; }
  if (address == fixture->acc_address) {
    if (reg == 0x7e && value == 0xb6) {
      /* Ensure reset ACK preparation is valid even after a previous active run. */
      assert(fixture->acc[0x7c] == 3 && fixture->acc[0x7d] == 0);
      fixture->acc[0x40] = 0xa8;
      fixture->acc[0x41] = 1;
      fixture->acc[0x7c] = 3;
      fixture->acc[0x7d] = 0;
    } else { fixture->acc[reg] = value; }
    return true;
  }
  if (address == fixture->gyro_address) {
    if (reg == 0x14 && value == 0xb6) {
      fixture->gyro[0x0f] = 0;
      fixture->gyro[0x10] = 0x80;
      fixture->gyro[0x11] = 0;
    } else if (reg == 0x10) {
      /* Bit 7 is read-only one: a valid bandwidth readback is 0x87, not 7. */
      fixture->gyro[reg] = (uint8_t)(value | 0x80U);
    } else if (reg != 0x0f || !fixture->ignore_gyro_range) {
      fixture->gyro[reg] = value;
    }
    return true;
  }
  return false;
}

static void Delay(void *context, uint32_t duration)
{
  ((BusFixture *)context)->delay_total += duration;
}

static Bmi088Bus Callbacks(BusFixture *fixture)
{
  return (Bmi088Bus){.context = fixture, .read = Read, .write = Write, .delay_ms = Delay};
}

static void Put(int16_t value, uint8_t *bytes)
{
  uint16_t raw = (uint16_t)value;
  bytes[0] = (uint8_t)raw;
  bytes[1] = (uint8_t)(raw >> 8);
}

static void Sample(BusFixture *fixture, int16_t x, int16_t y, int16_t z)
{
  Put(0, fixture->acc + 0x12);
  Put(0, fixture->acc + 0x14);
  Put(5461, fixture->acc + 0x16);
  Put(x, fixture->gyro + 0x02);
  Put(y, fixture->gyro + 0x04);
  Put(z, fixture->gyro + 0x06);
}

static uint32_t Calibrate(Bmi088 *device, BusFixture *fixture, uint32_t start)
{
  Sample(fixture, 16, -8, 32);
  assert(Bmi088_StartCalibration(device, start));
  uint32_t now = start;
  for (unsigned i = 0; i < 201; ++i) {
    now += 10;
    assert(Bmi088_Poll(device, now));
  }
  assert(device->sample.calibration == BMI088_CALIBRATED);
  assert(device->sample.bias_valid && device->sample.yaw_valid);
  assert(fabsf(device->sample.bias_dps[2] - 32.0f * 500.0f / 32768.0f) < 1e-5f);
  assert(fabsf(device->sample.yaw_degrees) < 1e-5f);
  return now;
}

static void InitAndUnits(void)
{
  BusFixture fixture;
  Defaults(&fixture);
  Bmi088 device;
  Bmi088Bus bus = Callbacks(&fixture);
  assert(Bmi088_Init(&device, &bus, 0x18, 0x68, 2, 1));
  assert(fixture.delay_total == 79);
  assert(device.sample.accel_id == 0x1e && device.sample.gyro_id == 0x0f);
  Sample(&fixture, -16384, 8192, 4096);
  assert(Bmi088_Poll(&device, 100));
  assert(device.sample.gyro_dps[0] == -250.0f);
  assert(device.sample.gyro_dps[1] == 125.0f);
  assert(device.sample.gyro_dps[2] == 62.5f);
  assert(fabsf(device.sample.accel_mps2[2] - 9.80665f) < 0.001f);
  assert(!device.sample.yaw_valid && !Bmi088_ZeroYaw(&device, 100));
  uint32_t reads = fixture.reads;
  assert(!Bmi088_Poll(&device, 109) && fixture.reads == reads);
  assert(!Bmi088_GetSample(&device, 131).sample_valid);
  fixture.gyro[0x0f] = 0; /* Brownout silently restored +/-2000: reject wrong scale. */
  assert(!Bmi088_Poll(&device, 140));
  assert(!device.sample.configured && device.sample.fault == BMI088_FAULT_CONFIGURATION);

  Defaults(&fixture);
  fixture.acc[0] = 0;
  assert(!Bmi088_Init(&device, &bus, 0x18, 0x68, 2, 1));
  assert(device.sample.fault == BMI088_FAULT_ID && !device.sample.present);
  Defaults(&fixture);
  fixture.ignore_gyro_range = true;
  assert(!Bmi088_Init(&device, &bus, 0x18, 0x68, 2, 1));
  assert(device.sample.fault == BMI088_FAULT_CONFIGURATION);
  Defaults(&fixture);
  fixture.fail_write = true;
  assert(!Bmi088_Init(&device, &bus, 0x18, 0x68, 2, 1));
  assert(device.sample.write_errors == 1 && device.sample.read_errors == 0);
  assert(!Bmi088_Init(&device, &bus, 0x38, 0x68, 2, 1));
  assert(device.sample.fault == BMI088_FAULT_ARGUMENT);
}

static void BiasYawAndRecovery(void)
{
  BusFixture fixture;
  Defaults(&fixture);
  Bmi088 device;
  Bmi088Bus bus = Callbacks(&fixture);
  assert(Bmi088_Init(&device, &bus, 0x18, 0x68, 2, 1));
  uint32_t now = Calibrate(&device, &fixture, 100);
  Sample(&fixture, 16, -8, 32 + 4096);
  now += 10;
  assert(Bmi088_Poll(&device, now) && Bmi088_ZeroYaw(&device, now));
  for (unsigned i = 0; i < 100; ++i) { now += 10; assert(Bmi088_Poll(&device, now)); }
  assert(fabsf(device.sample.yaw_degrees - 62.5f) < 0.001f);
  fixture.fail_read = true;
  now += 10;
  assert(!Bmi088_Poll(&device, now));
  assert(!device.sample.yaw_valid && !device.sample.sample_valid && device.sample.read_errors == 1);
  fixture.fail_read = false;
  now += 10;
  assert(Bmi088_Poll(&device, now));
  assert(device.sample.sample_valid && !device.sample.yaw_valid); /* No invented angle through lost data. */
  assert(Bmi088_ZeroYaw(&device, now));
  now += 100;
  assert(Bmi088_Poll(&device, now));
  assert(!device.sample.yaw_valid && device.sample.discontinuities != 0);
  assert(!Bmi088_ZeroYaw(&device, now + 31));
  assert(Bmi088_ZeroYaw(&device, now));
  Put(INT16_MAX, fixture.gyro + 0x06);
  now += 10;
  assert(!Bmi088_Poll(&device, now));
  assert(device.sample.fault == BMI088_FAULT_SATURATION && !device.sample.yaw_valid);
}

static void MotionCalibrationAndWrap(void)
{
  BusFixture fixture;
  Defaults(&fixture);
  fixture.acc_address = 0x19;
  fixture.gyro_address = 0x69;
  Bmi088 device;
  Bmi088Bus bus = Callbacks(&fixture);
  assert(Bmi088_Init(&device, &bus, 0x19, 0x69, 2, -1));
  uint32_t now = UINT32_MAX - 1000U;
  now = Calibrate(&device, &fixture, now);
  Sample(&fixture, 16, -8, 32 + 4096);
  now += 10;
  assert(Bmi088_Poll(&device, now) && Bmi088_ZeroYaw(&device, now));
  for (unsigned i = 0; i < 400; ++i) { now += 10; assert(Bmi088_Poll(&device, now)); }
  assert(fabsf(device.sample.yaw_degrees - 110.0f) < 0.005f); /* -250 wrapped to +110. */
  assert(Bmi088_StartCalibration(&device, now));
  Sample(&fixture, 0, 0, 1000); /* 15.26 degrees/s must not become a bias estimate. */
  for (unsigned i = 0; i < 201; ++i) { now += 10; assert(Bmi088_Poll(&device, now)); }
  assert(device.sample.calibration == BMI088_CALIBRATING);
  assert(device.sample.calibration_samples == 0 && !device.sample.bias_valid);
  assert(device.sample.calibration_rejections >= 201);
  fixture.fail_read = true;
  now += 10000;
  assert(!Bmi088_Poll(&device, now));
  assert(device.sample.calibration == BMI088_CALIBRATION_FAILED);
}

static void QuietLookingMotionIsRejected(void)
{
  BusFixture fixture;
  Defaults(&fixture);
  Bmi088 device;
  Bmi088Bus bus = Callbacks(&fixture);
  assert(Bmi088_Init(&device, &bus, 0x18, 0x68, 2, 1));
  assert(Bmi088_StartCalibration(&device, 100));
  for (unsigned i = 0; i < 201; ++i) {
    /* Every rate is below the gross-motion threshold, but variation is too
     * large to accept a stationary bias estimate. */
    Sample(&fixture, 0, 0, (i & 1U) ? 65 : -65);
    assert(Bmi088_Poll(&device, 110 + i * 10U));
  }
  assert(device.sample.calibration == BMI088_CALIBRATING);
  assert(!device.sample.bias_valid && device.sample.calibration_rejections != 0);
  Sample(&fixture, 0, 0, 0);
  Put(0, fixture.acc + 0x16); /* Zero gravity/free fall is not a stationary car. */
  assert(Bmi088_Poll(&device, 2120));
  assert(device.sample.calibration_samples == 0);
}

int main(void)
{
  InitAndUnits();
  BiasYawAndRecovery();
  MotionCalibrationAndWrap();
  QuietLookingMotionIsRejected();
  puts("BMI088 tests passed: identity/configuration, SI conversion, stationary bias, relative yaw, sign, clock wrap, movement rejection and dropout invalidation.");
  return 0;
}
