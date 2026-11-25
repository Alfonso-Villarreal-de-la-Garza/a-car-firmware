#include "../src/AcImuProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const char golden[] = "@I1,91,1,10,1000,10,31,2,0,90000,-1250*FE42\n";
static const char golden_limits[] =
    "@I1,4294967295,4294967295,4294967295,4294967295,30,31,2,0,-180000,500000*C158\n";
static const char golden_wrap[] = "@I1,91,2,0,0,0,31,2,0,180000,-500000*CBA2\n";
static const char golden_startup[] = "@I1,0,0,0,0,4294967295,0,0,0,0,0*D443\n";
static const char golden_invalid[] = "@I1,91,3,1,1000,4294967295,15,3,6,0,0*1524\n";

static AcImuFrame Frame(void)
{
  AcImuFrame value;
  memset(&value, 0, sizeof(value));
  value.boot_id = 91; value.origin_seq = 1; value.seq = 10;
  value.time_ms = 1000; value.age_ms = 10;
  value.flags = 31; value.calibration = 2;
  value.yaw_mdeg = 90000; value.rate_mdps = -1250;
  return value;
}

static void Same(const AcImuFrame *left, const AcImuFrame *right)
{
  assert(left->boot_id == right->boot_id && left->origin_seq == right->origin_seq &&
      left->seq == right->seq && left->time_ms == right->time_ms && left->age_ms == right->age_ms &&
      left->flags == right->flags && left->calibration == right->calibration && left->fault == right->fault &&
      left->yaw_mdeg == right->yaw_mdeg && left->rate_mdps == right->rate_mdps);
}

static size_t Wire(char out[AC_IMU_FRAME_BYTES], const char *payload)
{
  int length = snprintf(out, AC_IMU_FRAME_BYTES, "@%s*%04X\n", payload,
                       (unsigned)AcImu_Crc16(payload, strlen(payload)));
  assert(length > 0 && (size_t)length < AC_IMU_FRAME_BYTES);
  return (size_t)length;
}

static void GoldenAndLineEndings(void)
{
  assert(AcImu_Crc16("123456789", 9) == 0x29b1U);
  AcImuFrame value = Frame(), parsed;
  char wire[AC_IMU_FRAME_BYTES];
  size_t length = AcImu_Format(wire, sizeof(wire), &value);
  assert(length == sizeof(golden) - 1 && strcmp(wire, golden) == 0);
  assert(AcImu_Parse(wire, length, &parsed)); Same(&value, &parsed);
  assert(AcImu_Parse(wire, length - 1, &parsed)); Same(&value, &parsed);
  wire[length - 1] = '\r';
  assert(AcImu_Parse(wire, length, &parsed)); Same(&value, &parsed);
  wire[length] = '\n';
  assert(AcImu_Parse(wire, length + 1, &parsed)); Same(&value, &parsed);
  memcpy(wire, golden, sizeof(golden));
  wire[length - 5] = 'f'; wire[length - 4] = 'e';
  assert(AcImu_Parse(wire, length, &parsed)); Same(&value, &parsed);
}

static void ValidityDomains(void)
{
  AcImuFrame value = Frame();
  for (unsigned flags = 0; flags < 32; ++flags) {
    value.flags = (uint8_t)flags;
    assert(AcImu_Valid(&value) == (flags <= 15U || flags == 31U));
  }
  value = Frame(); value.age_ms = 0; assert(AcImu_Valid(&value));
  value.age_ms = 30; assert(AcImu_Valid(&value));
  value.age_ms = 31; assert(!AcImu_Valid(&value));
  value.age_ms = UINT32_MAX; assert(!AcImu_Valid(&value));
  for (unsigned calibration = 0; calibration <= 3; ++calibration) {
    value = Frame(); value.calibration = (uint8_t)calibration;
    assert(AcImu_Valid(&value) == (calibration == 2U));
  }
  for (unsigned fault = 1; fault <= 6; ++fault) {
    value = Frame(); value.fault = (uint8_t)fault; assert(!AcImu_Valid(&value));
  }
  value = Frame(); value.boot_id = 0; assert(!AcImu_Valid(&value));
  value = Frame(); value.origin_seq = 0; assert(!AcImu_Valid(&value));
  value = Frame(); value.yaw_mdeg = -180000; value.rate_mdps = 500000; assert(AcImu_Valid(&value));
  value.yaw_mdeg = 180000; value.rate_mdps = -500000; assert(AcImu_Valid(&value));
  value.yaw_mdeg = -180001; assert(!AcImu_Valid(&value));
  value.yaw_mdeg = 180001; assert(!AcImu_Valid(&value));
  value.yaw_mdeg = 0; value.rate_mdps = 500001; assert(!AcImu_Valid(&value));
  value.rate_mdps = -500001; assert(!AcImu_Valid(&value));
  memset(&value, 0, sizeof(value)); value.age_ms = UINT32_MAX;
  for (unsigned flags = 0; flags <= 15; ++flags) {
    value.flags = (uint8_t)flags; value.calibration = 3; value.fault = 6;
    assert(AcImu_Valid(&value));
  }
  value.flags = 32; assert(!AcImu_Valid(&value));
  value.flags = 0; value.calibration = 4; assert(!AcImu_Valid(&value));
  value.calibration = 0; value.fault = 7; assert(!AcImu_Valid(&value));
  assert(!AcImu_Valid(NULL));
}

static void WidthAndWrap(void)
{
  AcImuFrame value = Frame(), parsed;
  char wire[AC_IMU_FRAME_BYTES];
  value.boot_id = value.origin_seq = value.seq = value.time_ms = UINT32_MAX;
  value.age_ms = 30; value.yaw_mdeg = -180000; value.rate_mdps = 500000;
  size_t length = AcImu_Format(wire, sizeof(wire), &value);
  assert(length == sizeof(golden_limits) - 1 && strcmp(wire, golden_limits) == 0);
  assert(length + 1 < AC_IMU_FRAME_BYTES);
  assert(AcImu_Parse(wire, length, &parsed)); Same(&value, &parsed);
  value = Frame(); value.origin_seq = 2; value.seq = value.time_ms = value.age_ms = 0;
  value.yaw_mdeg = 180000; value.rate_mdps = -500000;
  length = AcImu_Format(wire, sizeof(wire), &value);
  assert(length == sizeof(golden_wrap) - 1 && strcmp(wire, golden_wrap) == 0);
  assert(AcImu_Parse(wire, length, &parsed)); Same(&value, &parsed);
  memset(&value, 0, sizeof(value)); value.age_ms = UINT32_MAX;
  length = AcImu_Format(wire, sizeof(wire), &value);
  assert(length == sizeof(golden_startup) - 1 && strcmp(wire, golden_startup) == 0);
  assert(AcImu_Parse(wire, length, &parsed)); Same(&value, &parsed);
}

static void BoundedFormat(void)
{
  struct Guarded { unsigned char before[16]; char data[AC_IMU_FRAME_BYTES]; unsigned char after[16]; } bounded;
  AcImuFrame value = Frame();
  value.boot_id = value.origin_seq = value.seq = value.time_ms = UINT32_MAX;
  value.age_ms = 30; value.yaw_mdeg = -180000; value.rate_mdps = 500000;
  const size_t length = sizeof(golden_limits) - 1;
  for (size_t capacity = 0; capacity <= length; ++capacity) {
    memset(&bounded, 0xa5, sizeof(bounded));
    assert(AcImu_Format(bounded.data, capacity, &value) == 0);
    for (size_t index = capacity; index < sizeof(bounded.data); ++index) {
      assert((unsigned char)bounded.data[index] == 0xa5);
    }
    for (unsigned index = 0; index < 16; ++index) {
      assert(bounded.before[index] == 0xa5 && bounded.after[index] == 0xa5);
    }
  }
  memset(&bounded, 0xa5, sizeof(bounded));
  assert(AcImu_Format(bounded.data, length + 1, &value) == length);
  assert(strcmp(bounded.data, golden_limits) == 0 && bounded.data[length] == '\0');
  assert((unsigned char)bounded.data[length + 1] == 0xa5);
  for (unsigned index = 0; index < 16; ++index) {
    assert(bounded.before[index] == 0xa5 && bounded.after[index] == 0xa5);
  }
  assert(AcImu_Format(NULL, sizeof(bounded.data), &value) == 0);
  assert(AcImu_Format(bounded.data, sizeof(bounded.data), NULL) == 0);
  value.flags = 16; assert(AcImu_Format(bounded.data, sizeof(bounded.data), &value) == 0);
}

static void CorruptionAndMalformedNumbers(void)
{
  AcImuFrame out, before; memset(&out, 0x5a, sizeof(out)); before = out;
  char wire[AC_IMU_FRAME_BYTES]; memcpy(wire, golden, sizeof(golden));
  size_t length = sizeof(golden) - 1;
  for (size_t index = 0; index < length - 1; ++index) {
    char old = wire[index]; wire[index] = (char)(old ^ 1);
    assert(!AcImu_Parse(wire, length, &out)); assert(memcmp(&out, &before, sizeof(out)) == 0);
    wire[index] = old;
  }
  for (size_t size = 0; size < length - 1; ++size) {
    assert(!AcImu_Parse(wire, size, &out)); assert(memcmp(&out, &before, sizeof(out)) == 0);
  }
  assert(!AcImu_Parse(wire, length + 1, &out));
  const char *invalid[] = {
    "I2,91,1,10,1000,10,31,2,0,90000,-1250",
    "I1,,1,10,1000,10,31,2,0,90000,-1250",
    "I1,-0,1,10,1000,10,31,2,0,90000,-1250",
    "I1,+1,1,10,1000,10,31,2,0,90000,-1250",
    "I1, 91,1,10,1000,10,31,2,0,90000,-1250",
    "I1,1.0,1,10,1000,10,31,2,0,90000,-1250",
    "I1,4294967296,1,10,1000,10,31,2,0,90000,-1250",
    "I1,91,4294967296,10,1000,10,31,2,0,90000,-1250",
    "I1,91,1,4294967296,1000,10,31,2,0,90000,-1250",
    "I1,91,1,10,4294967296,10,31,2,0,90000,-1250",
    "I1,91,1,10,1000,4294967296,31,2,0,90000,-1250",
    "I1,91,1,10,1000,10,256,2,0,90000,-1250",
    "I1,91,1,10,1000,10,31,256,0,90000,-1250",
    "I1,91,1,10,1000,10,31,2,256,90000,-1250",
    "I1,91,1,10,1000,10,16,2,0,90000,-1250",
    "I1,91,1,10,1000,10,30,2,0,90000,-1250",
    "I1,91,1,10,1000,31,31,2,0,90000,-1250",
    "I1,0,1,10,1000,10,31,2,0,90000,-1250",
    "I1,91,0,10,1000,10,31,2,0,90000,-1250",
    "I1,91,1,10,1000,10,31,3,0,90000,-1250",
    "I1,91,1,10,1000,10,31,2,1,90000,-1250",
    "I1,91,1,10,1000,10,31,2,0,180001,-1250",
    "I1,91,1,10,1000,10,31,2,0,-180001,-1250",
    "I1,91,1,10,1000,10,31,2,0,0,500001",
    "I1,91,1,10,1000,10,31,2,0,0,-500001",
    "I1,91,1,10,1000,10,31,2,0,2147483648,0",
    "I1,91,1,10,1000,10,31,2,0,-2147483649,0",
    "I1,91,1,10,1000,10,31,2,0,0,2147483648",
    "I1,91,1,10,1000,10,31,2,0,0,-2147483649",
    "I1,91,1,10,1000,10,31,2,0,+1,0",
    "I1,91,1,10,1000,10,31,2,0,-,0",
    "I1,91,1,10,1000,10,31,2,0,90000",
    "I1,91,1,10,1000,10,31,2,0,90000,-1250,0"
  };
  for (unsigned index = 0; index < sizeof(invalid) / sizeof(invalid[0]); ++index) {
    length = Wire(wire, invalid[index]);
    assert(!AcImu_Parse(wire, length, &out)); assert(memcmp(&out, &before, sizeof(out)) == 0);
  }
  memset(wire, '0', sizeof(wire));
  assert(!AcImu_Parse(wire, sizeof(wire), &out));
  assert(!AcImu_Parse(NULL, 0, &out)); assert(!AcImu_Parse(golden, sizeof(golden) - 1, NULL));
  assert(memcmp(&out, &before, sizeof(out)) == 0);
}

static void EmitFixtures(void)
{
  const char *fixtures[] = {golden, golden_limits, golden_wrap, golden_startup, golden_invalid};
  for (unsigned index = 0; index < sizeof(fixtures) / sizeof(fixtures[0]); ++index) {
    AcImuFrame frame; char encoded[AC_IMU_FRAME_BYTES];
    assert(AcImu_Parse(fixtures[index], strlen(fixtures[index]), &frame));
    assert(AcImu_Format(encoded, sizeof(encoded), &frame) == strlen(fixtures[index]));
    assert(strcmp(encoded, fixtures[index]) == 0); fputs(encoded, stdout);
  }
}

int main(int argc, char **argv)
{
  if (argc == 2 && strcmp(argv[1], "--emit-fixtures") == 0) { EmitFixtures(); return 0; }
  GoldenAndLineEndings(); ValidityDomains(); WidthAndWrap(); BoundedFormat(); CorruptionAndMalformedNumbers();
  puts("IMU protocol validity, CRC, numeric bounds and canary tests passed");
  return 0;
}
