#include "../TelemetryLinesJson.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// Frozen hardware response, 22 Nov 2026. These literals are copied from
// Tests/evidence/wifi_telemetry_20261122/api_first_verified.json, not generated
// by a second implementation of the formatter.
static const char measured_expected[] =
    ",\"lines\":[\"t=1132470 LF=1 A/B=0/1 err=0 | RF=0 A/B=1/1 err=0 | LB=0 A/B=0/0 err=0 | RB=0 A/B=0/0 err=0\","
    "\"control state=0 faults=0 drivers=0 valid=15 rpm_milli=0,0,0,0 duty_milli=0,0,0,0 cpr_milli=1132100,1132100,1132100,1132100 sign=1,1,1,1\","
    "\"pid t=1132470 ref_milli=0,0,0,0 ramp_milli=0,0,0,0 kp_bits=981668463,981668463,981668463,981668463 ki_bits=0,0,0,0 kd_bits=0,0,0,0\"]";

static const char boundary_expected[] =
    ",\"lines\":[\"t=4294967295 LF=-9223372036854775808 A/B=0/0 err=4294967295 | RF=9223372036854775807 A/B=0/1 err=1 | LB=-1 A/B=1/0 err=0 | RB=0 A/B=1/1 err=4294967294\","
    "\"control state=3 faults=4294967295 drivers=15 valid=15 rpm_milli=-2147483648,2147483647,-264000,264000 duty_milli=0,1000,250,800 cpr_milli=1000,1000000000,1132100,1132100 sign=-1,1,-1,1\","
    "\"pid t=4294967295 ref_milli=2147483647,-2147483648,0,-1 ramp_milli=-2147483648,2147483647,1,0 kp_bits=0,1,1065353216,2139095039 ki_bits=1,8388608,981668463,0 kd_bits=2139095039,1056964608,0,1048576000\"]";

static const char zero_expected[] =
    ",\"lines\":[\"t=0 LF=0 A/B=0/0 err=0 | RF=0 A/B=0/0 err=0 | LB=0 A/B=0/0 err=0 | RB=0 A/B=0/0 err=0\","
    "\"control state=0 faults=0 drivers=0 valid=0 rpm_milli=0,0,0,0 duty_milli=0,0,0,0 cpr_milli=1000,1000,1000,1000 sign=1,1,1,1\","
    "\"pid t=0 ref_milli=0,0,0,0 ramp_milli=0,0,0,0 kp_bits=0,0,0,0 ki_bits=0,0,0,0 kd_bits=0,0,0,0\"]";

static const char maximum_expected[] =
    ",\"lines\":[\"t=4294967295 LF=-9223372036854775808 A/B=1/1 err=4294967295 | RF=-9223372036854775808 A/B=1/1 err=4294967295 | LB=-9223372036854775808 A/B=1/1 err=4294967295 | RB=-9223372036854775808 A/B=1/1 err=4294967295\","
    "\"control state=3 faults=4294967295 drivers=15 valid=15 rpm_milli=-2147483648,-2147483648,-2147483648,-2147483648 duty_milli=1000,1000,1000,1000 cpr_milli=1000000000,1000000000,1000000000,1000000000 sign=-1,-1,-1,-1\","
    "\"pid t=4294967295 ref_milli=-2147483648,-2147483648,-2147483648,-2147483648 ramp_milli=-2147483648,-2147483648,-2147483648,-2147483648 kp_bits=2139095039,2139095039,2139095039,2139095039 ki_bits=2139095039,2139095039,2139095039,2139095039 kd_bits=2139095039,2139095039,2139095039,2139095039\"]";

static void Initialize(AcTelemetryWheel (&wheels)[4]) {
  memset(wheels, 0, sizeof(wheels));
  for (unsigned index = 0; index < 4; ++index) {
    wheels[index].wheel = (uint8_t)index;
    wheels[index].cpr_milli = 1000;
    wheels[index].sign = 1;
  }
}

static void MeasuredFixture(AcTelemetryWheel (&wheels)[4]) {
  Initialize(wheels);
  for (unsigned index = 0; index < 4; ++index) {
    wheels[index].time = 1132470;
    wheels[index].valid = 15;
    wheels[index].cpr_milli = 1132100;
    wheels[index].kp_bits = 981668463;
  }
  wheels[0].counts = 1;
  wheels[0].ab = 1;
  wheels[1].ab = 3;
}

static void BoundaryFixture(AcTelemetryWheel (&wheels)[4]) {
  Initialize(wheels);
  const int64_t counts[] = {INT64_MIN, INT64_MAX, -1, 0};
  const uint32_t errors[] = {UINT32_MAX, 1, 0, UINT32_MAX - 1};
  const int32_t rpm[] = {INT32_MIN, INT32_MAX, -264000, 264000};
  const uint16_t duty[] = {0, 1000, 250, 800};
  const uint32_t cpr[] = {1000, 1000000000, 1132100, 1132100};
  const int32_t reference[] = {INT32_MAX, INT32_MIN, 0, -1};
  const int32_t ramp[] = {INT32_MIN, INT32_MAX, 1, 0};
  // Zero, subnormal, ordinary and maximum finite positive float bit patterns
  // must remain unsigned decimal integers, without float conversion/rounding.
  const uint32_t kp[] = {0, 1, UINT32_C(0x3f800000), UINT32_C(0x7f7fffff)};
  const uint32_t ki[] = {1, UINT32_C(0x00800000), UINT32_C(0x3a83126f), 0};
  const uint32_t kd[] = {UINT32_C(0x7f7fffff), UINT32_C(0x3f000000), 0, UINT32_C(0x3e800000)};
  for (unsigned index = 0; index < 4; ++index) {
    AcTelemetryWheel &wheel = wheels[index];
    wheel.time = UINT32_MAX;
    wheel.counts = counts[index]; wheel.ab = (uint8_t)index; wheel.errors = errors[index];
    wheel.rpm_milli = rpm[index]; wheel.duty_milli = duty[index]; wheel.cpr_milli = cpr[index];
    wheel.sign = index % 2 == 0 ? -1 : 1;
    wheel.ref_milli = reference[index]; wheel.ramp_milli = ramp[index];
    wheel.kp_bits = kp[index]; wheel.ki_bits = ki[index]; wheel.kd_bits = kd[index];
    wheel.state = 3; wheel.faults = UINT32_MAX; wheel.drivers = 15; wheel.valid = 15;
    assert(AcTelemetry_Valid(&wheel));
  }
}

static void CompareLiteral(const AcTelemetryWheel (&wheels)[4], const char *expected) {
  char output[1024];
  memset(output, 0xa5, sizeof(output));
  size_t used = 0;
  assert(AcarTelemetryJson::AppendLines(output, sizeof(output), used, wheels));
  assert(strcmp(output, expected) == 0);
  assert(used == strlen(expected));
  assert(output[used] == '\0');
}

static void TestMeasuredHardwareFixture() {
  // The copied literal is self-contained for clean checkouts. If the original
  // local capture is available, also verify that it still matches the oracle.
  FILE *fixture = fopen("Tests/evidence/wifi_telemetry_20261122/api_first_verified.json", "rb");
  if (fixture != nullptr) {
    char saved[2048] = {};
    size_t length = fread(saved, 1, sizeof(saved) - 1, fixture);
    assert(!ferror(fixture));
    assert(feof(fixture));
    fclose(fixture);
    saved[length] = '\0';
    assert(strstr(saved, measured_expected) != nullptr);
  }
  AcTelemetryWheel wheels[4]; MeasuredFixture(wheels);
  CompareLiteral(wheels, measured_expected);
}

static void TestBoundaryValues() {
  AcTelemetryWheel wheels[4]; BoundaryFixture(wheels);
  CompareLiteral(wheels, boundary_expected);
  Initialize(wheels);
  CompareLiteral(wheels, zero_expected);
}

static void TestMaximumValidWidth() {
  AcTelemetryWheel wheels[4]; Initialize(wheels);
  for (unsigned index = 0; index < 4; ++index) {
    AcTelemetryWheel &wheel = wheels[index];
    wheel.time = UINT32_MAX; wheel.counts = INT64_MIN; wheel.ab = 3; wheel.errors = UINT32_MAX;
    wheel.rpm_milli = INT32_MIN; wheel.duty_milli = 1000; wheel.cpr_milli = 1000000000;
    wheel.sign = -1; wheel.ref_milli = wheel.ramp_milli = INT32_MIN;
    wheel.kp_bits = wheel.ki_bits = wheel.kd_bits = UINT32_C(0x7f7fffff);
    wheel.state = 3; wheel.faults = UINT32_MAX; wheel.drivers = wheel.valid = 15;
    assert(AcTelemetry_Valid(&wheel));
  }
  assert(strlen(maximum_expected) == 727);
  CompareLiteral(wheels, maximum_expected);
  struct {
    unsigned char before[16];
    char data[sizeof(maximum_expected)];
    unsigned char after[16];
  } exact;
  memset(&exact, 0xa5, sizeof(exact));
  size_t used = 0;
  assert(AcarTelemetryJson::AppendLines(exact.data, sizeof(exact.data), used, wheels));
  assert(used == 727 && strcmp(exact.data, maximum_expected) == 0);
  for (unsigned index = 0; index < 16; ++index) {
    assert(exact.before[index] == 0xa5 && exact.after[index] == 0xa5);
  }
  memset(&exact, 0xa5, sizeof(exact));
  used = 0;
  assert(!AcarTelemetryJson::AppendLines(exact.data, sizeof(exact.data) - 1, used, wheels));
  assert(used == 0);
  assert((unsigned char)exact.data[sizeof(exact.data) - 1] == 0xa5);
  for (unsigned index = 0; index < 16; ++index) {
    assert(exact.before[index] == 0xa5 && exact.after[index] == 0xa5);
  }
}

struct GuardedBuffer {
  unsigned char before[16];
  char data[1024];
  unsigned char after[16];
};

static void AssertGuards(const GuardedBuffer &buffer) {
  for (unsigned index = 0; index < 16; ++index) {
    assert(buffer.before[index] == 0xa5);
    assert(buffer.after[index] == 0xa5);
  }
}

static void TestEveryInsufficientCapacityAndExactFit() {
  AcTelemetryWheel wheels[4]; BoundaryFixture(wheels);
  const char prefix[] = "{\"schema\":1";
  const size_t prefix_length = sizeof(prefix) - 1;
  const size_t final_length = prefix_length + strlen(boundary_expected);
  for (size_t capacity = 0; capacity <= final_length; ++capacity) {
    GuardedBuffer output;
    memset(&output, 0xa5, sizeof(output));
    memcpy(output.data, prefix, sizeof(prefix));
    char initial[sizeof(output.data)];
    memcpy(initial, output.data, sizeof(initial));
    size_t used = prefix_length;
    assert(!AcarTelemetryJson::AppendLines(output.data, capacity, used, wheels));
    assert(used == prefix_length);
    assert(memcmp(output.data, prefix, prefix_length) == 0);
    assert(memcmp(output.data + capacity, initial + capacity, sizeof(output.data) - capacity) == 0);
    AssertGuards(output);
  }
  GuardedBuffer output;
  memset(&output, 0xa5, sizeof(output));
  memcpy(output.data, prefix, sizeof(prefix));
  size_t used = prefix_length;
  assert(AcarTelemetryJson::AppendLines(output.data, final_length + 1, used, wheels));
  assert(used == final_length);
  assert(memcmp(output.data, prefix, prefix_length) == 0);
  assert(strcmp(output.data + prefix_length, boundary_expected) == 0);
  assert(output.data[final_length] == '\0');
  for (size_t index = final_length + 1; index < sizeof(output.data); ++index) {
    assert((unsigned char)output.data[index] == 0xa5);
  }
  AssertGuards(output);
}

static void TestInvalidDestinationsAndCursor() {
  AcTelemetryWheel wheels[4]; Initialize(wheels);
  char output[1024]; memset(output, 0x5a, sizeof(output));
  size_t used = 0;
  assert(!AcarTelemetryJson::AppendLines(nullptr, sizeof(output), used, wheels) && used == 0);
  assert(!AcarTelemetryJson::AppendLines(output, sizeof(output), used, nullptr) && used == 0);
  assert(!AcarTelemetryJson::AppendLines(output, 0, used, wheels) && used == 0);
  used = sizeof(output);
  assert(!AcarTelemetryJson::AppendLines(output, sizeof(output), used, wheels) && used == sizeof(output));
  used = SIZE_MAX;
  assert(!AcarTelemetryJson::AppendLines(output, sizeof(output), used, wheels) && used == SIZE_MAX);
  for (size_t index = 0; index < sizeof(output); ++index) assert(output[index] == 0x5a);
}

int main() {
  TestMeasuredHardwareFixture();
  TestBoundaryValues();
  TestMaximumValidWidth();
  TestEveryInsufficientCapacityAndExactFit();
  TestInvalidDestinationsAndCursor();
  puts("Telemetry JSON fixture, numeric boundary and bounded-buffer tests passed");
}
