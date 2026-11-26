#include "../lidar_protocol.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Wire layouts follow SLAMTEC S&C series protocol v2.8, figures 4-4,
 * 4-10, 4-18 and 4-21. Values exercise field boundaries and byte order. */
static void DescriptorPackets(void)
{
  const uint8_t info[] = {0xa5, 0x5a, 0x14, 0, 0, 0, 0x04};
  const uint8_t health[] = {0xa5, 0x5a, 0x03, 0, 0, 0, 0x06};
  const uint8_t scan[] = {0xa5, 0x5a, 0x05, 0, 0, 0x40, 0x81};
  LidarDescriptor parsed;
  assert(Lidar_ParseDescriptor(info, &parsed));
  assert(parsed.length == 20U && parsed.mode == 0U && parsed.type == 0x04U);
  assert(Lidar_ParseDescriptor(health, &parsed));
  assert(parsed.length == 3U && parsed.mode == 0U && parsed.type == 0x06U);
  assert(Lidar_ParseDescriptor(scan, &parsed));
  assert(parsed.length == 5U && parsed.mode == 1U && parsed.type == 0x81U);

  /* The descriptor parser is generic: callers restrict response type and size. */
  const uint8_t multibyte[] = {0xa5, 0x5a, 0x78, 0x56, 0x34, 0x52, 0xab};
  assert(Lidar_ParseDescriptor(multibyte, &parsed));
  assert(parsed.length == UINT32_C(0x12345678));
  assert(parsed.mode == 1U && parsed.type == 0xabU);
  const uint8_t maximum[] = {0xa5, 0x5a, 0xff, 0xff, 0xff, 0x7f, 0xff};
  assert(Lidar_ParseDescriptor(maximum, &parsed));
  assert(parsed.length == UINT32_C(0x3fffffff) && parsed.mode == 1U);

  memset(&parsed, 0xa6, sizeof(parsed));
  uint8_t original[sizeof(parsed)];
  memcpy(original, &parsed, sizeof(parsed));
  uint8_t bad[sizeof(scan)];
  memcpy(bad, scan, sizeof(bad));
  bad[0] = 0x5a;
  assert(!Lidar_ParseDescriptor(bad, &parsed));
  bad[0] = 0xa5; bad[1] = 0xa5;
  assert(!Lidar_ParseDescriptor(bad, &parsed));
  memcpy(bad, scan, sizeof(bad)); bad[5] = 0x80;
  assert(!Lidar_ParseDescriptor(bad, &parsed));
  bad[5] = 0xc0;
  assert(!Lidar_ParseDescriptor(bad, &parsed));
  bad[2] = 0; bad[5] = 0;
  assert(!Lidar_ParseDescriptor(bad, &parsed));
  bad[5] = 0x40;
  assert(!Lidar_ParseDescriptor(bad, &parsed));
  assert(!Lidar_ParseDescriptor(NULL, &parsed));
  assert(!Lidar_ParseDescriptor(scan, NULL));
  assert(!Lidar_ParseDescriptor(NULL, NULL));
  assert(memcmp(original, &parsed, sizeof(parsed)) == 0);
}

static void InfoPackets(void)
{
  const uint8_t info[] = {
    0x41, 0x24, 0x01, 0x02,
    0x00, 0xff, 0x7e, 0x81, 0x04, 0x05, 0x06, 0x07,
    0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
  };
  LidarInfo parsed;
  assert(Lidar_ParseInfo(info, sizeof(info), &parsed));
  assert(parsed.model == 0x41U && parsed.firmware_minor == 0x24U);
  assert(parsed.firmware_major == 1U && parsed.hardware == 2U);
  assert(memcmp(parsed.serial, info + 4, 16) == 0);

  memset(&parsed, 0xb7, sizeof(parsed));
  uint8_t original[sizeof(parsed)];
  memcpy(original, &parsed, sizeof(parsed));
  for (size_t length = 0; length < sizeof(info); ++length) {
    assert(!Lidar_ParseInfo(info, length, &parsed));
    assert(memcmp(original, &parsed, sizeof(parsed)) == 0);
  }
  assert(!Lidar_ParseInfo(info, sizeof(info) + 1U, &parsed));
  assert(!Lidar_ParseInfo(info, SIZE_MAX, &parsed));
  assert(!Lidar_ParseInfo(NULL, sizeof(info), &parsed));
  assert(!Lidar_ParseInfo(info, sizeof(info), NULL));
  assert(!Lidar_ParseInfo(NULL, 0, NULL));
  assert(memcmp(original, &parsed, sizeof(parsed)) == 0);
}

static void HealthPackets(void)
{
  uint8_t health[] = {2, 0x34, 0x12};
  LidarHealth parsed;
  assert(Lidar_ParseHealth(health, sizeof(health), &parsed));
  assert(parsed.status == 2U && parsed.error_code == 0x1234U);
  health[0] = 0; health[1] = 0; health[2] = 0;
  assert(Lidar_ParseHealth(health, sizeof(health), &parsed));
  assert(parsed.status == 0U && parsed.error_code == 0U);
  health[0] = 1; health[1] = 0xff; health[2] = 0xff;
  assert(Lidar_ParseHealth(health, sizeof(health), &parsed));
  assert(parsed.status == 1U && parsed.error_code == UINT16_MAX);

  memset(&parsed, 0xc8, sizeof(parsed));
  uint8_t original[sizeof(parsed)];
  memcpy(original, &parsed, sizeof(parsed));
  for (size_t length = 0; length < sizeof(health); ++length) {
    assert(!Lidar_ParseHealth(health, length, &parsed));
    assert(memcmp(original, &parsed, sizeof(parsed)) == 0);
  }
  assert(!Lidar_ParseHealth(health, sizeof(health) + 1U, &parsed));
  assert(!Lidar_ParseHealth(health, SIZE_MAX, &parsed));
  health[0] = 3;
  assert(!Lidar_ParseHealth(health, sizeof(health), &parsed));
  health[0] = 0xff;
  assert(!Lidar_ParseHealth(health, sizeof(health), &parsed));
  assert(!Lidar_ParseHealth(NULL, sizeof(health), &parsed));
  assert(!Lidar_ParseHealth(health, sizeof(health), NULL));
  assert(!Lidar_ParseHealth(NULL, 0, NULL));
  assert(memcmp(original, &parsed, sizeof(parsed)) == 0);
}

static void MeasurementPackets(void)
{
  /* 45 degrees, 1234.25 mm, quality 63, start of revolution. */
  const uint8_t sample[] = {0xfd, 0x81, 0x16, 0x49, 0x13};
  LidarNode parsed;
  assert(Lidar_ParseNode(sample, &parsed));
  assert(parsed.start && parsed.quality == 63U);
  assert(parsed.angle_q6 == 2880U && parsed.distance_q2 == 4937U);

  /* Zero distance means invalid range, but remains a correctly framed record. */
  const uint8_t zero[] = {0x02, 0x01, 0x00, 0x00, 0x00};
  assert(Lidar_ParseNode(zero, &parsed));
  assert(!parsed.start && parsed.quality == 0U);
  assert(parsed.angle_q6 == 0U && parsed.distance_q2 == 0U);
  const uint8_t maximum[] = {0xfe, 0xff, 0xb3, 0xff, 0xff};
  assert(Lidar_ParseNode(maximum, &parsed));
  assert(!parsed.start && parsed.quality == 63U);
  assert(parsed.angle_q6 == 23039U && parsed.distance_q2 == UINT16_MAX);

  memset(&parsed, 0xd9, sizeof(parsed));
  uint8_t original[sizeof(parsed)];
  memcpy(original, &parsed, sizeof(parsed));
  uint8_t bad[sizeof(sample)];
  memcpy(bad, sample, sizeof(bad)); bad[0] = 0xfc;
  assert(!Lidar_ParseNode(bad, &parsed)); // S and its inverse both zero.
  bad[0] = 0xff;
  assert(!Lidar_ParseNode(bad, &parsed)); // Both one.
  memcpy(bad, sample, sizeof(bad)); bad[1] &= 0xfeU;
  assert(!Lidar_ParseNode(bad, &parsed)); // Constant angle check bit cleared.
  memcpy(bad, sample, sizeof(bad)); bad[1] = 1; bad[2] = 0xb4;
  assert(!Lidar_ParseNode(bad, &parsed)); // Exactly 360 degrees.
  bad[1] = 0xff; bad[2] = 0xff;
  assert(!Lidar_ParseNode(bad, &parsed)); // Largest encoded angle.
  assert(!Lidar_ParseNode(NULL, &parsed));
  assert(!Lidar_ParseNode(sample, NULL));
  assert(!Lidar_ParseNode(NULL, NULL));
  assert(memcmp(original, &parsed, sizeof(parsed)) == 0);
}

int main(void)
{
  DescriptorPackets();
  InfoPackets();
  HealthPackets();
  MeasurementPackets();
  puts("lidar_protocol_test: PASS");
  return 0;
}
