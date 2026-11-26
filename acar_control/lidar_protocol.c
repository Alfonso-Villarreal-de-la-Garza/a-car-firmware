#include "lidar_protocol.h"

#include <string.h>

/* SLAMTEC S&C series protocol v2.8: response descriptors and standard SCAN
 * records use little-endian integers. Standard records have check bits, no CRC. */
bool Lidar_ParseDescriptor(const uint8_t bytes[7], LidarDescriptor *output)
{
  if (bytes == NULL || output == NULL || bytes[0] != 0xa5U || bytes[1] != 0x5aU) {
    return false;
  }
  uint8_t mode = (uint8_t)(bytes[5] >> 6);
  uint32_t length = (uint32_t)bytes[2] | ((uint32_t)bytes[3] << 8) |
      ((uint32_t)bytes[4] << 16) | ((uint32_t)(bytes[5] & 0x3fU) << 24);
  if (mode > 1U || length == 0U) return false;
  LidarDescriptor parsed = {.length = length, .mode = mode, .type = bytes[6]};
  *output = parsed;
  return true;
}

bool Lidar_ParseInfo(const uint8_t *bytes, size_t length, LidarInfo *output)
{
  if (bytes == NULL || output == NULL || length != 20U) return false;
  LidarInfo parsed = {
    .model = bytes[0], .firmware_minor = bytes[1],
    .firmware_major = bytes[2], .hardware = bytes[3]
  };
  memcpy(parsed.serial, bytes + 4, sizeof(parsed.serial));
  *output = parsed;
  return true;
}

bool Lidar_ParseHealth(const uint8_t *bytes, size_t length, LidarHealth *output)
{
  if (bytes == NULL || output == NULL || length != 3U || bytes[0] > 2U) {
    return false;
  }
  LidarHealth parsed = {
    .status = bytes[0],
    .error_code = (uint16_t)((uint16_t)bytes[1] | ((uint16_t)bytes[2] << 8))
  };
  *output = parsed;
  return true;
}

bool Lidar_ParseNode(const uint8_t bytes[5], LidarNode *output)
{
  if (bytes == NULL || output == NULL) return false;
  uint8_t start = bytes[0] & 1U;
  uint8_t inverse_start = (bytes[0] >> 1) & 1U;
  uint16_t angle = (uint16_t)((bytes[1] >> 1) | ((uint16_t)bytes[2] << 7));
  if (start == inverse_start || (bytes[1] & 1U) == 0U || angle >= 360U * 64U) {
    return false;
  }
  LidarNode parsed = {
    .angle_q6 = angle,
    .distance_q2 = (uint16_t)((uint16_t)bytes[3] | ((uint16_t)bytes[4] << 8)),
    .quality = (uint8_t)(bytes[0] >> 2), .start = start != 0U
  };
  *output = parsed;
  return true;
}
