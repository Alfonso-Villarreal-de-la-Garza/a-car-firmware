#ifndef LIDAR_PROTOCOL_H
#define LIDAR_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t length;
  uint8_t mode;
  uint8_t type;
} LidarDescriptor;

typedef struct {
  uint8_t model;
  uint8_t firmware_minor;
  uint8_t firmware_major;
  uint8_t hardware;
  uint8_t serial[16];
} LidarInfo;

typedef struct {
  uint8_t status;
  uint16_t error_code;
} LidarHealth;

typedef struct {
  uint16_t angle_q6;
  uint16_t distance_q2;
  uint8_t quality;
  bool start;
} LidarNode;

/* Buffers for descriptors and nodes must contain at least 7 and 5 bytes,
 * respectively. All parsers leave output unchanged on failure. */
bool Lidar_ParseDescriptor(const uint8_t bytes[7], LidarDescriptor *output);
bool Lidar_ParseInfo(const uint8_t *bytes, size_t length, LidarInfo *output);
bool Lidar_ParseHealth(const uint8_t *bytes, size_t length, LidarHealth *output);

/* Validates standard SCAN framing, not measurement quality. Zero distance and
 * zero quality are valid encodings; the caller decides whether to use them. */
bool Lidar_ParseNode(const uint8_t bytes[5], LidarNode *output);

#ifdef __cplusplus
}
#endif

#endif
