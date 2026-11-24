#ifndef ACAR_ODOMETRY_H
#define ACAR_ODOMETRY_H
#include <stdbool.h>
#include <stdint.h>
#include "../shared/AcNavigationProtocol/src/AcNavigationProtocol.h"

/* Wheel-only local pose: initial forward is +X, initial left is +Y;
 * heading increases counterclockwise. Geometry must be measured first. */
typedef struct {
  double x_mm, y_mm, heading_rad;
  double wheel_diameter_mm, track_mm, counts_per_rev[4];
  uint32_t frame_seq, seq, time_ms;
  bool configured, valid;
} Odometry;

void Odometry_Init(Odometry *state);
bool Odometry_Configure(Odometry *state, float wheel_diameter_mm, float track_mm,
                         const float counts_per_rev[4]);
bool Odometry_Zero(Odometry *state, uint32_t now_ms);
void Odometry_Step(Odometry *state, const int16_t raw_delta[4], uint8_t valid_mask,
                    float elapsed_seconds, uint32_t now_ms);
AcNavigationPose Odometry_Snapshot(const Odometry *state, uint32_t boot_id);
#endif
