#ifndef ACAR_LIDAR_POSE_WITNESS_H
#define ACAR_LIDAR_POSE_WITNESS_H

#include "../shared/AcLidarProtocol/src/AcLidarProtocol.h"

#define LIDAR_POSE_WITNESS_SAMPLES 32U
#define LIDAR_POSE_WITNESS_BRACKET_MS 250U
#define LIDAR_POSE_WITNESS_TRANSLATION_MM 30U
#define LIDAR_POSE_WITNESS_ROTATION_MDEG 3000U

/* Foreground-owned original sensor poses. No interpolation, extrapolation or
 * fabricated timestamps are stored or emitted by this helper. */
typedef struct {
  AcNavigationPose samples[LIDAR_POSE_WITNESS_SAMPLES];
  unsigned count;
} LidarPoseWitnessHistory;

void LidarPoseWitness_Init(LidarPoseWitnessHistory *history);
bool LidarPoseWitness_Add(LidarPoseWitnessHistory *history,const AcNavigationPose *pose);
/* Select original poses before/start, nearest midpoint, after/end. Missing,
 * inconsistent, invalid or excessive intermediate motion yields all-zero
 * witnesses: ranges may still be viewed, but cannot enter a moving map. */
bool LidarPoseWitness_Select(const LidarPoseWitnessHistory *history,uint32_t boot_id,
    uint32_t midpoint_ms,uint32_t duration_ms,AcLidarPoseWitness out[AC_LIDAR_PARTS]);

#endif
