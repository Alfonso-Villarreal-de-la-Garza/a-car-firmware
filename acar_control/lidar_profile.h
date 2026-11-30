#ifndef ACAR_LIDAR_PROFILE_H
#define ACAR_LIDAR_PROFILE_H

/* Sensor capability and the motor-locked diagnostic policy are independent.
 * The timed stream is a new candidate profile, never an implicit upgrade of
 * the archived autonomous-imu or legacy L1 diagnostic images. */
#if defined(ACAR_LIDAR_DIAGNOSTIC) && !defined(ACAR_LIDAR_C1)
#error "LiDAR diagnostic policy requires LiDAR capability"
#endif
#if defined(ACAR_LIDAR_TIMED_STREAM) && \
    (!defined(ACAR_LIDAR_C1) || !defined(ACAR_AUTONOMY) || \
     !defined(ACAR_BMI088) || !defined(ACAR_MANUAL_DRIVE))
#error "Timed LiDAR mapping requires the autonomy, IMU and manual profiles"
#endif
#if defined(ACAR_LIDAR_DIAGNOSTIC) && defined(ACAR_LIDAR_TIMED_STREAM)
#error "Legacy diagnostic and timed mapping profiles must remain separate"
#endif
#if defined(ACAR_LIDAR_TIMED_STREAM) && \
    (defined(ACAR_HEADING_BENCH) || defined(ACAR_PATH_BENCH))
#error "Timed LiDAR mapping is separate from command-only motion benches"
#endif

#ifdef ACAR_LIDAR_DIAGNOSTIC
#define ACAR_LIDAR_MOTOR_LOCKED 1
#define ACAR_LIDAR_OUTPUT_POLICY "locked"
#define ACAR_LIDAR_FIRMWARE_PROFILE "LIDAR_C1_DIAGNOSTIC"
#define ACAR_LIDAR_FIRMWARE_TARGET "lidar-diagnostic"
#else
#define ACAR_LIDAR_MOTOR_LOCKED 0
#define ACAR_LIDAR_OUTPUT_POLICY "supervised"
#ifdef ACAR_LIDAR_TIMED_STREAM
#define ACAR_LIDAR_FIRMWARE_PROFILE "4DRV8874_AUTONOMOUS_LIDAR"
#define ACAR_LIDAR_FIRMWARE_TARGET "autonomous-lidar"
#endif
#endif

#ifdef ACAR_LIDAR_TIMED_STREAM
#define ACAR_LIDAR_STREAM_VERSION 2
#else
#define ACAR_LIDAR_STREAM_VERSION 1
#endif

#endif
