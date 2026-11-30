#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../lidar_profile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
#ifdef ACAR_LIDAR_DIAGNOSTIC
  assert(ACAR_LIDAR_MOTOR_LOCKED == 1);
  assert(ACAR_LIDAR_STREAM_VERSION == 1);
  assert(strcmp(ACAR_LIDAR_OUTPUT_POLICY, "locked") == 0);
  assert(strcmp(ACAR_LIDAR_FIRMWARE_PROFILE, "LIDAR_C1_DIAGNOSTIC") == 0);
  assert(strcmp(ACAR_LIDAR_FIRMWARE_TARGET, "lidar-diagnostic") == 0);
#elif defined(ACAR_LIDAR_TIMED_STREAM)
  assert(ACAR_LIDAR_MOTOR_LOCKED == 0);
  assert(ACAR_LIDAR_STREAM_VERSION == 2);
  assert(strcmp(ACAR_LIDAR_OUTPUT_POLICY, "supervised") == 0);
  assert(strcmp(ACAR_LIDAR_FIRMWARE_PROFILE, "4DRV8874_AUTONOMOUS_LIDAR") == 0);
  assert(strcmp(ACAR_LIDAR_FIRMWARE_TARGET, "autonomous-lidar") == 0);
#else
  assert(ACAR_LIDAR_MOTOR_LOCKED == 0);
  assert(ACAR_LIDAR_STREAM_VERSION == 1);
#endif
  puts("lidar_profile_test: PASS");
  return 0;
}
