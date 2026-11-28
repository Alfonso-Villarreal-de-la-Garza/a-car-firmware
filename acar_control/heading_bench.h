#ifndef ACAR_HEADING_BENCH_H
#define ACAR_HEADING_BENCH_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ANGLE_BENCH_MAX_RUN_MS 20000U
typedef enum {
  ANGLE_INVALID, ANGLE_STATUS, ANGLE_PID, ANGLE_ZERO,
  ANGLE_START, ANGLE_HEARTBEAT, ANGLE_STOP
} AngleBenchOperation;
typedef struct { AngleBenchOperation op; float values[3]; } AngleBenchCommand;
typedef struct {
  uint32_t time_ms, state, reason, faults;
  float target_deg, yaw_deg, error_deg, rate_dps, turn_rad_s, integral_rad_s;
  float kp, ki, kd;
  bool holding, valid, enabled;
} AngleBenchTelemetry;
bool AngleBench_Parse(const char *line, AngleBenchCommand *command);
size_t AngleBench_Format(char *output, size_t capacity, const AngleBenchTelemetry *value);
#endif
