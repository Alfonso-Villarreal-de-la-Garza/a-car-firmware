#ifndef ACAR_PATH_BENCH_H
#define ACAR_PATH_BENCH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PATH_BENCH_COMMAND_BYTES 128U
#define PATH_BENCH_TELEMETRY_BYTES 768U
#define PATH_BENCH_MAX_POINTS 32U

typedef enum {
  PATH_BENCH_INVALID = 0,
  PATH_BENCH_STATUS,
  PATH_BENCH_CLEAR,
  PATH_BENCH_ADD,
  PATH_BENCH_CONFIG,
  PATH_BENCH_START,
  PATH_BENCH_HEARTBEAT,
  PATH_BENCH_STOP,
  PATH_BENCH_ZERO,
  PATH_BENCH_HOME
} PathBenchOperation;

/* ADD uses x/y in metres; CONFIG uses speed in m/s and lookahead in metres.
 * The caller owns route mutation, standstill, frame and motion permission. */
typedef struct {
  PathBenchOperation op;
  float values[2];
} PathBenchCommand;

typedef struct {
  uint32_t time_ms, sequence, boot_id, frame_seq, route_revision;
  uint32_t state, reason, faults, point_count, segment_index;
  bool valid, enabled;
  float x_m, y_m, yaw_deg, speed_mps, turn_rad_s;
  float lookahead_x_m, lookahead_y_m, curvature_inv_m, cross_track_m;
  float progress_m, remaining_m, goal_distance_m, left_rpm, right_rpm;
  float speed_set_mps, lookahead_m;
  uint32_t phase;
  float home_heading_deg;
} PathBenchTelemetry;

/* One bounded text command. A malformed command leaves *command INVALID. */
bool PathBench_Parse(const char *line, PathBenchCommand *command);

/* Produces one CRLF-terminated "path ..." line, always shorter than768 bytes
 * including its NUL. Failure clears output when capacity permits writing. */
size_t PathBench_Format(char *output, size_t capacity,
                       const PathBenchTelemetry *value);

#endif
