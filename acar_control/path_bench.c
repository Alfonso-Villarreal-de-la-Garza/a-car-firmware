#include "path_bench.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool Number(const char *text, float *value)
{
  if (!text || !*text) return false;
  /* Keep the serial grammar decimal/scientific, independent of strtof's
   * optional hex, infinity and NaN extensions. Tokens contain no whitespace. */
  for (const char *cursor = text; *cursor; ++cursor) {
    const char c = *cursor;
    if (!((c >= '0' && c <= '9') || c == '+' || c == '-' ||
          c == '.' || c == 'e' || c == 'E')) return false;
  }
  errno = 0;
  char *end;
  *value = strtof(text, &end);
  return *end == '\0' && errno != ERANGE && isfinite(*value);
}

bool PathBench_Parse(const char *line, PathBenchCommand *out)
{
  if (!out) return false;
  *out = (PathBenchCommand){0};
  if (!line) return false;
  size_t length = 0;
  while (length < PATH_BENCH_COMMAND_BYTES && line[length]) ++length;
  if (length == 0 || length >= PATH_BENCH_COMMAND_BYTES) return false;
  while (length && (line[length - 1] == '\r' || line[length - 1] == '\n')) --length;
  char copy[PATH_BENCH_COMMAND_BYTES];
  for (size_t index = 0; index < length; ++index) {
    const unsigned char c = (unsigned char)line[index];
    if ((c < 32U && c != '\t') || c >= 127U) return false;
    copy[index] = (char)c;
  }
  copy[length] = '\0';
  char *tokens[4];
  unsigned count = 0;
  char *cursor = copy;
  while (*cursor) {
    while (*cursor == ' ' || *cursor == '\t') ++cursor;
    if (!*cursor) break;
    if (count == 4U) return false;
    tokens[count++] = cursor;
    while (*cursor && *cursor != ' ' && *cursor != '\t') ++cursor;
    if (*cursor) *cursor++ = '\0';
  }
  if (count < 2U || strcmp(tokens[0], "PATH")) return false;
  PathBenchCommand command = {0};
  if (count == 2U) {
    if (!strcmp(tokens[1], "STATUS")) command.op = PATH_BENCH_STATUS;
    else if (!strcmp(tokens[1], "CLEAR")) command.op = PATH_BENCH_CLEAR;
    else if (!strcmp(tokens[1], "START")) command.op = PATH_BENCH_START;
    else if (!strcmp(tokens[1], "HB")) command.op = PATH_BENCH_HEARTBEAT;
    else if (!strcmp(tokens[1], "STOP")) command.op = PATH_BENCH_STOP;
    else if (!strcmp(tokens[1], "ZERO")) command.op = PATH_BENCH_ZERO;
  } else if (count == 3U && !strcmp(tokens[1], "HOME") &&
             Number(tokens[2], &command.values[0]) &&
             fabsf(command.values[0]) <= 180.0f) {
    command.op = PATH_BENCH_HOME;
  } else if (count == 4U && Number(tokens[2], &command.values[0]) &&
             Number(tokens[3], &command.values[1])) {
    if (!strcmp(tokens[1], "ADD") && fabsf(command.values[0]) <= 3.0f &&
        fabsf(command.values[1]) <= 3.0f) command.op = PATH_BENCH_ADD;
    else if (!strcmp(tokens[1], "CFG") && command.values[0] >= .02f &&
             command.values[0] <= .12f && command.values[1] >= .10f &&
             command.values[1] <= .50f) command.op = PATH_BENCH_CONFIG;
  }
  if (command.op == PATH_BENCH_INVALID) return false;
  *out = command;
  return true;
}

size_t PathBench_Format(char *out, size_t capacity, const PathBenchTelemetry *v)
{
  if (!out || !capacity) return 0;
  out[0] = '\0';
  if (!v || !v->boot_id || !v->frame_seq || v->state > 4U || v->reason > 10U ||
      v->point_count > PATH_BENCH_MAX_POINTS ||
      v->segment_index >= PATH_BENCH_MAX_POINTS || v->phase > 7U) return 0;
  const float values[] = {v->x_m, v->y_m, v->yaw_deg, v->speed_mps,
    v->turn_rad_s, v->lookahead_x_m, v->lookahead_y_m, v->curvature_inv_m,
    v->cross_track_m, v->progress_m, v->remaining_m, v->goal_distance_m,
    v->left_rpm, v->right_rpm, v->speed_set_mps, v->lookahead_m, v->home_heading_deg};
  for (unsigned index = 0; index < sizeof(values) / sizeof(values[0]); ++index)
    if (!isfinite(values[index])) return 0;
  const size_t limit = capacity < PATH_BENCH_TELEMETRY_BYTES ?
      capacity : PATH_BENCH_TELEMETRY_BYTES;
  const int length = snprintf(out, limit,
    "path t=%lu seq=%lu boot_id=%lu frame_seq=%lu route_revision=%lu "
    "state=%lu reason=%lu valid=%u enabled=%u faults=%lu point_count=%lu segment_index=%lu "
    "x_m=%.6g y_m=%.6g yaw_deg=%.6g speed_mps=%.6g turn_rad_s=%.6g "
    "lookahead_x_m=%.6g lookahead_y_m=%.6g curvature_inv_m=%.6g cross_track_m=%.6g "
    "progress_m=%.6g remaining_m=%.6g goal_distance_m=%.6g left_rpm=%.6g right_rpm=%.6g "
    "speed_set_mps=%.6g lookahead_m=%.6g phase=%lu home_heading_deg=%.6g\r\n",
    (unsigned long)v->time_ms, (unsigned long)v->sequence,
    (unsigned long)v->boot_id, (unsigned long)v->frame_seq,
    (unsigned long)v->route_revision, (unsigned long)v->state,
    (unsigned long)v->reason, v->valid ? 1U : 0U, v->enabled ? 1U : 0U,
    (unsigned long)v->faults, (unsigned long)v->point_count,
    (unsigned long)v->segment_index, (double)v->x_m, (double)v->y_m,
    (double)v->yaw_deg, (double)v->speed_mps, (double)v->turn_rad_s,
    (double)v->lookahead_x_m, (double)v->lookahead_y_m,
    (double)v->curvature_inv_m, (double)v->cross_track_m,
    (double)v->progress_m, (double)v->remaining_m,
    (double)v->goal_distance_m, (double)v->left_rpm, (double)v->right_rpm,
    (double)v->speed_set_mps, (double)v->lookahead_m,
    (unsigned long)v->phase, (double)v->home_heading_deg);
  if (length < 0 || (size_t)length >= limit) {
    out[0] = '\0';
    return 0;
  }
  return (size_t)length;
}
