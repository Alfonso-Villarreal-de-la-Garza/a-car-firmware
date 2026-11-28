#include "../path_bench.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void CommandsAndBounds(void)
{
  const struct { const char *wire; PathBenchOperation operation; } commands[] = {
    {"PATH STATUS", PATH_BENCH_STATUS}, {"PATH CLEAR", PATH_BENCH_CLEAR},
    {"PATH START", PATH_BENCH_START}, {"PATH HB", PATH_BENCH_HEARTBEAT},
    {"PATH STOP\r\n", PATH_BENCH_STOP}, {"\t PATH ZERO  ", PATH_BENCH_ZERO}
  };
  PathBenchCommand parsed;
  for (unsigned index = 0; index < sizeof(commands) / sizeof(commands[0]); ++index) {
    assert(PathBench_Parse(commands[index].wire, &parsed));
    assert(parsed.op == commands[index].operation);
    assert(parsed.values[0] == 0 && parsed.values[1] == 0);
  }
  assert(PathBench_Parse("PATH ADD -3 +3", &parsed));
  assert(parsed.op == PATH_BENCH_ADD && parsed.values[0] == -3 && parsed.values[1] == 3);
  assert(PathBench_Parse("PATH ADD 1e-2 -.0", &parsed));
  assert(fabsf(parsed.values[0] - .01f) < 1e-8f && parsed.values[1] == 0);
  assert(PathBench_Parse("PATH CFG .02 .10", &parsed));
  assert(parsed.op == PATH_BENCH_CONFIG && parsed.values[0] == .02f && parsed.values[1] == .1f);
  assert(PathBench_Parse("PATH CFG .12 .5", &parsed));
  assert(parsed.values[0] == .12f && parsed.values[1] == .5f);
  assert(PathBench_Parse("PATH HOME -180", &parsed));
  assert(parsed.op==PATH_BENCH_HOME && parsed.values[0]==-180 && parsed.values[1]==0);
  assert(PathBench_Parse("PATH HOME +180", &parsed));
  assert(parsed.op==PATH_BENCH_HOME && parsed.values[0]==180);
  char longest[PATH_BENCH_COMMAND_BYTES];
  memset(longest, ' ', sizeof(longest));
  memcpy(longest, "PATH STATUS", 11); longest[sizeof(longest) - 1] = '\0';
  assert(PathBench_Parse(longest, &parsed));
  char too_long[PATH_BENCH_COMMAND_BYTES + 1];
  memset(too_long, ' ', sizeof(too_long));
  memcpy(too_long, "PATH STATUS", 11); too_long[sizeof(too_long) - 1] = '\0';
  assert(!PathBench_Parse(too_long, &parsed));
  assert(parsed.op == PATH_BENCH_INVALID);
}

static void MalformedInputsCannotBecomeMotion(void)
{
  const char *invalid[] = {
    "", "PATH", "path START", "PATH start", "PATH START NOW", "PATH START 0 0",
    "PATH COMMIT", "PATH ZERO NOW", "PATH CLEAR 0", "PATH STOP; START",
    "PATH ADD", "PATH ADD 1", "PATH ADD 0 0 0", "PATH ADD 3.0001 0", "PATH ADD 0 -3.01",
    "PATH ADD nan 0", "PATH ADD 0 NaN", "PATH ADD inf 0", "PATH ADD -inf 0",
    "PATH ADD 1e1000 0", "PATH ADD 1e-1000 0", "PATH ADD 0x1p0 0",
    "PATH ADD 1f 0", "PATH ADD 1,0 0", "PATH ADD ++1 0", "PATH ADD + 0",
    "PATH CFG .019 .2", "PATH CFG .1201 .2", "PATH CFG .08 .0999", "PATH CFG .08 .5001",
    "PATH CFG -0 .2", "PATH CFG .08 nan", "PATH ADD 1\n2", "PATH ADD 1\r2",
    "PATH STATUS\nPATH START", "PATH ADD 0 0\nPATH START", "PATH\vSTART",
    "ARM", "ANGLE START 90", "@C1,7", "PATH HOME", "PATH HOME 180.001",
    "PATH HOME -180.001", "PATH HOME nan", "PATH HOME inf", "PATH HOME 0 0"
  };
  for (unsigned index = 0; index < sizeof(invalid) / sizeof(invalid[0]); ++index) {
    PathBenchCommand parsed = {.op = PATH_BENCH_START, .values = {1, 2}};
    assert(!PathBench_Parse(invalid[index], &parsed));
    assert(parsed.op == PATH_BENCH_INVALID && parsed.values[0] == 0 && parsed.values[1] == 0);
  }
  PathBenchCommand parsed = {.op = PATH_BENCH_START};
  assert(!PathBench_Parse(NULL, &parsed) && parsed.op == PATH_BENCH_INVALID);
  assert(!PathBench_Parse("PATH START", NULL));
}

static PathBenchTelemetry Telemetry(void)
{
  return (PathBenchTelemetry){.time_ms = 200, .sequence = 20, .boot_id = 1,
    .frame_seq = 2, .route_revision = 3, .state = 1, .valid = true, .enabled = true,
    .point_count = 3, .segment_index = 1, .x_m = .5f, .y_m = -.1f, .yaw_deg = 10,
    .speed_mps = .08f, .turn_rad_s = .15f, .lookahead_x_m = .7f,
    .lookahead_y_m = .1f, .curvature_inv_m = .8f, .cross_track_m = -.05f,
    .progress_m = .5f, .remaining_m = .7f, .goal_distance_m = .65f,
    .left_rpm = 20, .right_rpm = 25, .speed_set_mps = .08f, .lookahead_m = .2f,
    .phase=1, .home_heading_deg=-45};
}

static void TelemetrySchemaAndBudget(void)
{
  char line[PATH_BENCH_TELEMETRY_BYTES + 64U];
  PathBenchTelemetry value = Telemetry();
  size_t length = PathBench_Format(line, sizeof(line), &value);
  assert(length && length == strlen(line) && length < PATH_BENCH_TELEMETRY_BYTES);
  assert(strstr(line, "path t=200 seq=20 boot_id=1 frame_seq=2 route_revision=3 ") == line);
  const char *required[] = {"state=1 reason=0 valid=1 enabled=1 faults=0", "point_count=3 segment_index=1",
    "x_m=0.5 y_m=-0.1", "yaw_deg=10", "speed_mps=0.08", "turn_rad_s=0.15",
    "lookahead_x_m=0.7", "lookahead_y_m=0.1", "curvature_inv_m=0.8", "cross_track_m=-0.05",
    "progress_m=0.5", "remaining_m=0.7", "goal_distance_m=0.65", "left_rpm=20", "right_rpm=25",
    "speed_set_mps=0.08", "lookahead_m=0.2", "phase=1 home_heading_deg=-45"};
  for (unsigned index = 0; index < sizeof(required) / sizeof(required[0]); ++index)
    assert(strstr(line, required[index]));
  assert(length > 2 && !strcmp(line + length - 2, "\r\n"));
  char exact[PATH_BENCH_TELEMETRY_BYTES];
  assert(PathBench_Format(exact, length + 1U, &value) == length);
  assert(!PathBench_Format(exact, length, &value) && exact[0] == '\0');
  char tiny[1] = {'!'};
  assert(!PathBench_Format(tiny, sizeof(tiny), &value) && tiny[0] == '\0');
  assert(!PathBench_Format(NULL, 1, &value));
  exact[0] = '!'; assert(!PathBench_Format(exact, 0, &value) && exact[0] == '!');
  assert(!PathBench_Format(exact, sizeof(exact), NULL) && exact[0] == '\0');

  /* Every finite binary32 magnitude and full-width epoch/counter still fits
   * the unchanged UART line bound, including signed scientific notation. */
  value = (PathBenchTelemetry){.time_ms = UINT32_MAX, .sequence = UINT32_MAX,
    .boot_id = UINT32_MAX, .frame_seq = UINT32_MAX, .route_revision = UINT32_MAX,
    .state = 4, .reason = 10, .faults = UINT32_MAX, .point_count = 32,
    .segment_index = 31, .valid = true, .enabled = true,
    .x_m = -FLT_MAX, .y_m = -FLT_MAX, .yaw_deg = -FLT_MAX, .speed_mps = -FLT_MAX,
    .turn_rad_s = -FLT_MAX, .lookahead_x_m = -FLT_MAX, .lookahead_y_m = -FLT_MAX,
    .curvature_inv_m = -FLT_MAX, .cross_track_m = -FLT_MAX, .progress_m = -FLT_MAX,
    .remaining_m = -FLT_MAX, .goal_distance_m = -FLT_MAX, .left_rpm = -FLT_MAX,
    .right_rpm = -FLT_MAX, .speed_set_mps = -FLT_MAX, .lookahead_m = -FLT_MAX,
    .phase=7, .home_heading_deg=-FLT_MAX};
  length = PathBench_Format(line, sizeof(line), &value);
  assert(length && length < PATH_BENCH_TELEMETRY_BYTES && length == strlen(line));
  printf("PATH telemetry worst finite frame: %u bytes (limit %u including NUL)\n",
         (unsigned)length, (unsigned)PATH_BENCH_TELEMETRY_BYTES);
}

static void InvalidTelemetryIsNotPublished(void)
{
  for (unsigned kind = 0; kind < 9U; ++kind) {
    PathBenchTelemetry value = Telemetry();
    if (kind == 0) value.boot_id = 0;
    if (kind == 1) value.frame_seq = 0;
    if (kind == 2) value.state = 5;
    if (kind == 3) value.reason = 11;
    if (kind == 4) value.point_count = 33;
    if (kind == 5) value.segment_index = 32;
    if (kind == 6) value.cross_track_m = NAN;
    if (kind == 7) value.phase=8;
    if (kind == 8) value.home_heading_deg=NAN;
    char line[PATH_BENCH_TELEMETRY_BYTES] = "stale";
    assert(!PathBench_Format(line, sizeof(line), &value) && line[0] == '\0');
  }
  PathBenchTelemetry value = Telemetry(); value.speed_mps = INFINITY;
  char line[PATH_BENCH_TELEMETRY_BYTES];
  assert(!PathBench_Format(line, sizeof(line), &value) && line[0] == '\0');
}

int main(void)
{
  CommandsAndBounds(); MalformedInputsCannotBecomeMotion();
  TelemetrySchemaAndBudget(); InvalidTelemetryIsNotPublished();
  puts("PATH serial grammar, bounds, isolation and telemetry budget tests passed");
  return 0;
}
