/* Offline counterfactual replay of tracked 5 Hz observations. This links the
 * production controller/supervisor; it is not a motor or electrical model.
 * See tools/replay_motor_response.py for reconstruction assumptions. */
#include "../manual_config.h"
#include "../motor_supervisor.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CAPACITY 256U
#define REQUIRE(test) do { if (!(test)) { \
  fprintf(stderr, "Replay check failed at line %d: %s\n", __LINE__, #test); \
  exit(EXIT_FAILURE); } } while (0)

typedef struct {
  uint32_t original_line, t, status, faults, drivers, valid;
  int32_t count[4], rpm[4], duty[4], ref[4], ramp[4];
  uint32_t a[4], b[4], errors[4], kp[4], ki[4], kd[4];
} Observation;

typedef struct {
  uint32_t first_fault_ms, faults, high_output_ms[4];
  uint8_t response_mask;
  bool faulted, enabled;
  float maximum_duty[4], final_duty[4], progress_at_fault[4];
} Result;

static Observation observations[CAPACITY];

static float FloatBits(uint32_t bits)
{
  float result;
  _Static_assert(sizeof(result) == sizeof(bits), "32-bit float required");
  memcpy(&result, &bits, sizeof(result));
  return result;
}

static unsigned ReadObservations(const char *path)
{
  FILE *input = fopen(path, "r");
  REQUIRE(input != NULL);
  char header[1024], control[1024], pid[1024], link[1024];
  unsigned count = 0;
  while (fgets(header, sizeof(header), input) != NULL) {
    if (header[0] == '\n' || header[0] == '\r') { continue; }
    REQUIRE(count < CAPACITY);
    Observation *row = &observations[count];
    REQUIRE(sscanf(header,
        "Original line %" SCNu32 ": t=%" SCNu32
        " LF=%" SCNd32 " A/B=%" SCNu32 "/%" SCNu32 " err=%" SCNu32
        " | RF=%" SCNd32 " A/B=%" SCNu32 "/%" SCNu32 " err=%" SCNu32
        " | LB=%" SCNd32 " A/B=%" SCNu32 "/%" SCNu32 " err=%" SCNu32
        " | RB=%" SCNd32 " A/B=%" SCNu32 "/%" SCNu32 " err=%" SCNu32,
        &row->original_line, &row->t,
        &row->count[0], &row->a[0], &row->b[0], &row->errors[0],
        &row->count[1], &row->a[1], &row->b[1], &row->errors[1],
        &row->count[2], &row->a[2], &row->b[2], &row->errors[2],
        &row->count[3], &row->a[3], &row->b[3], &row->errors[3]) == 18);
    REQUIRE(fgets(control, sizeof(control), input) != NULL);
    REQUIRE(fgets(pid, sizeof(pid), input) != NULL);
    REQUIRE(fgets(link, sizeof(link), input) != NULL);
    REQUIRE(sscanf(control,
        "control state=%" SCNu32 " faults=%" SCNu32
        " drivers=%" SCNu32 " valid=%" SCNu32
        " rpm_milli=%" SCNd32 ",%" SCNd32 ",%" SCNd32 ",%" SCNd32
        " duty_milli=%" SCNd32 ",%" SCNd32 ",%" SCNd32 ",%" SCNd32,
        &row->status, &row->faults, &row->drivers, &row->valid,
        &row->rpm[0], &row->rpm[1], &row->rpm[2], &row->rpm[3],
        &row->duty[0], &row->duty[1], &row->duty[2], &row->duty[3]) == 12);
    uint32_t pid_t, link_t;
    REQUIRE(sscanf(pid,
        "pid t=%" SCNu32
        " ref_milli=%" SCNd32 ",%" SCNd32 ",%" SCNd32 ",%" SCNd32
        " ramp_milli=%" SCNd32 ",%" SCNd32 ",%" SCNd32 ",%" SCNd32
        " kp_bits=%" SCNu32 ",%" SCNu32 ",%" SCNu32 ",%" SCNu32
        " ki_bits=%" SCNu32 ",%" SCNu32 ",%" SCNu32 ",%" SCNu32
        " kd_bits=%" SCNu32 ",%" SCNu32 ",%" SCNu32 ",%" SCNu32,
        &pid_t, &row->ref[0], &row->ref[1], &row->ref[2], &row->ref[3],
        &row->ramp[0], &row->ramp[1], &row->ramp[2], &row->ramp[3],
        &row->kp[0], &row->kp[1], &row->kp[2], &row->kp[3],
        &row->ki[0], &row->ki[1], &row->ki[2], &row->ki[3],
        &row->kd[0], &row->kd[1], &row->kd[2], &row->kd[3]) == 21);
    REQUIRE(sscanf(link, "link t=%" SCNu32, &link_t) == 1);
    REQUIRE(pid_t == row->t && link_t == row->t);
    if (count != 0U) { REQUIRE(row->t > observations[count - 1U].t); }
    ++count;
  }
  REQUIRE(!ferror(input));
  REQUIRE(fclose(input) == 0);
  REQUIRE(count > 6U);
  return count;
}

static void SaveObservations(const char *path, unsigned count)
{
  FILE *output = fopen(path, "w");
  REQUIRE(output != NULL);
  fprintf(output, "original_line,t_ms,state,faults,drivers,valid");
  const char *groups[] = {"count", "rpm_milli", "duty_milli", "ref_milli", "ramp_milli"};
  const char *wheels[] = {"LF", "RF", "LB", "RB"};
  for (unsigned group = 0; group < 5; ++group) {
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
      fprintf(output, ",%s_%s", groups[group], wheels[wheel]);
    }
  }
  fputc('\n', output);
  for (unsigned index = 0; index < count; ++index) {
    const Observation *row = &observations[index];
    fprintf(output, "%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
        ",%" PRIu32 ",%" PRIu32, row->original_line, row->t, row->status,
        row->faults, row->drivers, row->valid);
    const int32_t *values[] = {row->count, row->rpm, row->duty, row->ref, row->ramp};
    for (unsigned group = 0; group < 5; ++group) {
      for (unsigned wheel = 0; wheel < 4; ++wheel) {
        fprintf(output, ",%" PRId32, values[group][wheel]);
      }
    }
    fputc('\n', output);
  }
  REQUIRE(fclose(output) == 0);
}

static bool IsFullDemand(const Observation *row)
{
  if (row->status != MOTOR_ACTIVE) { return false; }
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    if (row->ref[wheel] != 330000) { return false; }
  }
  return true;
}

static Result Replay(unsigned first, unsigned last, bool guard, FILE *trace)
{
  MotorSupervisor state;
  MotorSupervisor_Init(&state);
  MotorSupervisorConfig config = {.ramp_rpm_per_second = MANUAL_RAMP_RPM_PER_SECOND};
  config.response = (MotorResponseConfig){
    .enabled = guard, .min_target_rpm = 40, .min_ramped_rpm = 30,
    .min_duty = 0.2f, .min_revolutions = 0.1f, .window_ms = 1000
  };
  const Observation *initial = &observations[first];
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    config.speed[wheel] = (SpeedControllerConfig){
      .kp = FloatBits(initial->kp[wheel]), .ki = FloatBits(initial->ki[wheel]),
      .kd = FloatBits(initial->kd[wheel]), .feedforward_gain = MANUAL_FEEDFORWARD,
      .output_limit = 1.0f
    };
    REQUIRE(config.speed[wheel].kp == MANUAL_KP);
    REQUIRE(config.speed[wheel].ki == 0 && config.speed[wheel].kd == 0);
  }

  // A synthetic quiet prelude satisfies the public arming API. The observed
  // in-progress ramp is then seeded from the first full-demand PID snapshot.
  const float quiet[4] = {0};
  const bool valid_all[4] = {true, true, true, true};
  for (uint32_t elapsed = 0; elapsed <= 500; elapsed += 10) {
    MotorSupervisor_Update(&state, quiet, valid_all, 0,
                           initial->t - 500U + elapsed, 0.01f);
  }
  float targets[4];
  for (unsigned wheel = 0; wheel < 4; ++wheel) { targets[wheel] = initial->ref[wheel] / 1000.0f; }
  REQUIRE(MotorSupervisor_Command(&state, targets, initial->t));
  REQUIRE(MotorSupervisor_Arm(&state, &config, initial->t));
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    state.ramped_target[wheel] = initial->ramp[wheel] / 1000.0f;
  }

  Result result = {0};
  unsigned index = first;
  for (uint32_t now = initial->t + 10U; now <= observations[last].t; now += 10U) {
    while (index < last && observations[index + 1U].t <= now) { ++index; }
    const Observation *row = &observations[index];
    float rpm[4];
    bool valid[4];
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
      rpm[wheel] = row->rpm[wheel] / 1000.0f;
      valid[wheel] = (row->valid & (1U << wheel)) != 0U;
      targets[wheel] = row->ref[wheel] / 1000.0f;
    }
    // Explicit synthetic 100 ms command refresh prevents an unrelated lease
    // timeout; reference itself remains the held recorded observation.
    if (state.status != MOTOR_FAULT && (now - initial->t) % 100U == 0U) {
      REQUIRE(MotorSupervisor_Command(&state, targets, now));
    }
    MotorSupervisor_Update(&state, rpm, valid, (uint8_t)row->drivers, now, 0.01f);
    if (state.status == MOTOR_FAULT && !result.faulted) {
      result.faulted = true;
      result.first_fault_ms = now;
      for (unsigned wheel = 0; wheel < 4; ++wheel) {
        result.progress_at_fault[wheel] = state.response_revolutions[wheel];
      }
    }
    fprintf(trace, "%u,%" PRIu32 ",%" PRIu32 ",%u,%" PRIu32 ",%u",
        guard ? 1U : 0U, now, row->t, (unsigned)state.status, state.faults,
        (unsigned)state.response_fault_mask);
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
      result.maximum_duty[wheel] = fmaxf(result.maximum_duty[wheel], state.duty[wheel]);
      if (state.enabled && state.duty[wheel] >= 0.99f) { result.high_output_ms[wheel] += 10; }
      fprintf(trace, ",%.6f", (double)state.duty[wheel]);
    }
    for (unsigned wheel = 0; wheel < 4; ++wheel) { fprintf(trace, ",%.6f", (double)state.response_revolutions[wheel]); }
    fputc('\n', trace);
  }
  result.faults = state.faults;
  result.response_mask = state.response_fault_mask;
  result.enabled = state.enabled;
  for (unsigned wheel = 0; wheel < 4; ++wheel) { result.final_duty[wheel] = state.duty[wheel]; }
  return result;
}

static void PrintResult(const Result *result)
{
  printf("{\"enabled_at_end\":%s,\"faults\":%" PRIu32 ",\"response_wheel_mask\":%u,",
      result->enabled ? "true" : "false", result->faults, (unsigned)result->response_mask);
  printf("\"first_fault_ms\":");
  if (result->faulted) { printf("%" PRIu32, result->first_fault_ms); } else { printf("null"); }
  printf(",\"maximum_duty\":[%.6f,%.6f,%.6f,%.6f],",
      (double)result->maximum_duty[0], (double)result->maximum_duty[1],
      (double)result->maximum_duty[2], (double)result->maximum_duty[3]);
  printf("\"final_duty\":[%.6f,%.6f,%.6f,%.6f],",
      (double)result->final_duty[0], (double)result->final_duty[1],
      (double)result->final_duty[2], (double)result->final_duty[3]);
  printf("\"duty_at_least_99_percent_ms\":[%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "],",
      result->high_output_ms[0], result->high_output_ms[1],
      result->high_output_ms[2], result->high_output_ms[3]);
  printf("\"signed_progress_at_fault_rev\":[%.9f,%.9f,%.9f,%.9f]}",
      (double)result->progress_at_fault[0], (double)result->progress_at_fault[1],
      (double)result->progress_at_fault[2], (double)result->progress_at_fault[3]);
}

int main(int argc, char **argv)
{
  REQUIRE(argc == 4);
  unsigned count = ReadObservations(argv[1]);
  SaveObservations(argv[2], count);
  unsigned first = count, last = count, active = 0;
  uint32_t gap_min = UINT32_MAX, gap_max = 0;
  for (unsigned index = 0; index < count; ++index) {
    const Observation *row = &observations[index];
    if (row->status == MOTOR_ACTIVE) { ++active; }
    if (index != 0U) {
      uint32_t gap = row->t - observations[index - 1U].t;
      if (gap < gap_min) { gap_min = gap; }
      if (gap > gap_max) { gap_max = gap; }
    }
    if (IsFullDemand(row)) { if (first == count) { first = index; } last = index; }
  }
  REQUIRE(first < last && observations[last].t - observations[first].t > 1000U);
  for (unsigned index = first; index <= last; ++index) {
    const Observation *row = &observations[index];
    REQUIRE(IsFullDemand(row) && row->faults == 0U && row->drivers == 0U && row->valid == 15U);
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
      REQUIRE(row->errors[wheel] == 0U);
      REQUIRE(row->kp[wheel] == observations[first].kp[wheel]);
      REQUIRE(row->ki[wheel] == 0U && row->kd[wheel] == 0U);
    }
    REQUIRE(row->rpm[2] >= -5400 && row->rpm[2] <= 5400 && row->rpm[3] == 0);
  }
  FILE *trace = fopen(argv[3], "w");
  REQUIRE(trace != NULL);
  fprintf(trace, "guard_enabled,t_ms,held_observation_ms,state,faults,response_mask,duty_LF,duty_RF,duty_LB,duty_RB,progress_LF_rev,progress_RF_rev,progress_LB_rev,progress_RB_rev\n");
  Result disabled = Replay(first, last, false, trace);
  Result enabled = Replay(first, last, true, trace);
  REQUIRE(fclose(trace) == 0);

  REQUIRE(disabled.enabled && disabled.faults == 0U);
  REQUIRE(disabled.final_duty[2] == 1.0f && disabled.final_duty[3] == 1.0f);
  REQUIRE(disabled.high_output_ms[2] >= 1000U && disabled.high_output_ms[3] >= 1000U);
  REQUIRE(!enabled.enabled && enabled.faults == MOTOR_FAULT_RESPONSE && enabled.response_mask == 12U);
  REQUIRE(enabled.first_fault_ms - observations[first].t == 1010U);
  for (unsigned wheel = 0; wheel < 4; ++wheel) { REQUIRE(enabled.final_duty[wheel] == 0); }

  printf("{\"coherent_observations\":%u,\"active_observations\":%u,", count, active);
  printf("\"snapshot_gap_ms\":[%" PRIu32 ",%" PRIu32 "],", gap_min, gap_max);
  printf("\"selected_full_demand_observations\":%u,\"selected_span_ms\":[%" PRIu32 ",%" PRIu32 "],",
      last - first + 1U, observations[first].t, observations[last].t);
  printf("\"controller_config\":{\"kp\":%.9f,\"ki\":0,\"kd\":0,\"feedforward\":%.9f,\"ramp_rpm_per_second\":%.3f},",
      (double)FloatBits(observations[first].kp[0]), (double)MANUAL_FEEDFORWARD,
      (double)MANUAL_RAMP_RPM_PER_SECOND);
  printf("\"guard_disabled\":"); PrintResult(&disabled);
  printf(",\"guard_enabled\":"); PrintResult(&enabled);
  printf(",\"checks_passed\":true}\n");
  return EXIT_SUCCESS;
}
