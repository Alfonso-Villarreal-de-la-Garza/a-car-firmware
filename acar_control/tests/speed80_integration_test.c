/* Portable qualification with an ASSUMED motor plant, not hardware evidence.
 * The 400 RPM/duty nominal plant has enough authority for 264 RPM at 85%.
 * The older 300 RPM/duty assumption does not; it is retained as a sensitivity.
 * No supply sag, electrical current, wheel slip or floor friction is modeled.
 */
#include "../autonomy_motor.h"
#include "../fused_navigation.h"
#include "../xbox_home_config.h"
#include "../xbox_motion_policy.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const double pi = 3.14159265358979323846;
static const float dt = .01f;

typedef struct {
  ACarFusedNavigation nav;
  MotorSupervisor motor;
  MotorSupervisorConfig motor_config;
  double x, y, yaw, encoder_residual[4];
  float rpm[4], rpm_per_duty;
  uint32_t now, cruise_ms, final_align_ms;
  unsigned sleeps, visits;
  uint8_t wrong_feedback_mask;
  bool saw_ramp, saw_brake, saw_approach, saw_final_align;
  float peak_reference, peak_ramped, peak_rpm, peak_duty, peak_turn;
  float final_entry_speed, peak_position_x;
} Simulation;

static Simulation *current;

static void SleepOutputs(void)
{
  assert(current && current->motor.enabled);
  current->sleeps++;
}

static MotorSupervisorConfig MotorConfig(void)
{
  MotorSupervisorConfig c = {
    .ramp_rpm_per_second = 200,
    .response = {.enabled = true, .min_target_rpm = 8, .min_ramped_rpm = 5,
      .min_duty = .08f, .min_revolutions = .02f, .window_ms = 1000}
  };
  for (unsigned w = 0; w < 4; ++w) {
    c.forward_phase[w] = w == 0 || w == 2;
    c.speed[w] = (SpeedControllerConfig){
      .kp = .002f, .ki = .003f, .feedforward_gain = .003f,
      .static_feedforward = .14f, .output_limit = ACAR_XBOX_OUTPUT_LIMIT,
      .derivative_filter_seconds = .03f,
      .integral_recovery_max_target_rpm = 5,
      .integral_recovery_quiet_rpm = .1f, .integral_recovery_seconds = .2f
    };
  }
  return c;
}

static void StopMotor(Simulation *s)
{
  if (s->motor.status != MOTOR_FAULT) MotorSupervisor_Stop(&s->motor);
}

static void AssertZero(const Simulation *s)
{
  assert(!s->motor.enabled);
  assert(s->nav.command_speed_mps == 0 && s->nav.command_turn_rad_s == 0);
  for (unsigned w = 0; w < 4; ++w) {
    assert(s->nav.target_rpm[w] == 0 && s->motor.targets[w] == 0);
    assert(s->motor.ramped_target[w] == 0 && s->motor.duty[w] == 0);
  }
}

static void Plant(Simulation *s)
{
  for (unsigned w = 0; w < 4; ++w) {
    /* Assumed 14.2% breakaway, 14% running offset and 120 ms inertia.
     * Measurements used by the speed PID are ideal model RPM; fused pose
     * uses quantized 1132.1-count/revolution encoder samples below.
     */
    const float duty = s->motor.enabled ? s->motor.duty[w] : 0;
    float demand = s->rpm_per_duty * fmaxf(0, duty - .14f);
    if (fabsf(s->rpm[w]) < .02f && duty < .142f) demand = 0;
    if (s->motor.direction[w] < 0) demand = -demand;
    s->rpm[w] += (demand - s->rpm[w]) * dt / .12f;
  }
  const double scale = pi * .068 / 60;
  const double left = (s->rpm[0] + s->rpm[2]) * .5 * scale;
  const double right = (s->rpm[1] + s->rpm[3]) * .5 * scale;
  const double speed = (left + right) * .5, rate = (right - left) / .2;
  s->x += speed * cos(s->yaw + rate * dt * .5) * dt;
  s->y += speed * sin(s->yaw + rate * dt * .5) * dt;
  s->yaw = remainder(s->yaw + rate * dt, 2 * pi);
  s->peak_position_x = fmaxf(s->peak_position_x, (float)s->x);
}

static void Tick(Simulation *s, bool heartbeat, bool gyro_valid, uint8_t drivers)
{
  const PathMissionPhase previous_phase = s->nav.mission.phase;
  const float previous_speed = s->nav.command_speed_mps;
  const float previous_turn = s->nav.command_turn_rad_s;
  s->now += 10;
  Plant(s);
  current = s;
  ACarFusedNavigationInput in = {
    .now_ms = s->now, .gyro_sample_ms = s->now, .dt_s = dt,
    .encoders_valid = true, .gyro_valid = gyro_valid,
    .gyro_calibrated = gyro_valid
  };
  const double scale = pi * .068 / 60;
  in.gyro_ccw_rad_s = (float)(((s->rpm[1] + s->rpm[3]) -
      (s->rpm[0] + s->rpm[2])) * .5 * scale / .2);
  bool valid[4] = {true, true, true, true};
  float feedback[4];
  for (unsigned w = 0; w < 4; ++w) {
    s->encoder_residual[w] += s->rpm[w] * dt / 60 * 1132.1;
    const int counts = (int)trunc(s->encoder_residual[w]);
    s->encoder_residual[w] -= counts;
    in.raw_delta[w] = (int16_t)(counts * s->nav.config.encoder_sign[w]);
    feedback[w] = s->rpm[w];
  }
  /* Deliberately corrupt selected signed speed-feedback channels. Fused
   * counters remain model truth. A single-channel fault may reach the path
   * guard first; a symmetric fault isolates the response gate without yaw.
   */
  for (unsigned w = 0; w < 4; ++w)
    if (s->wrong_feedback_mask & (1U << w)) feedback[w] = -fabsf(feedback[w]);
  MotorSupervisor_Update(&s->motor, feedback, valid, drivers, s->now, dt);
  in.supervisor_ok = s->motor.faults == 0;
  in.actuator_ready = s->motor.enabled && s->now - s->motor.armed_ms >= MOTOR_WAKE_MS;
  if (heartbeat && s->nav.state == ACAR_FUSED_RUNNING)
    assert(ACarFusedNavigation_Heartbeat(&s->nav, s->now));
  (void)ACarFusedNavigation_Step(&s->nav, &in);
  if (s->nav.state == ACAR_FUSED_RUNNING) {
    if (!AutonomyMotor_ApplyXboxHome(&s->motor, &s->motor_config,
        s->nav.target_rpm, s->now, SleepOutputs))
      ACarFusedNavigation_Stop(&s->nav, ACAR_FUSED_REASON_SUPERVISOR);
  }
  if (s->nav.state != ACAR_FUSED_RUNNING) StopMotor(s);

  if (s->nav.mission.phase == PATH_MISSION_FINAL_ALIGN && !s->saw_final_align) {
    s->saw_final_align = true;
    s->final_align_ms = s->now;
    s->final_entry_speed = s->nav.measured_max_wheel_mps;
  }
  if (s->nav.mission.phase == PATH_MISSION_RETURN &&
      s->nav.command_speed_mps + .00001f < previous_speed) s->saw_brake = true;
  if (s->nav.mission.phase == PATH_MISSION_RETURN &&
      s->nav.mission.follower.remaining_m <= .4f &&
      s->nav.command_speed_mps <= ACAR_XBOX_APPROACH_SPEED_MPS + .00001f)
    s->saw_approach = true;
  if (s->nav.command_speed_mps >= ACAR_XBOX_CRUISE_SPEED_MPS - .0001f)
    s->cruise_ms += 10;
  if (previous_phase == s->nav.mission.phase &&
      s->nav.mission.phase == PATH_MISSION_RETURN &&
      s->nav.command_speed_mps > previous_speed)
    assert(s->nav.command_speed_mps - previous_speed <= ACAR_XBOX_LINEAR_ACCEL_MPS2 * dt + .00001f);
  if (previous_phase == s->nav.mission.phase &&
      (s->nav.mission.phase == PATH_MISSION_TURNAROUND ||
       s->nav.mission.phase == PATH_MISSION_FINAL_ALIGN) &&
      s->nav.command_turn_rad_s != 0)
    assert(fabsf(s->nav.command_turn_rad_s - previous_turn) <=
      ACAR_XBOX_TURN_ACCEL_RAD_S2 * dt + .00001f);
  s->visits = s->nav.mission.circuit_visited;
  for (unsigned w = 0; w < 4; ++w) {
    assert(isfinite(s->motor.duty[w]) && s->motor.duty[w] >= 0 &&
      s->motor.duty[w] <= ACAR_XBOX_OUTPUT_LIMIT + .000001f);
    assert(isfinite(s->nav.target_rpm[w]) &&
      fabsf(s->nav.target_rpm[w]) <= ACAR_XBOX_MAX_WHEEL_RPM + .0001f);
    assert(isfinite(s->motor.ramped_target[w]) &&
      fabsf(s->motor.ramped_target[w]) <= ACAR_XBOX_MAX_WHEEL_RPM + .0001f);
    if (fabsf(s->nav.target_rpm[w]) > s->motor.ramped_target[w] + .1f)
      s->saw_ramp = true;
    s->peak_reference = fmaxf(s->peak_reference, fabsf(s->nav.target_rpm[w]));
    s->peak_ramped = fmaxf(s->peak_ramped, fabsf(s->motor.ramped_target[w]));
    s->peak_rpm = fmaxf(s->peak_rpm, fabsf(s->rpm[w]));
    s->peak_duty = fmaxf(s->peak_duty, s->motor.duty[w]);
  }
  s->peak_turn = fmaxf(s->peak_turn, fabsf(s->nav.command_turn_rad_s));
  assert(fabsf(s->nav.command_turn_rad_s) <= ACAR_XBOX_TURN_RATE_RAD_S + .00001f);
}

static Simulation Ready(float gain, double x, double y, double yaw)
{
  Simulation s = {0};
  s.x = x; s.y = y; s.yaw = yaw; s.rpm_per_duty = gain;
  s.motor_config = MotorConfig();
  assert(ACarFusedNavigation_Init(&s.nav, NULL));
  MotorSupervisor_Init(&s.motor);
  assert(ACarFusedNavigation_ResetPose(&s.nav, x, y, yaw));
  for (unsigned sample = 0; sample < 60; ++sample) Tick(&s, true, true, 0);
  return s;
}

static Simulation StartLine(float distance, float gain, float final_heading)
{
  Simulation s = Ready(gain, 0, 0, 0);
  const PurePursuitConfig config = ACarXboxHomeConfig();
  assert(ACarFusedNavigation_LoadHomeReturn(&s.nav, &config,
      (PurePursuitPoint){0, 0}, (PurePursuitPoint){distance, 0}, final_heading));
  assert(ACarFusedNavigation_StartPath(&s.nav, s.now));
  return s;
}

static void RunToTerminal(Simulation *s, unsigned max_steps)
{
  for (unsigned sample = 0; sample < max_steps && s->nav.state == ACAR_FUSED_RUNNING; ++sample)
    Tick(s, true, true, 0);
  if (s->nav.state != ACAR_FUSED_COMPLETE)
    printf("speed80 failure: state%d reason%d mission%d/%d follower%d/%d xy%.5f %.5f yaw%.3f ref%.2f duty%.3f\n",
      s->nav.state, s->nav.reason, s->nav.mission.phase, s->nav.mission.reason,
      s->nav.mission.follower.state, s->nav.mission.follower.reason,
      s->nav.x_m, s->nav.y_m, s->nav.yaw_rad * 180 / pi,
      s->peak_reference, s->peak_duty);
  assert(s->nav.state == ACAR_FUSED_COMPLETE);
  assert(s->nav.mission.phase == PATH_MISSION_COMPLETE);
  AssertZero(s);
}

static void AssertArrival(const Simulation *s, float home_x, float home_y, float heading)
{
  assert(hypot(s->nav.x_m - home_x, s->nav.y_m - home_y) <= .03);
  assert(fabs(remainder(s->nav.yaw_rad - heading, 2 * pi)) <= pi / 180);
  assert(s->saw_final_align && s->now - s->final_align_ms >= 500);
  assert(s->nav.measured_max_wheel_mps <= .03f);
  assert(s->nav.mission.tracking_stationary &&
    s->now - s->nav.mission.stationary_since_ms >= 500);
  assert(s->nav.mission.heading_controller.holding);
  assert(s->nav.mission.pursuit_config.max_turn_rad_s == ACAR_XBOX_TURN_RATE_RAD_S);
  assert(s->nav.mission.pursuit_config.angular_accel_rad_s2 == ACAR_XBOX_TURN_ACCEL_RAD_S2);
  assert(s->nav.mission.heading_config.tolerance_rad <= .008726657f);
  assert(s->nav.mission.heading_config.release_tolerance_rad <= .017453303f);
  assert(PATH_MISSION_TURN_TIMEOUT_MS == 20000U);
}

static void LongAndShortLegs(void)
{
  Simulation long_leg = StartLine(12, 400, .52f);
  RunToTerminal(&long_leg, 20000);
  AssertArrival(&long_leg, 12, 0, .52f);
  assert(long_leg.peak_reference >= 263.99f && long_leg.peak_ramped >= 263.99f);
  assert(long_leg.peak_rpm > 260 && long_leg.cruise_ms >= 1000);
  assert(long_leg.saw_ramp && long_leg.saw_brake && long_leg.saw_approach);
  assert(long_leg.peak_position_x <= 12.03f);
  assert(long_leg.peak_turn > .1f && long_leg.peak_turn <= .30001f);
  printf("speed80 ASSUMED capable gain400: 12m COMPLETE, ref%.3f ramp%.3f modelRPM%.3f duty%.4f cruise%ums modelXYerror%.5fm heading%.4fdeg final-entry%.4fm/s\n",
    long_leg.peak_reference, long_leg.peak_ramped, long_leg.peak_rpm,
    long_leg.peak_duty, long_leg.cruise_ms,
    hypot(long_leg.nav.x_m - 12, long_leg.nav.y_m),
    remainder(long_leg.nav.yaw_rad - .52, 2 * pi) * 180 / pi, long_leg.final_entry_speed);

  Simulation short_leg = StartLine(.30f, 400, 0);
  RunToTerminal(&short_leg, 10000);
  AssertArrival(&short_leg, .30f, 0, 0);
  assert(short_leg.peak_reference < 100 && short_leg.cruise_ms == 0);
  assert(short_leg.peak_position_x <= .33f);
  printf("speed80 ASSUMED short .30m: COMPLETE, peakref%.3f modelXYerror%.5fm; no full-speed request\n",
    short_leg.peak_reference, hypot(short_leg.nav.x_m - .30, short_leg.nav.y_m));
}

static void CircuitTurnsAndCheckpoints(void)
{
  const PurePursuitPoint points[] = {{0, 0}, {.60f, 0}, {1.20f, .10f}, {1.80f, .30f}};
  Simulation s = Ready(400, 1.80, .30, atan2(-.30, -1.80));
  const PurePursuitConfig config = ACarXboxCircuitConfig();
  assert(ACarFusedNavigation_LoadClosedCircuit(&s.nav, &config, points, 4, 0));
  assert(ACarFusedNavigation_StartPath(&s.nav, s.now));
  RunToTerminal(&s, 40000);
  AssertArrival(&s, 0, 0, 0);
  assert(s.visits == 4 && s.nav.mission.circuit_stage == PATH_CIRCUIT_FINISHED);
  assert(s.peak_reference < 264 && s.peak_turn > .29f);
  printf("speed80 ASSUMED circuit: COMPLETE visits%u, short-leg peakref%.3f peakturn%.3f sleeps%u modelXYerror%.5fm\n",
    s.visits, s.peak_reference, s.peak_turn, s.sleeps, hypot(s.nav.x_m, s.nav.y_m));
}

static void ReachMovingReference(Simulation *s)
{
  for (unsigned sample = 0; sample < 1000 && s->peak_reference < 200; ++sample)
    Tick(s, true, true, 0);
  assert(s->nav.state == ACAR_FUSED_RUNNING && s->motor.enabled && s->peak_reference >= 200);
}

static void StopsSensorsLeaseAndResponse(void)
{
  Simulation stop = StartLine(12, 400, 0);
  ReachMovingReference(&stop);
  ACarFusedNavigation_Stop(&stop.nav, ACAR_FUSED_REASON_REQUESTED);
  StopMotor(&stop);
  assert(stop.nav.state == ACAR_FUSED_STOPPED);
  AssertZero(&stop);
  assert(!ACarFusedNavigation_Heartbeat(&stop.nav, stop.now));
  assert(!ACarFusedNavigation_StartPath(&stop.nav, stop.now));

  Simulation sensor = StartLine(12, 400, 0);
  ReachMovingReference(&sensor);
  Tick(&sensor, true, false, 0);
  assert(sensor.nav.state == ACAR_FUSED_FAULT && sensor.nav.reason == ACAR_FUSED_REASON_IMU);
  AssertZero(&sensor);

  Simulation lease = StartLine(12, 400, 0);
  ReachMovingReference(&lease);
  for (unsigned sample = 0; sample < 35 && lease.nav.state == ACAR_FUSED_RUNNING; ++sample)
    Tick(&lease, false, true, 0);
  assert(lease.nav.state == ACAR_FUSED_FAULT && lease.nav.reason == ACAR_FUSED_REASON_LEASE);
  AssertZero(&lease);
  assert(!ACarFusedNavigation_Heartbeat(&lease.nav, lease.now));
  assert(!ACarFusedNavigation_StartPath(&lease.nav, lease.now));

  Simulation driver = StartLine(12, 400, 0);
  ReachMovingReference(&driver);
  Tick(&driver, true, true, 1);
  assert(driver.nav.state == ACAR_FUSED_FAULT && driver.nav.reason == ACAR_FUSED_REASON_SUPERVISOR);
  assert(driver.motor.status == MOTOR_FAULT && (driver.motor.faults & MOTOR_FAULT_DRIVER));
  ACarFusedNavigation_Stop(&driver.nav, ACAR_FUSED_REASON_REQUESTED);
  assert(driver.nav.state == ACAR_FUSED_FAULT && (driver.motor.faults & MOTOR_FAULT_DRIVER));
  AssertZero(&driver);

  Simulation wrong = StartLine(12, 400, 0);
  ReachMovingReference(&wrong);
  wrong.wrong_feedback_mask = 1;
  for (unsigned sample = 0; sample < 230 && wrong.nav.state == ACAR_FUSED_RUNNING; ++sample)
    Tick(&wrong, true, true, 0);
  assert(wrong.nav.state == ACAR_FUSED_FAULT &&
    (wrong.nav.reason == ACAR_FUSED_REASON_SUPERVISOR || wrong.nav.reason == ACAR_FUSED_REASON_DEVIATION));
  const ACarFusedNavigationReason wrong_reason = wrong.nav.reason;
  ACarFusedNavigation_Stop(&wrong.nav, ACAR_FUSED_REASON_REQUESTED);
  assert(wrong.nav.state == ACAR_FUSED_FAULT && wrong.nav.reason == wrong_reason);
  AssertZero(&wrong);

  Simulation polarity = StartLine(12, 400, 0);
  ReachMovingReference(&polarity);
  polarity.wrong_feedback_mask = 15;
  for (unsigned sample = 0; sample < 230 && polarity.nav.state == ACAR_FUSED_RUNNING; ++sample)
    Tick(&polarity, true, true, 0);
  assert(polarity.nav.state == ACAR_FUSED_FAULT && polarity.nav.reason == ACAR_FUSED_REASON_SUPERVISOR);
  assert(polarity.motor.status == MOTOR_FAULT && (polarity.motor.faults & MOTOR_FAULT_RESPONSE));
  assert(polarity.motor.response_fault_mask == 15U);
  ACarFusedNavigation_Stop(&polarity.nav, ACAR_FUSED_REASON_REQUESTED);
  assert(polarity.nav.state == ACAR_FUSED_FAULT && (polarity.motor.faults & MOTOR_FAULT_RESPONSE));
  AssertZero(&polarity);
  printf("speed80 moving-run guards: STOP/gyro/lease/driver zero outputs; wrong-sign LF fails closed reason%d; symmetric wrong-sign response mask%u remains latched\n",
    wrong_reason, polarity.motor.response_fault_mask);
}

static void LimitedAuthoritySensitivity(void)
{
  Simulation weak = StartLine(12, 300, 0);
  RunToTerminal(&weak, 20000);
  AssertArrival(&weak, 12, 0, 0);
  assert(weak.peak_reference >= 263.99f && weak.peak_ramped >= 263.99f);
  assert(weak.peak_rpm <= 213.01f && weak.peak_duty >= .8499f);
  printf("speed80 ASSUMED limited gain300: COMPLETE, 264RPM reference but model peakRPM%.3f (213RPM authority ceiling), duty%.4f; physical264RPM capability remains unverified\n",
    weak.peak_rpm, weak.peak_duty);
}

int main(void)
{
  setvbuf(stdout, NULL, _IONBF, 0);
  LongAndShortLegs();
  CircuitTurnsAndCheckpoints();
  StopsSensorsLeaseAndResponse();
  LimitedAuthoritySensitivity();
  puts("speed80 integration: synthetic motor/supervisor/ramp/encoder/fusion/mission/heading qualification only; no physical accuracy or hardware robustness claim");
  return 0;
}
