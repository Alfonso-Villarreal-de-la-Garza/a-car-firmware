#include "main.h"
#include "control_lock.h"
#include "lidar_profile.h"
#if defined(ACAR_LIDAR_C1) && !defined(ACAR_LIDAR_DIAGNOSTIC) && !defined(ACAR_LIDAR_TIMED_STREAM)
#error "LiDAR capability needs an explicit supported firmware profile"
#endif
#include "encoder_format.h"
#include "encoders_stm32.h"
#include "motor_output_stm32.h"
#include "motor_supervisor.h"
#include "motor_diagnostics.h"
#include "odometry.h"
#ifdef ACAR_AUTONOMY
#include "fused_navigation.h"
#include "remote_control.h"
#include "route_store.h"
#include "xbox_route.h"
#include "xbox_home_config.h"
#include "../shared/AcRouteProtocol/src/AcRouteProtocol.h"
#include "autonomy_motor.h"
#include "pcb_autonomy_guard.h"
#endif
#ifdef ACAR_HEADING_BENCH
#include "autonomy_motor.h"
#include "heading_bench.h"
#endif
#ifdef ACAR_PATH_BENCH
#include "path_bench.h"
#endif
#include "vehicle_geometry.h"
#include "control_profile.h"
#include "rear_pair.h"
#include "pcb_diagnostic_guard.h"
#ifdef ACAR_BMI088
#include "imu_stm32.h"
#endif
#ifdef ACAR_LIDAR_C1
#include "lidar_probe.h"
#include "lidar_uart_stm32.h"
#ifdef ACAR_LIDAR_TIMED_STREAM
#include "lidar_pose_witness.h"
#include "lidar_radio_lease.h"
static LidarRadioLease lidar_radio_lease;
static LidarPoseWitnessHistory lidar_pose_history;
static AcLidarCloud lidar_radio_cloud;
static bool lidar_radio_pending;
static bool lidar_radio_pose_pending;
static uint32_t lidar_radio_since, lidar_radio_last_cloud, lidar_radio_last_status;
#endif
#endif
#ifdef ACAR_MANUAL_DRIVE
#include "manual_config.h"
#include "manual_drive.h"
#include "manual_uart_stm32.h"
#endif

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define COMMAND_BYTES 192U
#define RX_QUEUE_SIZE 8U

#if defined(ACAR_PATH_BENCH)
#define FIRMWARE_PROFILE "4DRV8874_PURE_PURSUIT_BENCH"
#define FIRMWARE_TARGET "pure-pursuit-bench"
#define ACAR_PCB4_PROFILE 1
#elif defined(ACAR_HEADING_BENCH)
#define FIRMWARE_PROFILE "4DRV8874_HEADING_BENCH"
#define FIRMWARE_TARGET "heading-bench"
#define ACAR_PCB4_PROFILE 1
#elif defined(ACAR_LIDAR_DIAGNOSTIC) || defined(ACAR_LIDAR_TIMED_STREAM)
#define FIRMWARE_PROFILE ACAR_LIDAR_FIRMWARE_PROFILE
#define FIRMWARE_TARGET ACAR_LIDAR_FIRMWARE_TARGET
#define ACAR_PCB4_PROFILE 1
#elif defined(ACAR_AUTONOMY)
#define FIRMWARE_PROFILE "4DRV8874_AUTONOMOUS_IMU"
#define FIRMWARE_TARGET "autonomous-imu"
#define ACAR_PCB4_PROFILE 1
#elif defined(ACAR_BMI088)
#define FIRMWARE_PROFILE "4DRV8874_MANUAL_IMU"
#define FIRMWARE_TARGET "manual-imu"
#define ACAR_PCB4_PROFILE 1
#elif defined(ACAR_MANUAL_DRIVE)
#define FIRMWARE_PROFILE "4DRV8874_MANUAL"
#define FIRMWARE_TARGET "manual-control"
#define ACAR_PCB4_PROFILE 1
#elif defined(ACAR_DRV8871_BENCH)
#define FIRMWARE_PROFILE "DRV8871_BENCH"
#define FIRMWARE_TARGET "drv8871-bench"
#elif defined(ACAR_DRV8871_THREE)
#define FIRMWARE_PROFILE "DRV8871_THREE"
#define FIRMWARE_TARGET "drv8871-three"
#elif defined(ACAR_DRV8871_REAR_PAIR)
#define FIRMWARE_PROFILE "DRV8871_REAR_PAIR"
#define FIRMWARE_TARGET "drv8871-rear-pair"
#else
#define FIRMWARE_PROFILE "4DRV8874"
#define FIRMWARE_TARGET "motor-control"
#define ACAR_PCB4_PROFILE 1
#endif

#ifndef ACAR_BUILD_GIT_REVISION
#define ACAR_BUILD_GIT_REVISION "unknown"
#endif
#ifndef ACAR_BUILD_GIT_DIRTY
#define ACAR_BUILD_GIT_DIRTY "unknown"
#endif
#ifndef ACAR_BUILD_SOURCE_SHA256
#define ACAR_BUILD_SOURCE_SHA256 "unknown"
#endif

static UART_HandleTypeDef uart = {.Instance = USART3};
static MotorSupervisor supervisor;
static MotorDiagnostics diagnostics;
static Odometry odometry;
static const float odometry_cpr[4] = ACAR_ODOMETRY_CPR;
#ifdef ACAR_MANUAL_DRIVE
#define NAVIGATION_RELAY_SIZE 8U
static AcNavigationCapture navigation_relay[NAVIGATION_RELAY_SIZE];
static unsigned navigation_head, navigation_tail;
static uint32_t navigation_relay_dropped;
#ifndef ACAR_AUTONOMY
static uint32_t navigation_session,navigation_sequence;
static bool navigation_have_sequence;
#endif
#endif
static MotorSupervisorConfig configuration = {.ramp_rpm_per_second = 200.0f};
static float counts_per_revolution[4] = ACAR_ODOMETRY_CPR;
static int8_t encoder_sign[4] = {1, 1, 1, 1};
static uint8_t configured_wheels;
static uint8_t rx_byte;
static char rx_line[COMMAND_BYTES];
static unsigned rx_used;
static bool rx_overflow;
static volatile char rx_queue[RX_QUEUE_SIZE][COMMAND_BYTES];
static volatile unsigned rx_head;
static volatile unsigned rx_tail;
static volatile bool rx_fault;
static volatile bool ready;
static volatile bool rx_restart;
static volatile uint32_t uart_error_count;
static volatile uint32_t uart_isr_bits;
static volatile uint32_t uart_rearm_failures;
static volatile uint32_t tick_max_cycles;
static bool hardware_awake;
static uint32_t previous_cycles;
static volatile uint32_t sample_ms;
#ifdef ACAR_BMI088
static char tx_line[3072];
#else
static char tx_line[1536];
#endif
static char identity_line[384];
_Static_assert(sizeof(FIRMWARE_PROFILE) + sizeof(FIRMWARE_TARGET) +
               sizeof(ACAR_BUILD_GIT_REVISION) + sizeof(ACAR_BUILD_GIT_DIRTY) +
               sizeof(ACAR_BUILD_SOURCE_SHA256) + 180U <= sizeof(identity_line),
               "Firmware identity exceeds its UART buffer");
static char reply[48];
static bool reply_pending;
static const char *labels[] = {"LF", "RF", "LB", "RB"};
#ifdef ACAR_MANUAL_DRIVE
static ManualDrive manual;
static MotorSupervisorConfig manual_configuration;
static float usb_counts_per_revolution[4] = ACAR_ODOMETRY_CPR;
static int8_t usb_encoder_sign[4] = {1, 1, 1, 1};
#endif
#ifdef ACAR_AUTONOMY
static ACarFusedNavigation fused;
static RemoteControlServer remote_control;
static AcControlAck remote_ack;
static bool remote_ack_present, gyro_ready;
static float gyro_ccw_rad_s;
static uint32_t gyro_sample_ms, remote_ack_ms, remote_ack_sent_ms;
static uint32_t fused_frame = 1U, fused_sequence;
static uint32_t xbox_guard_ms, xbox_guard_session;
static bool xbox_guard_valid;
static RouteStore route;
static uint32_t route_local_revision=1U;
static uint32_t path_owner; /* 0 none, 1 GUI lease, 2 Xbox guarded input. */
static MotorSupervisorConfig autonomy_configuration;
static XboxRoute taught_route;
static bool controller_route_active,controller_route_pending;
static XboxRouteGuard controller_guard;
static uint32_t controller_pending_ms;
static bool controller_calibration_pending;
static bool controller_calibration_apply_zero;
static uint32_t controller_calibration_ms;
static AcNavigationCapture controller_capture_reply;
static bool controller_capture_pending;
#ifdef ACAR_HEADING_BENCH
static bool heading_status_requested;
#endif
#ifdef ACAR_PATH_BENCH
static bool path_status_requested;
#endif
#endif

static void BoardLed_Init(void)
{
#if !defined(ACAR_DRV8871_BENCH) && !defined(ACAR_DRV8871_THREE) && !defined(ACAR_DRV8871_REAR_PAIR)
  /* PCB1 LED1: PG2/CN8-14 -> R27 -> LED -> GND. LED2 belongs to ESP32. */
  __HAL_RCC_GPIOG_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_SET);
  GPIO_InitTypeDef led = {
    .Pin = GPIO_PIN_2, .Mode = GPIO_MODE_OUTPUT_PP,
    .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW
  };
  HAL_GPIO_Init(GPIOG, &led);
#endif
}

static uint32_t Lock(void)
{
  return ControlLock_Enter();
}

static void Unlock(uint32_t previous)
{
  ControlLock_Exit(previous);
}

static long RpmMilli(float rpm);

/* Capture before stop/fault paths zero the controller state. Call with the
 * short control lock held, or from SysTick; no formatting or I/O occurs here. */
static MotorDiagnosticEvent DiagnosticContext(uint8_t source, uint32_t now)
{
  MotorDiagnosticEvent event = {.timestamp_ms = now, .source = source};
#ifdef ACAR_MANUAL_DRIVE
  event.manual_reason = (uint8_t)manual.reason;
#endif
  event.faults = supervisor.faults;
  event.drivers = supervisor.driver_fault_mask;
  event.no_response = supervisor.response_fault_mask;
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    bool fresh = now - encoder_readings[wheel].sample_ms <= 50U;
    if (ControlProfile_EncoderEnabled(wheel) &&
        (!encoder_readings[wheel].valid || !fresh || !isfinite(encoder_readings[wheel].rpm))) {
      event.bad_feedback |= (uint8_t)(1U << wheel);
    }
    event.ref_milli[wheel] = isfinite(supervisor.targets[wheel]) ?
        (int32_t)RpmMilli(supervisor.targets[wheel]) : 0;
    event.rpm_milli[wheel] = isfinite(encoder_readings[wheel].rpm) ?
        (int32_t)RpmMilli(encoder_readings[wheel].rpm) : 0;
    float duty = isfinite(supervisor.duty[wheel]) ? supervisor.duty[wheel] : 0.0f;
    event.duty_milli[wheel] = (uint16_t)(fminf(1.0f, fmaxf(0.0f, duty)) * 1000.0f);
  }
  return event;
}

static void FinishDiagnostic(MotorDiagnosticEvent *event)
{
  event->faults = supervisor.faults;
  event->drivers = supervisor.driver_fault_mask;
  event->no_response = supervisor.response_fault_mask;
#ifdef ACAR_MANUAL_DRIVE
  event->manual_reason = (uint8_t)manual.reason;
#endif
  (void)MotorDiagnostics_Record(&diagnostics, event);
}

static void RecordDiagnostic(uint8_t source)
{
  uint32_t mask = Lock();
  MotorDiagnosticEvent event = DiagnosticContext(source, HAL_GetTick());
  FinishDiagnostic(&event);
  Unlock(mask);
}

static AcDiagnostic DiagnosticSnapshot(uint32_t now)
{
  uint32_t mask = Lock();
  AcDiagnostic record = MotorDiagnostics_Snapshot(&diagnostics);
  record.live_drivers = supervisor.live_driver_fault_mask;
  record.current_valid = supervisor.live_feedback_valid_mask;
  if (now - supervisor.last_update_ms > 50U) { record.current_valid = 0; }
  record.recovery_ready = MotorSupervisor_RecoveryReady(&supervisor, now) ? 1U : 0U;
  Unlock(mask);
  return record;
}

static void StopSupervisorPreservingFault(void)
{
  /* STOP removes motion permission, but a latched fault needs the explicit
   * standstill/driver-clear recovery path before another arm is allowed. */
  if (supervisor.status != MOTOR_FAULT) { MotorSupervisor_Stop(&supervisor); }
}

static void Stop(void)
{
#ifdef ACAR_AUTONOMY
  ACarFusedNavigation_Stop(&fused, ACAR_FUSED_REASON_REQUESTED);
  xbox_guard_valid = false;
  path_owner=0;
  controller_route_active=controller_route_pending=false;XboxRouteGuard_Stop(&controller_guard);
  controller_calibration_pending=false;
#endif
  RecordDiagnostic(AC_DIAG_SOURCE_NONE);
  MotorOutput_Sleep();
  hardware_awake = false;
  StopSupervisorPreservingFault();
#ifdef ACAR_MANUAL_DRIVE
  ManualDrive_UsbStop(&manual);
  if (supervisor.status == MOTOR_FAULT) {
    manual.state = AC_MANUAL_FAULT;
    manual.reason = AC_MANUAL_REASON_FAULT;
  }
  ManualUart_Discard();
  rx_tail = rx_head;
  memcpy(counts_per_revolution, usb_counts_per_revolution, sizeof(counts_per_revolution));
  memcpy(encoder_sign, usb_encoder_sign, sizeof(encoder_sign));
#endif
}

static AcNavigationPose NavigationPose(uint32_t now)
{
  uint32_t mask = Lock();
  AcNavigationPose pose = Odometry_Snapshot(&odometry, diagnostics.record.boot_id);
#ifdef ACAR_AUTONOMY
  pose.frame_seq = fused_frame; pose.seq = fused_sequence; pose.time_ms = fused.last_update_ms;
  pose.valid = fused.valid && diagnostics.record.boot_id != 0U ? 1U : 0U;
  pose.x_mm = (int32_t)lround(fused.x_m * 1000.0); pose.y_mm = (int32_t)lround(fused.y_m * 1000.0);
  pose.heading_mdeg = (int32_t)lround(fused.yaw_rad * 180000.0 / 3.141592653589793);
#endif
  if (now - pose.time_ms > 50U) { pose.valid = 0; }
  Unlock(mask);
  return pose;
}

#ifdef ACAR_AUTONOMY
static bool AutonomyQuiet(uint32_t now)
{
  if (supervisor.enabled || supervisor.status != MOTOR_DISARMED || manual.authorized ||
      !supervisor.tracking_standstill || now - supervisor.standstill_since_ms < MOTOR_STANDSTILL_MS ||
      now - supervisor.last_update_ms > 50U || supervisor.faults != 0U) return false;
  for (unsigned w=0; w<4; ++w) if (!encoder_readings[w].valid ||
      now - encoder_readings[w].sample_ms > 50U || fabsf(encoder_readings[w].rpm) > 2.0f) return false;
  return true;
}
static bool AutonomyXboxGuard(uint32_t now)
{
  return xbox_guard_valid && xbox_guard_session == manual.session &&
      !manual.usb_owner && now - xbox_guard_ms < (fused.state==ACAR_FUSED_RUNNING?150U:300U);
}
static bool ControllerAutoGuard(uint32_t now)
{
  return !manual.usb_owner&&XboxRouteGuard_Fresh(&controller_guard,manual.session,now);
}
static void AutonomyHalt(ACarFusedNavigationReason reason)
{
  path_owner=0;
  controller_route_active=controller_route_pending=false;XboxRouteGuard_Stop(&controller_guard);
  ACarFusedNavigation_Stop(&fused, reason);
  MotorOutput_Sleep(); hardware_awake=false; StopSupervisorPreservingFault();
  manual.authorized=false; manual.full_power=false; manual.have_input=false;
  memset(manual.requested,0,sizeof(manual.requested));
  manual.state=supervisor.status==MOTOR_FAULT?AC_MANUAL_FAULT:AC_MANUAL_DISARMED;
  manual.reason=supervisor.status==MOTOR_FAULT?AC_MANUAL_REASON_FAULT:AC_MANUAL_REASON_STOPPED;
}
static void HeadingBenchSleep(void)
{
  MotorOutput_Sleep(); hardware_awake=false;
}
static uint32_t RouteCarSession(void)
{
#ifdef ACAR_PATH_BENCH
  return 1U; /* Private USB profile; radio UART is never initialized. */
#else
  return manual.session;
#endif
}
static bool RouteReady(void)
{
  return route.committed&&RouteStore_Current(&route,RouteCarSession(),
      diagnostics.record.boot_id,fused_frame)&&route.count>=2;
}
static void InvalidatePreparedRoute(void)
{
  RouteStore_Reset(&route);
  if(++route_local_revision==0)route_local_revision=1;
}
static void InvalidateRoute(void)
{
  InvalidatePreparedRoute();XboxRoute_Clear(&taught_route,diagnostics.record.boot_id,fused_frame);
}
static AcRouteMeta TaughtRouteSnapshot(void)
{
  if(!taught_route.revision||taught_route.boot_id!=diagnostics.record.boot_id||taught_route.frame_seq!=fused_frame)
    XboxRoute_Clear(&taught_route,diagnostics.record.boot_id,fused_frame);
  AcRouteMeta meta={.boot_id=diagnostics.record.boot_id,.frame_seq=fused_frame,
    .car_session=manual.session,.revision=taught_route.revision,.seq=fused_sequence,
    .time_ms=fused.last_update_ms,.count=taught_route.count,
    .home_heading_mdeg=taught_route.count?taught_route.home_heading_mdeg:0,
    .flags=taught_route.count?AC_ROUTE_HOME_VALID:0};
  meta.checksum32=AcRoute_ChecksumBegin(&meta);
  for(unsigned i=0;i<taught_route.count;i++)meta.checksum32=AcRoute_ChecksumPoint(meta.checksum32,
      (int32_t)lroundf(taught_route.points[i].x_m*1000),(int32_t)lroundf(taught_route.points[i].y_m*1000));
  return meta;
}
static AcRouteChunk TaughtRouteChunk(const AcRouteMeta *meta,unsigned part)
{
  AcRouteChunk chunk={.boot_id=meta->boot_id,.frame_seq=meta->frame_seq,
    .car_session=meta->car_session,.revision=meta->revision,.part_index=part,
    .part_count=(meta->count+7U)/8U,.point_offset=part*8U};
  chunk.point_count=meta->count-chunk.point_offset;if(chunk.point_count>8U)chunk.point_count=8U;
  for(unsigned i=0;i<chunk.point_count;i++){
    chunk.x_mm[i]=(int32_t)lroundf(taught_route.points[chunk.point_offset+i].x_m*1000);
    chunk.y_mm[i]=(int32_t)lroundf(taught_route.points[chunk.point_offset+i].y_m*1000);
  }
  return chunk;
}
static void PrepareAutonomyConfiguration(float output_limit)
{
  autonomy_configuration=manual_configuration;
  autonomy_configuration.response=(MotorResponseConfig){.enabled=true,
    .min_target_rpm=8,.min_ramped_rpm=5,.min_duty=.08f,.min_revolutions=.02f,.window_ms=1000U};
  for(unsigned w=0;w<4;w++){
    autonomy_configuration.speed[w].output_limit=fminf(autonomy_configuration.speed[w].output_limit,output_limit);
    counts_per_revolution[w]=odometry_cpr[w];
    encoder_sign[w]=autonomy_configuration.forward_phase[w]?-1:1;
  }
}
static bool LoadRouteMission(void)
{
  if(!RouteReady())return false;
  PurePursuitConfig config=PurePursuitConfig_Default();
  config.cruise_speed_mps=(float)route.speed_mm_s*.001f;
  config.lookahead_m=(float)route.lookahead_mm*.001f;
  config.track_m=fused.config.track_mm*.001f;
  config.wheel_diameter_m=fused.config.wheel_diameter_mm*.001f;
  config.max_wheel_rpm=fused.config.max_target_rpm;
  config.max_turn_rad_s=fused.config.max_turn_rad_s;
  return ACarFusedNavigation_LoadPath(&fused,&config,route.points,route.count,
      (float)route.home_heading_mdeg*3.14159265358979323846f/180000.0f);
}
static bool StartRoute(uint32_t now,uint32_t owner)
{
  if(!AutonomyQuiet(now)||fused.state==ACAR_FUSED_RUNNING||!RouteReady()||!LoadRouteMission()||
      !ACarFusedNavigation_StartPath(&fused,now))return false;
  PrepareAutonomyConfiguration(ACAR_AUTONOMY_LEGACY_OUTPUT_LIMIT);path_owner=owner;
  manual.authorized=false;manual.full_power=false;manual.have_input=false;
  memset(manual.requested,0,sizeof(manual.requested));
  return true;
}
static bool StartControllerCircuit(uint32_t now)
{
  if(!AutonomyQuiet(now)||!ControllerAutoGuard(now)||controller_calibration_pending||
      !XboxRoute_Current(&taught_route,diagnostics.record.boot_id,fused_frame)||taught_route.count<2)
    return false;
  if(fused.state==ACAR_FUSED_FAULT&&!ACarFusedNavigation_RecoverLease(&fused,now))return false;
  PurePursuitConfig config=ACarXboxCircuitConfig();
  config.track_m=fused.config.track_mm*.001f;config.wheel_diameter_m=fused.config.wheel_diameter_mm*.001f;
  config.max_turn_rad_s=fminf(fused.config.max_turn_rad_s,ACAR_XBOX_TURN_RATE_RAD_S);
  if(!ACarFusedNavigation_LoadClosedCircuit(&fused,&config,taught_route.points,taught_route.count,
      taught_route.home_heading_mdeg*3.14159265358979323846f/180000)||
      !ACarFusedNavigation_StartPath(&fused,now))return false;
  RouteStore_Reset(&route);route.boot_id=diagnostics.record.boot_id;route.frame_seq=fused_frame;
  route.car_session=manual.session;route.token=taught_route.revision;
  route.count=route.expected_count=taught_route.count;
  route.speed_mm_s=(uint32_t)lroundf(config.cruise_speed_mps*1000);route.lookahead_mm=200;
  route.home_heading_mdeg=taught_route.home_heading_mdeg;
  route.config_set=route.home_set=route.committed=true;
  memcpy(route.points,taught_route.points,taught_route.count*sizeof(taught_route.points[0]));
  route.checksum=RouteStore_Checksum(&route);
  PrepareAutonomyConfiguration(ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT);
  /* The Xbox circuit has its own output policy; the normal manual cap remains
   * unchanged. Keep the selected P/I/D gains and response/stall watchdogs. */
  for(unsigned w=0;w<4;w++){
    autonomy_configuration.speed[w].output_limit=ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT;
    autonomy_configuration.speed[w].static_feedforward=.14f;
    /* Restore a cancelled static offset only after continuous low-speed rest.
     * Manual/bench configurations remain disabled (all three fields zero). */
    autonomy_configuration.speed[w].integral_recovery_max_target_rpm=5.0f;
    autonomy_configuration.speed[w].integral_recovery_quiet_rpm=.1f;
    autonomy_configuration.speed[w].integral_recovery_seconds=.2f;
  }
  path_owner=2;controller_route_active=true;controller_route_pending=false;
  return true;
}
static void ControllerRouteProcess(uint32_t now)
{
  if(!controller_route_pending)return;
  if(!ControllerAutoGuard(now)||now-controller_pending_ms>=2500U||supervisor.faults){
    AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);manual.reason=AC_MANUAL_REASON_TIMEOUT;return;
  }
  if(AutonomyQuiet(now)){
    if(!StartControllerCircuit(now)){
      AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);manual.reason=AC_MANUAL_REASON_INPUT;
    }
  }
}
static void ControllerCalibrationProcess(const Bmi088Sample *sample,uint32_t now)
{
  if(!controller_calibration_pending)return;
  uint32_t mask=Lock();
  now=HAL_GetTick();
  bool quiet=AutonomyQuiet(now);
  if(!quiet)controller_calibration_apply_zero=false;
  bool failed=now-controller_calibration_ms>10500U||
      sample->calibration==BMI088_CALIBRATION_FAILED||sample->fault!=BMI088_FAULT_NONE;
  bool complete=quiet&&gyro_ready&&sample->calibration==BMI088_CALIBRATED;
  if(failed)controller_calibration_pending=false;
  Unlock(mask);
  if(!complete||failed)return;
  mask=Lock();bool apply_zero=controller_calibration_apply_zero;
  if(!apply_zero)controller_calibration_pending=false;
  Unlock(mask);
  if(!apply_zero)return;
  bool zeroed=ImuStm32_Zero();mask=Lock();
  now=HAL_GetTick();
  if(controller_calibration_pending&&zeroed&&AutonomyQuiet(now)){
    (void)ACarFusedNavigation_ResetPose(&fused,0,0,0);
    if(++fused_frame==0)fused_frame=1;
    (void)Odometry_Zero(&odometry,now);InvalidateRoute();
  }
  controller_calibration_pending=false;Unlock(mask);
}
static AcControlNavigation AutonomySnapshot(uint32_t now)
{
  uint32_t mask=Lock();
  bool imu_fresh=gyro_ready && now-gyro_sample_ms<=30U;
  bool quiet=AutonomyQuiet(now);
  AcControlNavigation n={.boot_id=diagnostics.record.boot_id,.frame_seq=fused_frame,
    .seq=fused_sequence,.time_ms=fused.last_update_ms,.state=(uint32_t)fused.state,.reason=(uint32_t)fused.reason,
    .flags=(fused.valid && now-fused.last_update_ms<=50U?1U:0U)|(gyro_ready?2U:0U)|
        (imu_fresh?4U:0U)|(quiet?8U:0U)|
        ((controller_route_active||controller_route_pending?ControllerAutoGuard(now):AutonomyXboxGuard(now))?16U:0U)|(quiet?32U:0U),
    .x_mm=(int32_t)lround(fused.x_m*1000),.y_mm=(int32_t)lround(fused.y_m*1000),
    .heading_mdeg=(int32_t)lround(fused.yaw_rad*180000/3.141592653589793),
    .goal_mm=(uint32_t)lroundf(fused.goal_distance_m*1000),
    .progress_mm=(int32_t)lroundf(fused.progress_m*1000),.lateral_mm=(int32_t)lroundf(fused.lateral_error_m*1000),
    .heading_error_mdeg=(int32_t)lroundf(fused.heading_error_rad*180000/3.141592653589793),
    .left_rpm_milli=(int32_t)lroundf(fused.target_rpm[0]*1000),
    .right_rpm_milli=(int32_t)lroundf(fused.target_rpm[1]*1000),
    .remaining_mm=(int32_t)lroundf(fused.remaining_m*1000)};
  Unlock(mask); return n;
}
static AcControlPath PathSnapshot(void)
{
  uint32_t mask=Lock();bool ready=RouteReady();
  bool following=fused.mode==ACAR_FUSED_PATH;
  const PathMission *mission=&fused.mission;
  AcControlPath p={.boot_id=diagnostics.record.boot_id,.frame_seq=fused_frame,
    .seq=fused_sequence,.time_ms=fused.last_update_ms,.mode=(uint32_t)fused.mode,
    .route_token=ready?route.token:0,.count=ready?route.count:0,
    .segment=following?(mission->circuit_mode?
      (mission->circuit_leg?mission->circuit_leg-1U:mission->count-1U):mission->follower.segment):0,
    .target_x_mm=following?(int32_t)lroundf(mission->target_x_m*1000):0,
    .target_y_mm=following?(int32_t)lroundf(mission->target_y_m*1000):0,
    .curvature_milli=following?(int32_t)lroundf(mission->follower.curvature*1000):0,
    .progress_mm=following?(uint32_t)lroundf(fmaxf(0,fused.progress_m)*1000):0,
    .remaining_mm=following?(uint32_t)lroundf(fmaxf(0,fused.remaining_m)*1000):0,
    .goal_distance_mm=following?(uint32_t)lroundf(fmaxf(0,mission->goal_distance_m)*1000):0,
    .checksum32=ready?route.checksum:0,
    .owner=fused.state==ACAR_FUSED_RUNNING?path_owner:0,
    .phase=following?(uint32_t)mission->phase:0,
    .home_heading_mdeg=ready?route.home_heading_mdeg:0};
  Unlock(mask);return p;
}
static void AutonomyTick(uint32_t now, float elapsed)
{
  bool was_running=fused.state==ACAR_FUSED_RUNNING;
#ifdef ACAR_HEADING_BENCH
  /* Standalone USB bench has its own 300-ms host lease and a hard deadline.
     No Xbox state or ESP32 packet can grant or renew permission. */
  uint32_t deadline=fused.mode==ACAR_FUSED_PATH?fused.mission.run_limit_ms:ANGLE_BENCH_MAX_RUN_MS;
  if(was_running && now-fused.started_ms>=deadline)
    AutonomyHalt(ACAR_FUSED_REASON_TIMEOUT);
#else
  if(was_running&&!(controller_route_active&&path_owner==2U?
      ControllerAutoGuard(now):AutonomyXboxGuard(now)))AutonomyHalt(ACAR_FUSED_REASON_LEASE);
#endif
  ACarFusedNavigationInput in={.now_ms=now,.dt_s=elapsed,.gyro_sample_ms=gyro_sample_ms,
    .gyro_ccw_rad_s=gyro_ccw_rad_s,.gyro_valid=gyro_ready,.gyro_calibrated=gyro_ready,
    .encoders_valid=true,.supervisor_ok=supervisor.faults==0U,
    .actuator_ready=supervisor.enabled && hardware_awake && now-supervisor.armed_ms>=2U};
  for(unsigned w=0;w<4;w++){in.raw_delta[w]=encoder_readings[w].delta;
    in.encoders_valid=in.encoders_valid&&encoder_readings[w].valid;}
  (void)ACarFusedNavigation_Step(&fused,&in); ++fused_sequence;
  if(fused.state==ACAR_FUSED_RUNNING){
    if(fused.mode==ACAR_FUSED_PATH
#ifdef ACAR_HEADING_BENCH
        ||true
#endif
        ){
      const bool xbox_fast=controller_route_active&&path_owner==2U&&fused.mode==ACAR_FUSED_PATH&&
          fused.mission.pursuit_config.limit_policy==PURE_PURSUIT_POLICY_XBOX_FAST;
      bool applied=xbox_fast?AutonomyMotor_ApplyXboxHome(&supervisor,&autonomy_configuration,
          fused.target_rpm,now,HeadingBenchSleep):AutonomyMotor_Apply(&supervisor,&autonomy_configuration,
          fused.target_rpm,now,HeadingBenchSleep);
      if(!applied)AutonomyHalt(ACAR_FUSED_REASON_SUPERVISOR);
    }else if(!MotorSupervisor_Command(&supervisor,fused.target_rpm,now))AutonomyHalt(ACAR_FUSED_REASON_SUPERVISOR);
  }else if(was_running){
    /* Preserve COMPLETE/FAULT as the test result while resetting motor PID state. */
    MotorOutput_Sleep();hardware_awake=false;StopSupervisorPreservingFault();
    manual.authorized=false;
    path_owner=0;
    controller_route_active=false;XboxRouteGuard_Stop(&controller_guard);
    manual.state=supervisor.status==MOTOR_FAULT?AC_MANUAL_FAULT:AC_MANUAL_DISARMED;
    if(supervisor.status==MOTOR_FAULT)manual.reason=AC_MANUAL_REASON_FAULT;
  }
}
#endif

static bool CheckOutputDriverFaults(void)
{
  uint8_t faults = MotorOutput_FaultMask();
  if (faults == 0U) { return false; }
  uint32_t now = HAL_GetTick();
  MotorDiagnosticEvent event = DiagnosticContext(AC_DIAG_SOURCE_NONE, now);
  MotorSupervisor_Update(&supervisor, NULL, NULL, faults, now, 0.001f);
  FinishDiagnostic(&event);
  MotorOutput_Sleep();
  hardware_awake = false;
  return true;
}

static void ApplyOutputs(void)
{
#if ACAR_LIDAR_MOTOR_LOCKED
  /* This sensor-test profile never enables a vehicle motor, even if an
     unrelated USB or Xbox arming request arrives during the measurement. */
  MotorOutput_Sleep();
  hardware_awake = false;
  return;
#endif
  if (!supervisor.enabled)
  {
    MotorOutput_Sleep();
    hardware_awake = false;
    return;
  }
  if (!hardware_awake)
  {
    for (unsigned wheel = 0; wheel < 4; ++wheel)
    {
      if (!MotorOutput_SetDirection(wheel, supervisor.phase[wheel]))
      {
        RecordDiagnostic(AC_DIAG_SOURCE_OUTPUT);
        Stop();
        return;
      }
    }
    if (!MotorOutput_Wake())
    {
      if (!CheckOutputDriverFaults())
      {
        RecordDiagnostic(AC_DIAG_SOURCE_OUTPUT);
        Stop();
      }
      return;
    }
    hardware_awake = true;
  }
  /* Foreground calls can precede SysTick at the startup deadline. Check
   * nFAULT here as well, before the first possible nonzero PWM write. */
  if (CheckOutputDriverFaults()) { return; }
  for (unsigned wheel = 0; wheel < 4; ++wheel)
  {
    if (!MotorOutput_SetDuty(wheel, supervisor.duty[wheel]))
    {
      RecordDiagnostic(AC_DIAG_SOURCE_OUTPUT);
      Stop();
      hardware_awake = false;
      return;
    }
  }
}

void SysTick_Handler(void)
{
  HAL_IncTick();
  if (!ready) { return; }
  uint32_t tick_started_cycles = DWT->CYCCNT;
  uint32_t now = HAL_GetTick();
#ifdef ACAR_MANUAL_DRIVE
  bool was_enabled = supervisor.enabled;
  bool was_authorized = manual.authorized;
  MotorDiagnosticEvent lease_event = DiagnosticContext(AC_DIAG_SOURCE_NONE, now);
  ManualDrive_Tick(&manual, &supervisor, now);
  if (was_authorized && !manual.authorized) {
    if (manual.reason == AC_MANUAL_REASON_TIMEOUT) { lease_event.source = AC_DIAG_SOURCE_MANUAL_TIMEOUT; }
    FinishDiagnostic(&lease_event);
    uint32_t mask = Lock();
    ManualUart_Discard();
    Unlock(mask);
  }
  if (was_enabled != supervisor.enabled) { ApplyOutputs(); }
#endif
#ifdef ACAR_PCB4_PROFILE
  /* Full-duty PCB diagnostics are single-wheel, feedforward-only, and have
   * an ARM-anchored deadline that SET zero/resume and heartbeats cannot extend. */
  bool diagnostic_stop_due;
#ifdef ACAR_AUTONOMY
  diagnostic_stop_due = PcbDiagnostic_StopDueForAutonomy(&supervisor, &fused, now,
      manual.authorized, manual.full_power, manual.usb_owner,
      controller_route_active, path_owner, ControllerAutoGuard(now));
#elif defined(ACAR_MANUAL_DRIVE)
  diagnostic_stop_due = PcbDiagnostic_StopDueForOwner(supervisor.config.speed,
      supervisor.armed_ms, now, manual.authorized, manual.full_power, manual.usb_owner);
#else
  diagnostic_stop_due = PcbDiagnostic_StopDue(supervisor.config.speed, supervisor.armed_ms, now);
#endif
  if (supervisor.enabled && diagnostic_stop_due)
  {
    RecordDiagnostic(AC_DIAG_SOURCE_DIAGNOSTIC_LIMIT);
    Stop();
  }
#endif
#ifdef ACAR_DRV8871_BENCH
  /* LF high-duty runs are bounded from ARM regardless of heartbeats:
   * feedforward-only diagnostics get 1 s; feedback control gets 10 s.
   * Other profiles retain their existing duty limits and behavior. */
  const SpeedControllerConfig *lf_speed = &supervisor.config.speed[0];
  uint32_t high_duty_limit_ms =
      lf_speed->kp == 0.0f && lf_speed->ki == 0.0f && lf_speed->kd == 0.0f ?
      1000U : 10000U;
  if (supervisor.enabled && lf_speed->output_limit > 0.5f &&
      now - supervisor.armed_ms >= high_duty_limit_ms)
  {
    RecordDiagnostic(AC_DIAG_SOURCE_DIAGNOSTIC_LIMIT);
    Stop();
  }
#endif
  uint8_t faults = MotorOutput_FaultMask();
  bool vcp_fault = rx_fault;
#ifdef ACAR_MANUAL_DRIVE
  vcp_fault = vcp_fault && manual.usb_owner;
#endif
  if (faults != 0U || vcp_fault)
  {
    MotorDiagnosticEvent fault_event = DiagnosticContext(AC_DIAG_SOURCE_NONE, now);
    if (vcp_fault) { (void)MotorSupervisor_Command(&supervisor, NULL, now); }
    if (faults != 0U)
    {
      MotorSupervisor_Update(&supervisor, NULL, NULL, faults, now, 0.001f);
    }
    FinishDiagnostic(&fault_event);
    ApplyOutputs();
  }
  if (now - sample_ms < 10U) {
    uint32_t tick_cycles = DWT->CYCCNT - tick_started_cycles;
    if (tick_cycles > tick_max_cycles) { tick_max_cycles = tick_cycles; }
    return;
  }
  uint32_t cycles = DWT->CYCCNT;
  float elapsed = (float)(cycles - previous_cycles) / (float)SystemCoreClock;
  previous_cycles = cycles;
  sample_ms = now;
  EncoderBank_Sample(now, elapsed, counts_per_revolution, encoder_sign);
  float rpm[4];
  bool valid[4];
  for (unsigned wheel = 0; wheel < 4; ++wheel)
  {
    /* Unused bench channels cannot block arming or contribute feedback. */
    bool selected = ControlProfile_EncoderEnabled(wheel);
    rpm[wheel] = selected ? encoder_readings[wheel].rpm : 0.0f;
    valid[wheel] = !selected || encoder_readings[wheel].valid;
  }
  MotorDiagnosticEvent update_event = DiagnosticContext(AC_DIAG_SOURCE_NONE, now);
#ifdef ACAR_AUTONOMY
  AutonomyTick(now,elapsed);
#endif
#ifdef ACAR_DRV8871_REAR_PAIR
  float control_rpm[4];
  bool control_valid[4];
  RearPair_MapFeedback(rpm, valid, control_rpm, control_valid);
  MotorSupervisor_Update(&supervisor, control_rpm, control_valid, faults, now, elapsed);
#else
  MotorSupervisor_Update(&supervisor, rpm, valid, faults, now, elapsed);
#endif
  int16_t navigation_delta[4];
  uint8_t navigation_valid = 0;
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    navigation_delta[wheel] = encoder_readings[wheel].delta;
    if (ControlProfile_EncoderEnabled(wheel) && encoder_readings[wheel].valid) {
      navigation_valid |= (uint8_t)(1U << wheel);
    }
  }
  if ((supervisor.faults & (MOTOR_FAULT_FEEDBACK | MOTOR_FAULT_TIMING | MOTOR_FAULT_RESPONSE)) != 0U) {
    navigation_valid = 0;
  }
  Odometry_Step(&odometry, navigation_delta, navigation_valid, elapsed, now);
  FinishDiagnostic(&update_event);
  ApplyOutputs();
  uint32_t control_cycles = DWT->CYCCNT - tick_started_cycles;
  if (control_cycles > tick_max_cycles) { tick_max_cycles = control_cycles; }
}

void USART3_IRQHandler(void)
{
  uart_isr_bits |= USART3->ISR &
                   (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE);
  HAL_UART_IRQHandler(&uart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *handle)
{
#ifdef ACAR_LIDAR_C1
  if (LidarUart_RxCallback(handle)) { return; }
#endif
#ifdef ACAR_MANUAL_DRIVE
  if (ManualUart_RxCallback(handle)) { return; }
#endif
  if (handle != &uart) { return; }
  if (rx_byte == '\n')
  {
    unsigned next = (rx_head + 1U) % RX_QUEUE_SIZE;
    if (rx_overflow || next == rx_tail)
    {
      rx_fault = true;
    }
    else if (rx_used != 0U)
    {
      rx_line[rx_used] = '\0';
      for (unsigned index = 0; index <= rx_used; ++index)
      {
        rx_queue[rx_head][index] = rx_line[index];
      }
      __DMB();
      rx_head = next;
    }
    rx_used = 0;
    rx_overflow = false;
  }
  else if (rx_byte != '\r')
  {
    if (rx_used + 1U < COMMAND_BYTES && rx_byte >= 32U && rx_byte <= 126U)
    {
      rx_line[rx_used++] = (char)rx_byte;
    }
    else
    {
      rx_overflow = true;
    }
  }
  if (HAL_UART_Receive_IT(&uart, &rx_byte, 1) != HAL_OK)
  {
    ++uart_rearm_failures;
    rx_fault = true;
    rx_restart = true;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle)
{
#ifdef ACAR_LIDAR_C1
  if (LidarUart_ErrorCallback(handle)) { return; }
#endif
#ifdef ACAR_MANUAL_DRIVE
  if (ManualUart_ErrorCallback(handle)) { return; }
#endif
  if (handle != &uart) { return; }
  ++uart_error_count;
  rx_fault = true;
  rx_restart = true;
}

static bool Number(const char *text, float *value)
{
  if (text == NULL) { return false; }
  char *end;
  *value = strtof(text, &end);
  return *text != '\0' && *end == '\0' && isfinite(*value);
}

typedef enum {
  COMMAND_INVALID, COMMAND_STOP, COMMAND_CONFIG, COMMAND_SET, COMMAND_ARM,
  COMMAND_IMU_STATUS, COMMAND_IMU_CALIBRATE, COMMAND_IMU_ZERO, COMMAND_IMU_RETRY,
  COMMAND_DIAG_STATUS, COMMAND_DIAG_CLEAR, COMMAND_RECOVER,
  COMMAND_ODOMETRY_STATUS, COMMAND_ODOMETRY_CONFIG, COMMAND_ODOMETRY_ZERO,
  COMMAND_LIDAR_STATUS, COMMAND_LIDAR_TEST, COMMAND_LIDAR_STOP, COMMAND_LIDAR_DUMP, COMMAND_LIDAR_CHECK, COMMAND_LIDAR_LIVE
} CommandType;
typedef struct
{
  CommandType type;
  unsigned wheel;
  float values[9];
} ParsedCommand;

static bool Configure(const ParsedCommand *command)
{
  if (supervisor.status != MOTOR_DISARMED) { return false; }
  unsigned wheel = command->wheel;
  const float *values = command->values;
#ifdef ACAR_DRV8871_BENCH
  /* Only the single-motor bench permits full duty; SysTick bounds its run. */
  const float maximum_duty = 1.0f;
#elif defined(ACAR_PCB4_PROFILE)
  const float maximum_duty = 1.0f;
#else
  const float maximum_duty = 0.5f;
#endif
  if (wheel >= 4 || values[0] < 1 || values[0] > 1000000 ||
      (values[1] != 1 && values[1] != -1) ||
      (values[2] != 0 && values[2] != 1) ||
      values[7] <= 0 || values[7] > maximum_duty || values[8] <= 0)
  {
    return false;
  }
  /* Keep navigation and speed conversion on the same calibrated scale.
     PCB calibration is authoritative in vehicle_geometry.h; changing it
     requires rebuilding and starting a new navigation origin. */
#ifdef ACAR_PCB4_PROFILE
  if (odometry.configured && values[0] != (float)odometry.counts_per_rev[wheel]) { return false; }
#endif
  if (!ControlProfile_ConfigurationAllowed(wheel, values[2] == 1))
  {
    return false;
  }
  SpeedControllerConfig candidate = {
    .kp = values[3], .ki = values[4], .kd = values[5],
    .feedforward_gain = values[6], .output_limit = values[7],
    .derivative_filter_seconds = values[8]
  };
#ifdef ACAR_PCB4_PROFILE
  if (!PcbDiagnostic_ConfigAllowed(&candidate)) { return false; }
#endif
  SpeedControllerState temporary = {0};
  float output;
  if (!SpeedController_Step(&candidate, &temporary, 0, 0, 0.01f, &output))
  {
    return false;
  }
#ifdef ACAR_DRV8871_REAR_PAIR
  if (wheel == 3U &&
      (!(configured_wheels & (1U << 2)) ||
       !RearPair_GainsEqual(&candidate, &configuration.speed[2])))
  {
    return false;
  }
  if (wheel == 2U) { configured_wheels &= (uint8_t)~(1U << 3); }
#endif
  configuration.speed[wheel] = candidate;
  counts_per_revolution[wheel] = values[0];
  encoder_sign[wheel] = (int8_t)values[1];
#ifdef ACAR_MANUAL_DRIVE
  usb_counts_per_revolution[wheel] = values[0];
  usb_encoder_sign[wheel] = (int8_t)values[1];
#endif
  configuration.forward_phase[wheel] = values[2] == 1;
  configured_wheels |= (uint8_t)(1U << wheel);
  return true;
}

static ParsedCommand ParseCommand(char *line)
{
  ParsedCommand command = {0};
  char *tokens[12];
  unsigned count = 0;
  char *token = strtok(line, " ");
  while (token != NULL && count < 12)
  {
    tokens[count++] = token;
    token = strtok(NULL, " ");
  }
  if (count == 0 || token != NULL) { return command; }
  if (strcmp(tokens[0], "STOP") == 0 && count == 1)
  {
    command.type = COMMAND_STOP;
  }
  else if (strcmp(tokens[0], "CFG") == 0 && count == 11)
  {
    while (command.wheel < 4 && strcmp(tokens[1], labels[command.wheel]) != 0)
    {
      ++command.wheel;
    }
    for (unsigned index = 0; index < 9; ++index)
    {
      if (!Number(tokens[index + 2], &command.values[index])) { return (ParsedCommand){0}; }
    }
    command.type = COMMAND_CONFIG;
  }
  else if (strcmp(tokens[0], "SET") == 0 && count == 5)
  {
    for (unsigned wheel = 0; wheel < 4; ++wheel)
    {
      if (!Number(tokens[wheel + 1], &command.values[wheel])) { return (ParsedCommand){0}; }
    }
    command.type = COMMAND_SET;
  }
  else if (strcmp(tokens[0], "ARM") == 0 && count == 1)
  {
    command.type = COMMAND_ARM;
  }
  else if (strcmp(tokens[0], "RECOVER") == 0 && count == 1) {
    command.type = COMMAND_RECOVER;
  }
  else if (strcmp(tokens[0], "ODOM") == 0) {
    if (count == 2 && strcmp(tokens[1], "STATUS") == 0) { command.type = COMMAND_ODOMETRY_STATUS; }
    else if (count == 2 && strcmp(tokens[1], "ZERO") == 0) { command.type = COMMAND_ODOMETRY_ZERO; }
    else if (count == 4 && strcmp(tokens[1], "CFG") == 0 &&
             Number(tokens[2], &command.values[0]) && Number(tokens[3], &command.values[1])) {
      command.type = COMMAND_ODOMETRY_CONFIG;
    }
  }
  else if (strcmp(tokens[0], "DIAG") == 0 && count == 2) {
    if (strcmp(tokens[1], "STATUS") == 0) { command.type = COMMAND_DIAG_STATUS; }
    else if (strcmp(tokens[1], "CLEAR") == 0) { command.type = COMMAND_DIAG_CLEAR; }
  }
#ifdef ACAR_LIDAR_C1
  else if (strcmp(tokens[0], "LIDAR") == 0 && count == 2) {
    if (strcmp(tokens[1], "STATUS") == 0) { command.type = COMMAND_LIDAR_STATUS; }
    else if (strcmp(tokens[1], "TEST") == 0) { command.type = COMMAND_LIDAR_TEST; }
    else if (strcmp(tokens[1], "STOP") == 0) { command.type = COMMAND_LIDAR_STOP; }
    else if (strcmp(tokens[1], "DUMP") == 0) { command.type = COMMAND_LIDAR_DUMP; }
    else if (strcmp(tokens[1], "CHECK") == 0) { command.type = COMMAND_LIDAR_CHECK; }
    else if (strcmp(tokens[1], "LIVE") == 0) { command.type = COMMAND_LIDAR_LIVE; }
  }
#endif
#ifdef ACAR_BMI088
  else if (strcmp(tokens[0], "IMU") == 0 && count == 2)
  {
    if (strcmp(tokens[1], "STATUS") == 0) { command.type = COMMAND_IMU_STATUS; }
    else if (strcmp(tokens[1], "CAL") == 0) { command.type = COMMAND_IMU_CALIBRATE; }
    else if (strcmp(tokens[1], "ZERO") == 0) { command.type = COMMAND_IMU_ZERO; }
    else if (strcmp(tokens[1], "RETRY") == 0) { command.type = COMMAND_IMU_RETRY; }
  }
#endif
  return command;
}

#ifdef ACAR_BMI088
static bool ImuCommand(CommandType type)
{
  if (type == COMMAND_IMU_STATUS) { return true; }
  if (supervisor.enabled || supervisor.status != MOTOR_DISARMED || manual.authorized) {
    return false;
  }
  if (type == COMMAND_IMU_CALIBRATE || type == COMMAND_IMU_ZERO) {
    EncoderBankReading readings[4];
    uint32_t mask = Lock();
    memcpy(readings, encoder_readings, sizeof(readings));
    uint32_t timestamp = sample_ms;
    Unlock(mask);
    if (HAL_GetTick() - timestamp > 50U) { return false; }
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
      if (!readings[wheel].valid || fabsf(readings[wheel].rpm) > 2.0f) { return false; }
    }
  }
  if (type == COMMAND_IMU_CALIBRATE) { return ImuStm32_Calibrate(); }
  if (type == COMMAND_IMU_ZERO) { return ImuStm32_Zero(); }
  if (type == COMMAND_IMU_RETRY) { return ImuStm32_Init(); }
  return false;
}
#endif

#ifdef ACAR_HEADING_BENCH
static bool HeadingBenchCommand(const AngleBenchCommand *command)
{
  if(command->op==ANGLE_STOP){
    uint32_t mask=Lock();AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);Unlock(mask);return true;
  }
  if(command->op==ANGLE_STATUS){heading_status_requested=true;return true;}
  uint32_t now=HAL_GetTick(),mask=Lock();bool accepted=false;
  if(command->op==ANGLE_HEARTBEAT){
    accepted=ACarFusedNavigation_Heartbeat(&fused,now);
  }else if(fused.state!=ACAR_FUSED_RUNNING && AutonomyQuiet(now) && !rx_fault){
    if(command->op==ANGLE_PID){
      HeadingControllerConfig candidate=fused.config.heading_pid;
      candidate.kp=command->values[0];candidate.ki=command->values[1];candidate.kd=command->values[2];
      accepted=HeadingController_ConfigValid(&candidate);
      if(accepted){fused.config.heading_pid=candidate;HeadingController_Reset(&fused.heading_controller);}
    }else if(command->op==ANGLE_ZERO){
      Unlock(mask);accepted=ImuStm32_Zero();mask=Lock();
      if(accepted)accepted=ACarFusedNavigation_ResetPose(&fused,0,0,0);
      if(accepted){if(++fused_frame==0)fused_frame=1;(void)Odometry_Zero(&odometry,now);}
      if(accepted)InvalidateRoute();
    }else if(command->op==ANGLE_START){
      float target=command->values[0]*3.14159265358979323846f/180.0f;
      accepted=ACarFusedNavigation_StartHeading(&fused,now,target);
      if(accepted){
        PrepareAutonomyConfiguration(ACAR_AUTONOMY_LEGACY_OUTPUT_LIMIT);
        ManualDrive_ClaimUsb(&manual);
      }
    }
  }
  Unlock(mask);return accepted;
}
static size_t HeadingBenchReport(char *line,size_t capacity)
{
  uint32_t mask=Lock();const float degrees=180.0f/3.14159265358979323846f;
  AngleBenchTelemetry value={.time_ms=fused.last_update_ms,.state=(uint32_t)fused.state,
    .reason=(uint32_t)fused.reason,.faults=supervisor.faults,
    .target_deg=fused.heading_target_rad*degrees,.yaw_deg=(float)fused.yaw_rad*degrees,
    .error_deg=remainderf(fused.heading_target_rad-(float)fused.yaw_rad,
        2.0f*3.14159265358979323846f)*degrees,.rate_dps=gyro_ccw_rad_s*degrees,
    .turn_rad_s=fused.command_turn_rad_s,.integral_rad_s=fused.heading_controller.integral,
    .kp=fused.config.heading_pid.kp,.ki=fused.config.heading_pid.ki,.kd=fused.config.heading_pid.kd,
    .holding=fused.heading_controller.holding,.valid=fused.valid&&gyro_ready,
    .enabled=supervisor.enabled&&hardware_awake};
  Unlock(mask);return AngleBench_Format(line,capacity,&value);
}
#endif

#ifdef ACAR_PATH_BENCH
static bool PathBenchCommandApply(const PathBenchCommand *command)
{
  if(command->op==PATH_BENCH_STATUS){path_status_requested=true;return true;}
  if(command->op==PATH_BENCH_STOP){
    uint32_t mask=Lock();AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);Unlock(mask);return true;
  }
  if(command->op==PATH_BENCH_ZERO){
    const AngleBenchCommand zero={.op=ANGLE_ZERO};return HeadingBenchCommand(&zero);
  }
  uint32_t now=HAL_GetTick(),mask=Lock();bool accepted=false;
  if(command->op==PATH_BENCH_HEARTBEAT)accepted=ACarFusedNavigation_Heartbeat(&fused,now);
  else if(fused.state!=ACAR_FUSED_RUNNING&&AutonomyQuiet(now)&&!rx_fault){
    if(command->op==PATH_BENCH_CLEAR){
      InvalidateRoute();route.client_session=1;route.car_session=RouteCarSession();
      route.boot_id=diagnostics.record.boot_id;route.frame_seq=fused_frame;
      route.token=route_local_revision;accepted=true;
    }else if(command->op==PATH_BENCH_ADD&&!route.committed&&
        RouteStore_Current(&route,RouteCarSession(),diagnostics.record.boot_id,fused_frame)&&
        route.count<PURE_PURSUIT_MAX_POINTS){
      route.points[route.count++]=(PurePursuitPoint){command->values[0],command->values[1]};
      route.expected_count=route.count;if(++route_local_revision==0)route_local_revision=1;
      route.token=route_local_revision;accepted=true;
    }else if(command->op==PATH_BENCH_CONFIG&&!route.committed&&route.count>=2){
      route.speed_mm_s=(uint32_t)lroundf(command->values[0]*1000);
      route.lookahead_mm=(uint32_t)lroundf(command->values[1]*1000);route.config_set=true;
      if(++route_local_revision==0)route_local_revision=1;
      route.token=route_local_revision;accepted=true;
    }else if(command->op==PATH_BENCH_HOME&&!route.committed&&route.count>=2){
      route.home_heading_mdeg=(int32_t)lroundf(command->values[0]*1000);route.home_set=true;
      if(++route_local_revision==0)route_local_revision=1;
      route.token=route_local_revision;accepted=true;
    }else if(command->op==PATH_BENCH_START&&route.count>=2&&route.config_set&&route.home_set){
      route.checksum=RouteStore_Checksum(&route);route.committed=true;
      accepted=StartRoute(now,1U);
      if(accepted)ManualDrive_ClaimUsb(&manual);else route.committed=false;
    }
  }
  Unlock(mask);return accepted;
}
static size_t PathBenchReport(char *line,size_t capacity)
{
  uint32_t mask=Lock();bool path=fused.mode==ACAR_FUSED_PATH;
  const PathMission *mission=&fused.mission;
  PathBenchTelemetry value={.time_ms=fused.last_update_ms,.sequence=fused_sequence,
    .boot_id=diagnostics.record.boot_id,.frame_seq=fused_frame,.route_revision=route_local_revision,
    .state=(uint32_t)fused.state,.reason=(uint32_t)fused.reason,.faults=supervisor.faults,
    .point_count=route.count,.segment_index=path?mission->follower.segment:0,
    .valid=fused.valid&&gyro_ready,.enabled=supervisor.enabled&&hardware_awake,
    .x_m=(float)fused.x_m,.y_m=(float)fused.y_m,.yaw_deg=(float)(fused.yaw_rad*180/3.141592653589793),
    .speed_mps=fused.command_speed_mps,.turn_rad_s=fused.command_turn_rad_s,
    .lookahead_x_m=path?mission->target_x_m:0,.lookahead_y_m=path?mission->target_y_m:0,
    .curvature_inv_m=path?mission->follower.curvature:0,.cross_track_m=fused.lateral_error_m,
    .progress_m=fused.progress_m,.remaining_m=fused.remaining_m,
    .goal_distance_m=path?mission->goal_distance_m:0,.left_rpm=fused.target_rpm[0],.right_rpm=fused.target_rpm[1],
    .speed_set_mps=(float)route.speed_mm_s*.001f,.lookahead_m=(float)route.lookahead_mm*.001f,
    .phase=path?(uint32_t)mission->phase:0,.home_heading_deg=(float)route.home_heading_mdeg*.001f};
  Unlock(mask);return PathBench_Format(line,capacity,&value);
}
#endif

#ifdef ACAR_AUTONOMY
static bool ProcessLidarRemote(const AcControlCommand *command)
{
  if(command->op<AC_CONTROL_LIDAR_START||command->op>AC_CONTROL_LIDAR_RENEW)return false;
  uint32_t now=HAL_GetTick();
  AcControlResult result=AC_CONTROL_UNSUPPORTED;
  uint32_t detail=0;
#ifdef ACAR_LIDAR_TIMED_STREAM
  uint32_t mask=Lock();
  bool quiet=AutonomyQuiet(now)&&!controller_calibration_pending&&!controller_route_pending;
  uint32_t car_session=manual.session, boot=diagnostics.record.boot_id;
  Unlock(mask);
  LidarRadioAction action=LIDAR_RADIO_NONE;
  result=LidarRadioLease_Command(&lidar_radio_lease,command,car_session,boot,quiet,now,&action);
  if(action==LIDAR_RADIO_START){
    if(!LidarProbe_RemoteLive(now)){
      result=AC_CONTROL_STATE;LidarRadioLease_Reply(&lidar_radio_lease,command,result);
    }
  }else if(action==LIDAR_RADIO_STOP){
    LidarProbe_Stop(now);lidar_radio_pending=false;
  }else if(action==LIDAR_RADIO_RENEW&&!LidarProbe_Busy()){
    LidarRadioLease_Stop(&lidar_radio_lease);result=AC_CONTROL_STATE;
    LidarRadioLease_Reply(&lidar_radio_lease,command,result);
  }
  detail=lidar_radio_lease.token;
#endif
  /* Sensor traffic neither calls ApplyOutputs nor touches manual/vehicle
   * ownership, heartbeat, PID, route or accumulated navigation state. */
  if(command->op!=AC_CONTROL_LIDAR_RENEW){
    remote_ack=(AcControlAck){command->client_session,command->request,command->op,
      result,diagnostics.record.boot_id,detail};
    remote_ack_present=true;remote_ack_ms=now;remote_ack_sent_ms=now-500U;
  }
  return true;
}

static bool ProcessRemoteFrame(const char *line, size_t length)
{
  AcControlCommand command;
  if (!AcControl_ParseCommand(line,length,&command)) return false;
  if(ProcessLidarRemote(&command))return true;
  uint32_t now=HAL_GetTick(),mask=Lock(); bool duplicate=false;
  RemoteControlContext context={manual.session,diagnostics.record.boot_id,
    fused.state==ACAR_FUSED_RUNNING,AutonomyQuiet(now),AutonomyXboxGuard(now)};
  AcControlResult result=RemoteControl_Check(&remote_control,&command,&context,&duplicate);
  if (!duplicate && result==AC_CONTROL_OK) {
    if((controller_calibration_pending||controller_route_pending)&&command.op!=AC_CONTROL_STOP){
      result=AC_CONTROL_BUSY;
    }else if (command.op==AC_CONTROL_STOP) {
      controller_calibration_apply_zero=false;
      AutonomyHalt(ACAR_FUSED_REASON_REQUESTED); xbox_guard_valid=false;
    } else if (command.op==AC_CONTROL_PID) {
      unsigned w=command.wheel;
      SpeedControllerConfig candidate=manual_configuration.speed[w];
      candidate.kp=AcControl_BitsFloat(command.a); candidate.ki=AcControl_BitsFloat(command.b);
      candidate.kd=AcControl_BitsFloat(command.c);
      SpeedControllerState check={0};float output=0;
      if (!SpeedController_Step(&candidate,&check,0,0,.01f,&output)) result=AC_CONTROL_RANGE;
      else {
        manual_configuration.speed[w]=candidate; configuration.speed[w]=candidate;
        supervisor.config.speed[w]=candidate; SpeedController_Reset(&supervisor.controller[w]);
        manual.configuration=manual_configuration;manual.normal_configuration=manual_configuration;
      }
    } else if (command.op==AC_CONTROL_NAV_START) {
      fused.config.cruise_speed_mps=(float)command.b/1000.0f;
      if (!ACarFusedNavigation_StartDistance(&fused,now,(float)command.a)) result=AC_CONTROL_STATE;
      else {
        MotorSupervisorConfig safe=manual_configuration;
        safe.response=(MotorResponseConfig){.enabled=true,.min_target_rpm=8.0f,
          .min_ramped_rpm=5.0f,.min_duty=.08f,.min_revolutions=.02f,.window_ms=1000U};
        for(unsigned w=0;w<4;w++){
          safe.speed[w].output_limit=fminf(safe.speed[w].output_limit,.35f);
          counts_per_revolution[w]=odometry_cpr[w];
          encoder_sign[w]=safe.forward_phase[w]?-1:1;
        }
        const float zero[4]={0};
        if (!MotorSupervisor_Command(&supervisor,zero,now) || !MotorSupervisor_Arm(&supervisor,&safe,now)) {
          result=AC_CONTROL_STATE; AutonomyHalt(ACAR_FUSED_REASON_SUPERVISOR);
        }
      }
    } else if (command.op==AC_CONTROL_HEARTBEAT) {
      if(path_owner==2U || !ACarFusedNavigation_Heartbeat(&fused,now)){
        result=AC_CONTROL_STATE;
        if(fused.state==ACAR_FUSED_FAULT)AutonomyHalt(fused.reason);
      }
    } else if(command.op>=AC_CONTROL_PATH_BEGIN && command.op<=AC_CONTROL_PATH_INVALIDATE){
      if(command.op==AC_CONTROL_PATH_INVALIDATE){
        if(fused.mode==ACAR_FUSED_PATH&&fused.state==ACAR_FUSED_RUNNING)
          AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);
        InvalidatePreparedRoute();result=AC_CONTROL_OK;
      }else result=RouteStore_Apply(&route,&command,RouteCarSession(),diagnostics.record.boot_id,fused_frame);
      if(result==AC_CONTROL_OK&&command.op==AC_CONTROL_PATH_COMMIT){
        if(!fused.valid||hypot(fused.x_m-route.points[0].x_m,fused.y_m-route.points[0].y_m)>.15||
            !LoadRouteMission()){
          InvalidatePreparedRoute();result=AC_CONTROL_STATE;
        }
      }
      if(result==AC_CONTROL_OK&&command.op==AC_CONTROL_PATH_START&&!StartRoute(now,1U))result=AC_CONTROL_STATE;
    } else if (command.op==AC_CONTROL_NAV_ZERO) {
      Unlock(mask);bool zeroed=ImuStm32_Zero();mask=Lock();
      if (!zeroed||!ACarFusedNavigation_ResetPose(&fused,0,0,0)) result=AC_CONTROL_STATE;
      else { if(++fused_frame==0)fused_frame=1; (void)Odometry_Zero(&odometry,now);InvalidateRoute(); }
    } else if (command.op==AC_CONTROL_IMU_CAL) {
      /* Bus access remains in the foreground with IRQs enabled. No competing
         command can arm in this foreground interval; readiness was checked. */
      Unlock(mask); bool accepted=ImuStm32_Calibrate(); mask=Lock();
      if(!accepted)result=AC_CONTROL_STATE;
      else { gyro_ready=false;(void)ACarFusedNavigation_ResetPose(&fused,0,0,0);
        if(++fused_frame==0)fused_frame=1;
        InvalidateRoute(); }
    }
    RemoteControl_Reply(&remote_control,&command,result,(uint32_t)fused.reason);
  }
  if(command.op!=AC_CONTROL_HEARTBEAT){
    if(duplicate)remote_ack=remote_control.ack;
    else remote_ack=(AcControlAck){command.client_session,command.request,command.op,result,
      diagnostics.record.boot_id,(uint32_t)fused.reason};
    remote_ack_present=true;remote_ack_ms=now;remote_ack_sent_ms=now-500U;
  }
  ApplyOutputs(); Unlock(mask); return true;
}
#endif

static bool Command(const ParsedCommand *command)
{
  uint32_t now = HAL_GetTick();
#ifdef ACAR_AUTONOMY
  /* Autonomous profile accepts bounded C1 motion only. Legacy USB bench
     commands cannot bypass its direction, speed or physical-permission gates. */
  if(command->type==COMMAND_CONFIG||command->type==COMMAND_SET||command->type==COMMAND_ARM)return false;
#endif
  if (command->type == COMMAND_STOP)
  {
    Stop();
    MotorDiagnostics_EndEpisode(&diagnostics);
    rx_fault = false;
    return true;
  }
  if (command->type == COMMAND_RECOVER) {
#ifdef ACAR_MANUAL_DRIVE
    if (manual.authorized) { return false; }
#endif
    if (!MotorSupervisor_Recover(&supervisor, now)) { return false; }
    MotorOutput_Sleep();
    hardware_awake = false;
    rx_fault = false;
    MotorDiagnostics_EndEpisode(&diagnostics);
#ifdef ACAR_MANUAL_DRIVE
    ManualDrive_UsbStop(&manual);
#endif
    return true;
  }
  if (rx_fault) { return false; }
#ifdef ACAR_MANUAL_DRIVE
  if (!ManualDrive_UsbAllowed(&manual)) { return false; }
#endif
  if (command->type == COMMAND_CONFIG) { return Configure(command); }
  if (command->type == COMMAND_SET)
  {
#ifdef ACAR_PCB4_PROFILE
    const SpeedControllerConfig *configs = supervisor.enabled ?
        supervisor.config.speed : configuration.speed;
    if (!PcbDiagnostic_TargetsAllowed(configs, command->values)) { return false; }
#endif
    for (unsigned wheel = 0; wheel < 4; ++wheel)
    {
      if (!ControlProfile_TargetAllowed(wheel, command->values[wheel])) { return false; }
      if (command->values[wheel] != 0 && !(configured_wheels & (1U << wheel))) { return false; }
    }
#ifdef ACAR_DRV8871_REAR_PAIR
    float targets[4];
    if (!RearPair_MapTargets(command->values, targets)) { return false; }
    return MotorSupervisor_Command(&supervisor, targets, now);
#else
    return MotorSupervisor_Command(&supervisor, command->values, now);
#endif
  }
  if (command->type == COMMAND_ARM)
  {
#if ACAR_LIDAR_MOTOR_LOCKED
    return false;
#endif
#ifdef ACAR_PCB4_PROFILE
    if (!PcbDiagnostic_TargetsAllowed(configuration.speed, supervisor.targets))
    {
      return false;
    }
#endif
    if (!ControlProfile_ArmConfigurationValid(supervisor.targets, configured_wheels))
    {
      return false;
    }
#ifdef ACAR_DRV8871_REAR_PAIR
    if (supervisor.targets[2] != 0.0f &&
        !RearPair_GainsEqual(&configuration.speed[2], &configuration.speed[3]))
    {
      return false;
    }
#endif
    bool armed = MotorSupervisor_Arm(&supervisor, &configuration, now);
    ApplyOutputs();
    return armed && supervisor.enabled;
  }
  return false;
}

static void ProcessCommand(void)
{
  if (rx_restart)
  {
    uint32_t mask = Lock();
#ifdef ACAR_MANUAL_DRIVE
    if (manual.usb_owner) { Stop(); }
#else
    Stop();
#endif
    (void)HAL_UART_AbortReceive(&uart);
    rx_used = 0;
    rx_overflow = false;
    rx_tail = rx_head;
    rx_restart = HAL_UART_Receive_IT(&uart, &rx_byte, 1) != HAL_OK;
    if (rx_restart) { ++uart_rearm_failures; }
    Unlock(mask);
  }
  if (reply_pending || uart.gState != HAL_UART_STATE_READY || rx_tail == rx_head) { return; }
  char line[COMMAND_BYTES];
  __DMB();
  for (unsigned index = 0; index < COMMAND_BYTES; ++index)
  {
    line[index] = rx_queue[rx_tail][index];
    if (line[index] == '\0') { break; }
  }
  rx_tail = (rx_tail + 1U) % RX_QUEUE_SIZE;
  /* C1 is accepted only from the supervised ESP32 UART path. Direct USB
     cannot bypass its radio-session and telemetry-echo freshness checks. */
#ifdef ACAR_PATH_BENCH
  if(strncmp(line,"PATH",4U)==0){
    PathBenchCommand command;bool accepted=PathBench_Parse(line,&command)&&PathBenchCommandApply(&command);
    if(!accepted&&fused.state==ACAR_FUSED_RUNNING){
      uint32_t mask=Lock();AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);Unlock(mask);
    }
    (void)snprintf(reply,sizeof(reply),accepted?"ack OK\r\n":"ack ERROR\r\n");reply_pending=true;return;
  }
#endif
#ifdef ACAR_HEADING_BENCH
  if(strncmp(line,"ANGLE",5U)==0){
    AngleBenchCommand angle;
    bool accepted=AngleBench_Parse(line,&angle)&&HeadingBenchCommand(&angle);
    if(!accepted && fused.state==ACAR_FUSED_RUNNING){
      uint32_t mask=Lock();AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);Unlock(mask);
    }
    (void)snprintf(reply,sizeof(reply),accepted?"ack OK\r\n":"ack ERROR\r\n");
    reply_pending=true;return;
  }
#endif
  ParsedCommand command = ParseCommand(line);
#ifdef ACAR_HEADING_BENCH
  /* Only ANGLE can acquire motion in this image. No legacy ARM/SET/CFG,
     Xbox, ESP32 C1 or odometry configuration can enable another mode. */
  if(command.type!=COMMAND_STOP && command.type!=COMMAND_RECOVER &&
      command.type!=COMMAND_IMU_STATUS && command.type!=COMMAND_IMU_CALIBRATE &&
      command.type!=COMMAND_IMU_RETRY && command.type!=COMMAND_DIAG_STATUS &&
      command.type!=COMMAND_ODOMETRY_STATUS){
    uint32_t mask=Lock();if(fused.state==ACAR_FUSED_RUNNING)AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);Unlock(mask);
    (void)snprintf(reply,sizeof(reply),"ack ERROR\r\n");reply_pending=true;return;
  }
  if((command.type==COMMAND_IMU_CALIBRATE||command.type==COMMAND_IMU_RETRY)&&fused.state==ACAR_FUSED_RUNNING){
    (void)snprintf(reply,sizeof(reply),"ack ERROR\r\n");reply_pending=true;return;
  }
#endif
#ifdef ACAR_LIDAR_C1
  if (command.type >= COMMAND_LIDAR_STATUS && command.type <= COMMAND_LIDAR_LIVE) {
    bool accepted = false;
    uint32_t now = HAL_GetTick();
    if (command.type == COMMAND_LIDAR_STATUS) { LidarProbe_RequestStatus(); accepted = true; }
    else if (command.type == COMMAND_LIDAR_STOP) {
#ifdef ACAR_LIDAR_TIMED_STREAM
      LidarRadioLease_Stop(&lidar_radio_lease);lidar_radio_pending=false;
#endif
      LidarProbe_Stop(now); accepted = true;
    }
    else if (command.type == COMMAND_LIDAR_DUMP) { accepted = LidarProbe_RequestDump(); }
    else if (command.type == COMMAND_LIDAR_CHECK) { accepted = LidarProbe_Check(now); }
    else {
      uint32_t mask = Lock();
      bool quiet = supervisor.status == MOTOR_DISARMED && !supervisor.enabled && !manual.authorized &&
          now - sample_ms <= 50U;
      for (unsigned wheel = 0; wheel < 4; ++wheel) {
        quiet = quiet && encoder_readings[wheel].valid && fabsf(encoder_readings[wheel].rpm) <= 2.0f;
      }
      Unlock(mask);
      if (quiet) { accepted = command.type == COMMAND_LIDAR_LIVE ? LidarProbe_Live(now) : LidarProbe_Start(now); }
    }
    (void)snprintf(reply, sizeof(reply), accepted ? "ack OK\r\n" : "ack ERROR\r\n");
    reply_pending = true;
    return; /* Sensor test commands never acquire a motor lease. */
  }
#endif
  if (command.type >= COMMAND_ODOMETRY_STATUS && command.type <= COMMAND_ODOMETRY_ZERO) {
    uint32_t mask = Lock();
    uint32_t now = HAL_GetTick();
    bool accepted = command.type == COMMAND_ODOMETRY_STATUS;
    bool quiet = supervisor.status == MOTOR_DISARMED && !supervisor.enabled &&
        supervisor.tracking_standstill && now - supervisor.last_update_ms <= 50U &&
        now - supervisor.standstill_since_ms >= MOTOR_STANDSTILL_MS &&
        supervisor.live_feedback_valid_mask == 15U && supervisor.live_driver_fault_mask == 0U;
#ifdef ACAR_MANUAL_DRIVE
    quiet = quiet && !manual.authorized;
#endif
    if (command.type == COMMAND_ODOMETRY_CONFIG && quiet) {
      accepted = Odometry_Configure(&odometry, command.values[0], command.values[1], odometry_cpr) &&
          Odometry_Zero(&odometry, now);
    } else if (command.type == COMMAND_ODOMETRY_ZERO && quiet) {
      accepted = Odometry_Zero(&odometry, now);
    }
#ifdef ACAR_AUTONOMY
    if(accepted&&command.type!=COMMAND_ODOMETRY_STATUS){
      ACarFusedNavigationConfig adjusted=fused.config;
      adjusted.wheel_diameter_mm=(float)odometry.wheel_diameter_mm;
      adjusted.track_mm=(float)odometry.track_mm;
      accepted=ACarFusedNavigation_Init(&fused,&adjusted);
      if(++fused_frame==0)fused_frame=1;
    }
#endif
    Unlock(mask);
    (void)snprintf(reply, sizeof(reply), accepted ? "ack OK\r\n" : "ack ERROR\r\n");
    reply_pending = true;
    return; /* Calibration metadata never claims motor ownership or arms. */
  }
  if (command.type == COMMAND_DIAG_STATUS || command.type == COMMAND_DIAG_CLEAR) {
    uint32_t mask = Lock();
    bool accepted = command.type == COMMAND_DIAG_STATUS ||
        (supervisor.status == MOTOR_DISARMED && !supervisor.enabled);
#ifdef ACAR_MANUAL_DRIVE
    if (command.type == COMMAND_DIAG_CLEAR && manual.authorized) { accepted = false; }
#endif
    if (accepted && command.type == COMMAND_DIAG_CLEAR) { MotorDiagnostics_Clear(&diagnostics); }
    Unlock(mask);
    (void)snprintf(reply, sizeof(reply), accepted ? "ack OK\r\n" : "ack ERROR\r\n");
    reply_pending = true;
    return;
  }
#ifdef ACAR_BMI088
  if (command.type >= COMMAND_IMU_STATUS && command.type <= COMMAND_IMU_RETRY) {
    // Sensor configuration may wait on I2C. Keep interrupts enabled, and
    // never claim USB motor ownership or fault a motor on sensor rejection.
    bool accepted = ImuCommand(command.type);
    (void)snprintf(reply, sizeof(reply), accepted ? "ack OK\r\n" : "ack ERROR\r\n");
    reply_pending = true;
    return;
  }
#endif
  uint32_t mask = Lock();
  MotorDiagnosticEvent command_event = DiagnosticContext(AC_DIAG_SOURCE_NONE, HAL_GetTick());
  bool accepted = Command(&command);
#ifdef ACAR_MANUAL_DRIVE
  if (accepted && command.type != COMMAND_STOP && command.type != COMMAND_RECOVER) { ManualDrive_ClaimUsb(&manual); }
#endif
  bool fault_rejected_command = !accepted && supervisor.enabled;
#ifdef ACAR_MANUAL_DRIVE
  fault_rejected_command = fault_rejected_command && manual.usb_owner;
#endif
  if (fault_rejected_command)
  {
    (void)MotorSupervisor_Command(&supervisor, NULL, HAL_GetTick());
    ApplyOutputs();
  }
  FinishDiagnostic(&command_event);
  Unlock(mask);
  (void)snprintf(reply, sizeof(reply), accepted ? "ack OK\r\n" : "ack ERROR\r\n");
  reply_pending = true;
}

static long RpmMilli(float rpm)
{
  return (long)fminf(2000000000.0f, fmaxf(-2000000000.0f, rpm * 1000.0f));
}

static uint32_t FloatBits(float value)
{
  uint32_t bits;
  _Static_assert(sizeof(bits) == sizeof(value), "Telemetry requires 32-bit float");
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}

#ifdef ACAR_MANUAL_DRIVE
static AcTelemetryWheel manual_telemetry[4];
static uint32_t manual_telemetry_sequence;
static unsigned manual_telemetry_wheel;

static void CaptureManualTelemetry(void)
{
  EncoderBankReading readings[4];
  float duty[4], cpr[4], references[4], ramped[4];
  int8_t signs[4], directions[4];
  SpeedControllerConfig gains[4];
  uint32_t mask = Lock();
  memcpy(readings, encoder_readings, sizeof(readings));
  memcpy(duty, supervisor.duty, sizeof(duty));
  memcpy(cpr, counts_per_revolution, sizeof(cpr));
  memcpy(signs, encoder_sign, sizeof(signs));
  memcpy(references, supervisor.targets, sizeof(references));
  memcpy(ramped, supervisor.ramped_target, sizeof(ramped));
  memcpy(directions, supervisor.direction, sizeof(directions));
  const SpeedControllerConfig *source = supervisor.enabled ? supervisor.config.speed :
      (manual.usb_owner ? configuration.speed : manual_configuration.speed);
  memcpy(gains, source, sizeof(gains));
  uint32_t timestamp = sample_ms;
  uint32_t now = HAL_GetTick();
  uint8_t state = (uint8_t)supervisor.status;
  uint32_t faults = supervisor.faults;
  uint8_t drivers = supervisor.driver_fault_mask;
  uint8_t enabled = supervisor.enabled && hardware_awake;
  Unlock(mask);

  uint8_t valid = 0;
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    if (readings[wheel].valid && now - timestamp <= 50U) { valid |= 1U << wheel; }
  }
  ++manual_telemetry_sequence;
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    manual_telemetry[wheel] = (AcTelemetryWheel){
      .seq = manual_telemetry_sequence, .time = timestamp, .wheel = (uint8_t)wheel,
      .counts = readings[wheel].position,
      .ab = (uint8_t)((readings[wheel].a << 1U) | readings[wheel].b),
      .errors = readings[wheel].read_errors,
      .rpm_milli = (int32_t)RpmMilli(readings[wheel].rpm),
      .duty_milli = (uint16_t)(duty[wheel] * 1000.0f),
      .cpr_milli = (uint32_t)(cpr[wheel] * 1000.0f), .sign = signs[wheel],
      .ref_milli = (int32_t)RpmMilli(references[wheel]),
      .ramp_milli = (int32_t)RpmMilli(ramped[wheel] * directions[wheel]),
      .kp_bits = FloatBits(gains[wheel].kp), .ki_bits = FloatBits(gains[wheel].ki),
      .kd_bits = FloatBits(gains[wheel].kd), .state = state, .faults = faults,
      .drivers = drivers, .valid = valid, .enabled = enabled
    };
  }
}

static AcManualStatus ManualStatus(void)
{
  uint32_t mask = Lock();
  uint32_t valid = 0;
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    if (encoder_readings[wheel].valid && HAL_GetTick() - sample_ms <= 50U) {
      valid |= 1U << wheel;
    }
  }
  AcManualStatus status = {
    .session = manual.session, .ackseq = manual.sequence,
    .state = manual.state, .faults = supervisor.faults, .valid = valid,
    .reason = manual.reason, .uptime = HAL_GetTick()
  };
  Unlock(mask);
  return status;
}

static uint32_t ManualBootTag(uint32_t session, uint32_t first_sequence)
{
  // Link-scoped tag, not a security nonce. Uptime rollback also detects reset.
  uint32_t tag = session ^ first_sequence ^ HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
  tag ^= tag >> 16; tag *= UINT32_C(0x7feb352d);
  tag ^= tag >> 15; tag *= UINT32_C(0x846ca68b);
  tag ^= tag >> 16;
  return tag == 0U ? 1U : tag;
}
#ifdef ACAR_AUTONOMY
static bool ControllerCommandGuard(const AcManualCommand *command)
{
  return command->session==manual.session&&command->session&&command->input&&
    !manual.usb_owner&&(command->flags==6U||command->flags==7U)&&
    command->left==0&&command->right==0;
}
static void QueueControllerCapture(const AcManualCommand *command,uint32_t now)
{
  AcNavigationPose pose=NavigationPose(now);
  XboxRoutePose source={.boot_id=pose.boot_id,.frame_seq=pose.frame_seq,
    .seq=pose.seq,.time_ms=pose.time_ms,.x_mm=pose.x_mm,.y_mm=pose.y_mm,
    .heading_mdeg=pose.heading_mdeg,.valid=pose.valid&&gyro_ready&&now-gyro_sample_ms<=30U};
  XboxRouteResult result=ControllerCommandGuard(command)?XboxRoute_Capture(&taught_route,
      &source,now,fused.state==ACAR_FUSED_RUNNING||controller_route_pending||controller_calibration_pending):XBOX_ROUTE_INVALID;
  if(result==XBOX_ROUTE_OK)RouteStore_Reset(&route);
  controller_capture_reply=(AcNavigationCapture){.session=command->session,.seq=command->seq,
    .pressed_ms=now,.accepted=result==XBOX_ROUTE_OK,.reason=(uint8_t)result,
    .boot_id=source.boot_id,.frame_seq=source.frame_seq,.pose_seq=source.seq,.pose_ms=source.time_ms,
    .pose_age_ms=now-source.time_ms};
  if(result==XBOX_ROUTE_OK){
    controller_capture_reply.x_mm=source.x_mm;controller_capture_reply.y_mm=source.y_mm;
    controller_capture_reply.heading_mdeg=source.heading_mdeg;
  }
  controller_capture_pending=true;
  unsigned next=(navigation_head+1U)%NAVIGATION_RELAY_SIZE;
  if(next==navigation_tail){navigation_tail=(navigation_tail+1U)%NAVIGATION_RELAY_SIZE;++navigation_relay_dropped;}
  navigation_relay[navigation_head]=controller_capture_reply;navigation_head=next;
}
#endif

#ifdef ACAR_HEADING_BENCH
/* USB bench profiles deliberately leave the manual UART uninitialized. */
__attribute__((unused))
#endif
static void ProcessManual(void)
{
  uint32_t mask = Lock();
  if (ManualUart_TakeFault()) {
#ifdef ACAR_AUTONOMY
    if(fused.state==ACAR_FUSED_RUNNING)AutonomyHalt(ACAR_FUSED_REASON_SUPERVISOR);
    xbox_guard_valid=false;XboxRouteGuard_Stop(&controller_guard);controller_route_pending=false;
    controller_calibration_pending=false;
#endif
    bool had_permission = manual.authorized;
    MotorDiagnosticEvent link_event = DiagnosticContext(AC_DIAG_SOURCE_LINK, HAL_GetTick());
    ManualDrive_LinkFault(&manual, &supervisor);
    if (had_permission) { FinishDiagnostic(&link_event); }
    ManualUart_Recover();
    ApplyOutputs();
  }
  char line[AC_MANUAL_FRAME_BYTES];
  size_t length;
  bool received = ManualUart_Pop(line, &length);
  Unlock(mask);
  if (received) {
#ifdef ACAR_AUTONOMY
    if(ProcessRemoteFrame(line,length))return;
#endif
#ifndef ACAR_AUTONOMY
    AcNavigationCapture capture;
    if (AcNavigation_ParseCapture(line, length, &capture)) {
      mask = Lock();
      AcNavigationPose pose = NavigationPose(HAL_GetTick());
      bool same_frame = !capture.accepted ||
          (capture.boot_id == pose.boot_id && capture.frame_seq == pose.frame_seq);
      bool fresh_event = !navigation_have_sequence || capture.session != navigation_session ||
          AcManual_SequenceNewer(capture.seq, navigation_sequence);
      if (capture.session == manual.session && same_frame && fresh_event) {
        navigation_session = capture.session; navigation_sequence = capture.seq;
        navigation_have_sequence = true;
        unsigned next = (navigation_head + 1U) % NAVIGATION_RELAY_SIZE;
        if (next == navigation_tail) {
          navigation_tail = (navigation_tail + 1U) % NAVIGATION_RELAY_SIZE;
          ++navigation_relay_dropped;
        }
        navigation_relay[navigation_head] = capture; navigation_head = next;
      }
      Unlock(mask);
      return; /* W1 is observational: never touches arm/drive/lease state. */
    }
#endif
    AcManualCommand command;
    if (AcManual_ParseCommand(line, length, &command)) {
      mask = Lock();
      bool was_authorized = manual.authorized;
      MotorDiagnosticEvent manual_event = DiagnosticContext(AC_DIAG_SOURCE_NONE, HAL_GetTick());
#ifdef ACAR_AUTONOMY
      bool fresh_manual=command.session==manual.session && command.session!=0U &&
        (!manual.have_sequence||AcManual_SequenceNewer(command.seq,manual.sequence));
      if(fresh_manual&&command.op=='X'){
        QueueControllerCapture(&command,HAL_GetTick());
        manual.sequence=command.seq;manual.have_sequence=true;
        ApplyOutputs();Unlock(mask);return;
      }
      if(fresh_manual&&command.op=='C'){
        if(ControllerCommandGuard(&command)&&AutonomyQuiet(HAL_GetTick())&&
            fused.state!=ACAR_FUSED_RUNNING&&!controller_route_pending&&!controller_calibration_pending)
          InvalidateRoute();
        manual.sequence=command.seq;manual.have_sequence=true;
        ApplyOutputs();Unlock(mask);return;
      }
      if(fresh_manual&&command.op=='K'){
        bool accept=ControllerCommandGuard(&command)&&AutonomyQuiet(HAL_GetTick())&&
          taught_route.count==0&&fused.state!=ACAR_FUSED_RUNNING&&!controller_route_pending&&!controller_calibration_pending;
        manual.sequence=command.seq;manual.have_sequence=true;
        if(accept){
          controller_calibration_pending=true;controller_calibration_apply_zero=true;
          controller_calibration_ms=HAL_GetTick();
          Unlock(mask);accept=ImuStm32_Calibrate();mask=Lock();
          if(!accept)controller_calibration_pending=false;else gyro_ready=false;
        }
        ApplyOutputs();Unlock(mask);return;
      }
      if(fresh_manual&&command.op=='G'){
        if((controller_route_pending||controller_route_active)&&ControllerCommandGuard(&command)&&
            XboxRouteGuard_Renew(&controller_guard,command.session,command.input,HAL_GetTick())){
          if(controller_route_active&&path_owner==2U&&
              !ACarFusedNavigation_Heartbeat(&fused,HAL_GetTick()))AutonomyHalt(ACAR_FUSED_REASON_LEASE);
        }else if(controller_route_pending||controller_route_active)AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);
        manual.sequence=command.seq;manual.have_sequence=true;
        ApplyOutputs();Unlock(mask);return;
      }
      if(fresh_manual && (command.op=='D'||command.op=='P')){
        xbox_guard_valid=(command.flags&AC_MANUAL_REQUIRED_FLAGS)==AC_MANUAL_REQUIRED_FLAGS &&
          command.left==0 && command.right==0;
        xbox_guard_ms=HAL_GetTick();xbox_guard_session=command.session;
      }
      if(command.op=='S')xbox_guard_valid=false;
      if(fresh_manual&&command.op=='P'){
        bool can_start=ControllerCommandGuard(&command)&&taught_route.count>=2&&
          XboxRoute_Current(&taught_route,diagnostics.record.boot_id,fused_frame)&&
          !controller_calibration_pending&&(fused.state!=ACAR_FUSED_FAULT||fused.reason==ACAR_FUSED_REASON_LEASE);
        if(fused.state==ACAR_FUSED_RUNNING||controller_route_pending)AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);
        else if(can_start){
          AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);
          controller_pending_ms=HAL_GetTick();controller_route_pending=true;
          XboxRouteGuard_Begin(&controller_guard,command.session,command.input,controller_pending_ms);
        }
        manual.sequence=command.seq;manual.have_sequence=true;
        ApplyOutputs();Unlock(mask);return;
      }
      if(controller_calibration_pending){
        if(command.op=='S')controller_calibration_apply_zero=false;
        else if(fresh_manual&&command.op!='H'){
          manual.sequence=command.seq;manual.have_sequence=true;
          ApplyOutputs();Unlock(mask);return;
        }
      }
      if(controller_route_pending){
        if(command.op=='S'||command.op=='H'||command.op=='A'||(fresh_manual&&command.op=='D'))
          AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);
        if(fresh_manual){manual.sequence=command.seq;manual.have_sequence=true;}
        ApplyOutputs();Unlock(mask);return;
      }
      if(fused.state==ACAR_FUSED_RUNNING){
        if(fresh_manual && command.op=='D' && xbox_guard_valid){
          manual.sequence=command.seq;manual.have_sequence=true;
          if(fused.mode==ACAR_FUSED_PATH&&path_owner==2U&&!controller_route_active)
            (void)ACarFusedNavigation_Heartbeat(&fused,HAL_GetTick());
        }else if(command.op=='S'||command.op=='H'||command.op=='A'||
                 (fresh_manual&&command.op=='D')){
          AutonomyHalt(ACAR_FUSED_REASON_REQUESTED);xbox_guard_valid=false;
          if(fresh_manual)manual.sequence=command.seq;
        }
        ApplyOutputs();Unlock(mask);return;
      }
      /* Manual motion preserves taught checkpoints; only explicit clear or a
       * frame reset invalidates their storage. A later LB closes last->home. */
#endif
      bool allow_manual_arm = DIRECTION_CALIBRATED != 0;
#if ACAR_LIDAR_MOTOR_LOCKED
      allow_manual_arm = false;
#endif
      bool accepted = ManualDrive_Command(&manual, &supervisor, &manual_configuration,
                                            &command, HAL_GetTick(), allow_manual_arm);
      if (was_authorized && !manual.authorized) {
        ManualUart_Discard();
        if (manual.reason != AC_MANUAL_REASON_STOPPED &&
            manual.reason != AC_MANUAL_REASON_HELLO &&
            supervisor.faults == 0U) {
          manual_event.source = AC_DIAG_SOURCE_LINK;
        }
      }
      FinishDiagnostic(&manual_event);
      if (accepted && command.op == 'H') {
        (void)MotorDiagnostics_Identify(&diagnostics, ManualBootTag(command.session, command.seq));
#ifdef ACAR_AUTONOMY
        xbox_guard_valid=(command.flags&AC_MANUAL_REQUIRED_FLAGS)==AC_MANUAL_REQUIRED_FLAGS &&
          command.left==0&&command.right==0;
        xbox_guard_ms=HAL_GetTick();xbox_guard_session=command.session;
#endif
      }
      if (accepted && (command.op == 'R' || command.op == 'A')) {
        MotorDiagnostics_EndEpisode(&diagnostics);
      }
#ifdef ACAR_AUTONOMY
      if(accepted&&command.op=='R'&&AutonomyQuiet(HAL_GetTick())&&gyro_ready&&
          HAL_GetTick()-gyro_sample_ms<=30U){
        /* Motor R already required 500ms stopped/driver-clear. Its cached
         * navigation supervisor input updates at the next 10ms sample. */
        (void)ACarFusedNavigation_RequestSupervisorRecovery(&fused,HAL_GetTick());
      }
#endif
      if (accepted && command.op == 'A' && manual.authorized) {
        for (unsigned wheel = 0; wheel < 4; ++wheel) {
          counts_per_revolution[wheel] = odometry.configured ?
              (float)odometry.counts_per_rev[wheel] : MANUAL_COUNTS_PER_REVOLUTION;
          encoder_sign[wheel] = manual_configuration.forward_phase[wheel] ? -1 : 1;
        }
      }
      ApplyOutputs();
      Unlock(mask);
    } else {
      mask = Lock();
      manual.reason = AC_MANUAL_REASON_FRAME;
      Unlock(mask);
    }
  }
  uint32_t now = HAL_GetTick();
  static uint32_t last_diagnostic_report;
#ifdef ACAR_BMI088
  static bool imu_auxiliary_next;
#else
  static uint32_t last_pose_report;
#endif
  if (ManualUart_ReportReady(now)) {
#ifdef ACAR_AUTONOMY
    static unsigned auxiliary_slot;
    if(remote_ack_present&&now-remote_ack_ms<2000U&&now-remote_ack_sent_ms>=500U){
      AcManualStatus ack_status=ManualStatus();
      if(ManualUart_ReportExtended(&ack_status,NULL,NULL,NULL,NULL,&remote_ack,NULL,now)){
        remote_ack_sent_ms=now;return;
      }
    }
    if(controller_capture_pending){
      AcManualStatus capture_status=ManualStatus();bool optional=false;
      if(ManualUart_ReportRoute(&capture_status,NULL,NULL,NULL,NULL,&controller_capture_reply,now,&optional))
        controller_capture_pending=false;
      return;
    }
#endif
    bool diagnostic_due = now - last_diagnostic_report >= 500U;
    if (!diagnostic_due && manual_telemetry_wheel == 0U) { CaptureManualTelemetry(); }
    AcManualStatus status = ManualStatus();
    AcDiagnostic diagnostic = DiagnosticSnapshot(now);
    AcNavigationPose pose = NavigationPose(now);
#ifdef ACAR_LIDAR_TIMED_STREAM
    /* This profile uses 460800 baud. All three immutable L3 parts share one
     * <=1400-byte/50-ms transfer after S1 (<=30.4 ms nominal 8N1). A cloud
     * replaces only one auxiliary slot, never P1 slot 0. Legacy profiles keep
     * 115200 baud and their <=480-byte reports. Congestion drops whole clouds. */
    if(lidar_radio_pending && now-lidar_radio_since>=250U)lidar_radio_pending=false;
    if(!lidar_radio_pending && auxiliary_slot==1U && now-lidar_radio_last_cloud>=500U){
      AcLidarCloud candidate;
      if(LidarProbe_CopyCloud(&candidate) &&
          now-(candidate.time_ms+(candidate.duration_ms+1U)/2U)<=80U){
        lidar_radio_pose_pending=!LidarPoseWitness_Select(&lidar_pose_history,candidate.boot_id,
            candidate.time_ms,candidate.duration_ms,candidate.pose);
        lidar_radio_cloud=candidate;lidar_radio_since=now;
        lidar_radio_pending=true;
      }
    }
    static char radio_sensor_line[AC_LIDAR_PART_BUFFER_BYTES];
    size_t sensor_length=0;
    if(lidar_radio_pending && lidar_radio_pose_pending){
      if(LidarPoseWitness_Select(&lidar_pose_history,lidar_radio_cloud.boot_id,
          lidar_radio_cloud.time_ms,lidar_radio_cloud.duration_ms,lidar_radio_cloud.pose))
        lidar_radio_pose_pending=false;
      else if(now-lidar_radio_since>=20U)lidar_radio_pose_pending=false;
    }
    bool sensor_cloud=lidar_radio_pending && auxiliary_slot!=0U && !lidar_radio_pose_pending;
    if(!sensor_cloud && auxiliary_slot==1U && now-lidar_radio_last_status>=500U){
      AcLidarStatus sensor;
      LidarProbe_RadioStatus(&sensor,now,lidar_radio_lease.active?lidar_radio_lease.token:0U);
      sensor_length=AcLidar_FormatStatus(radio_sensor_line,sizeof(radio_sensor_line),&sensor);
      if(sensor_length){
        AcImuFrame sidecar=ImuStm32_Frame(diagnostics.record.boot_id,now);
        size_t extra=AcImu_Format(radio_sensor_line+sensor_length,
            sizeof(radio_sensor_line)-sensor_length,&sidecar);
        if(extra) sensor_length+=extra;
        else sensor_length=0;
      }
    }
    if(sensor_cloud || sensor_length){
      bool optional=false;
      bool sensor_sent = sensor_cloud ? ManualUart_ReportLidarCloud(&status,
          diagnostic_due?NULL:&manual_telemetry[manual_telemetry_wheel],
          diagnostic_due?&diagnostic:NULL,&lidar_radio_cloud,now,&optional) :
          ManualUart_ReportSensor(&status,
          diagnostic_due?NULL:&manual_telemetry[manual_telemetry_wheel],
          diagnostic_due?&diagnostic:NULL,radio_sensor_line,sensor_length,now,&optional);
      if(sensor_sent){
        if(sensor_cloud){
          lidar_radio_last_cloud=now;lidar_radio_pending=false;
        }else lidar_radio_last_status=now;
        auxiliary_slot=(auxiliary_slot+1U)%4U;
        if(optional){
          if(diagnostic_due)last_diagnostic_report=now;
          else manual_telemetry_wheel=(manual_telemetry_wheel+1U)%4U;
        }
      }
      return;
    }
#endif
#ifdef ACAR_BMI088
    bool pose_due = !imu_auxiliary_next;
    AcImuFrame motion = {0};
    const AcImuFrame *imu_frame = NULL;
    if (imu_auxiliary_next) {
      motion = ImuStm32_Frame(diagnostics.record.boot_id, now);
      imu_frame = &motion;
    }
#ifdef ACAR_AUTONOMY
    uint32_t snapshot_mask=Lock();
    AcControlNavigation autonomy_status=AutonomySnapshot(now);
    const AcControlNavigation *autonomy_frame=auxiliary_slot==2U?&autonomy_status:NULL;
    AcControlPath path_status=PathSnapshot();
    static unsigned route_part;
    static uint32_t route_revision_seen,route_session_seen;
    AcRouteMeta route_meta=TaughtRouteSnapshot();
    if(route_meta.revision!=route_revision_seen||route_meta.car_session!=route_session_seen){
      route_part=0;route_revision_seen=route_meta.revision;route_session_seen=route_meta.car_session;
    }
    unsigned route_parts=(route_meta.count+7U)/8U;
    if(route_part>=route_parts)route_part=0;
    AcRouteChunk route_chunk={0};if(route_parts)route_chunk=TaughtRouteChunk(&route_meta,route_part);
    Unlock(snapshot_mask);
    pose_due=auxiliary_slot==0U;imu_frame=NULL;
    if(auxiliary_slot==1U){motion=ImuStm32_Frame(diagnostics.record.boot_id,now);imu_frame=&motion;}
#endif
#else
    bool pose_due = now - last_pose_report >= 100U;
    const AcImuFrame *imu_frame = NULL;
#endif
#ifdef ACAR_AUTONOMY
    bool optional_included=true;
    bool route_due=auxiliary_slot==3U&&AcRoute_ValidMeta(&route_meta);
    bool sent=route_due?ManualUart_ReportRoute(&status,
        diagnostic_due?NULL:&manual_telemetry[manual_telemetry_wheel],
        diagnostic_due?&diagnostic:NULL,&route_meta,route_parts?&route_chunk:NULL,NULL,now,&optional_included):
        autonomy_frame?ManualUart_ReportPath(&status,
        diagnostic_due?NULL:&manual_telemetry[manual_telemetry_wheel],
        diagnostic_due?&diagnostic:NULL,autonomy_frame,&path_status,now,&optional_included):
        ManualUart_ReportExtended(&status,
        diagnostic_due?NULL:&manual_telemetry[manual_telemetry_wheel],
        diagnostic_due?&diagnostic:NULL,pose_due?&pose:NULL,imu_frame,NULL,NULL,now);
    if(sent){
      if(route_due&&route_parts)route_part=(route_part+1U)%route_parts;
      auxiliary_slot=(auxiliary_slot+1U)%4U;
#else
    if (ManualUart_Report(&status,
        diagnostic_due ? NULL : &manual_telemetry[manual_telemetry_wheel],
        diagnostic_due ? &diagnostic : NULL, pose_due ? &pose : NULL, imu_frame, now)) {
#endif
#ifdef ACAR_BMI088
      /* Advance only after HAL accepted the complete report. This preserves
         both 10 Hz auxiliary streams without changing the 20 Hz ACK slots. */
      imu_auxiliary_next = !imu_auxiliary_next;
#else
      if (pose_due) { last_pose_report = now; }
#endif
#ifdef ACAR_AUTONOMY
      if(optional_included){
#endif
        if (diagnostic_due) { last_diagnostic_report = now; }
        else { manual_telemetry_wheel = (manual_telemetry_wheel + 1U) % 4U; }
#ifdef ACAR_AUTONOMY
      }
#endif
    }
  }
}
#endif

static void Report(void)
{
  static uint32_t last_report;
  static uint32_t last_identity;
  if (uart.gState != HAL_UART_STATE_READY) { return; }
  if (reply_pending)
  {
    if (HAL_UART_Transmit_IT(&uart, (uint8_t *)reply, (uint16_t)strlen(reply)) == HAL_OK)
    {
      reply_pending = false;
    }
    return;
  }
  uint32_t now = HAL_GetTick();
#ifdef ACAR_MANUAL_DRIVE
  if (navigation_tail != navigation_head) {
    static char capture_line[AC_NAVIGATION_FRAME_BYTES];
    size_t length = AcNavigation_FormatCapture(capture_line, sizeof(capture_line),
                                               &navigation_relay[navigation_tail]);
    if (length != 0U && HAL_UART_Transmit_IT(&uart, (uint8_t *)capture_line, (uint16_t)length) == HAL_OK) {
      navigation_tail = (navigation_tail + 1U) % NAVIGATION_RELAY_SIZE;
    }
    return;
  }
#endif
  static uint32_t last_pose_report;
  if (now - last_pose_report >= 100U) {
    static char pose_line[AC_NAVIGATION_FRAME_BYTES + 48U];
    AcNavigationPose pose = NavigationPose(now);
    size_t length = AcNavigation_FormatPose(pose_line, AC_NAVIGATION_FRAME_BYTES, &pose);
#ifdef ACAR_MANUAL_DRIVE
    if (length != 0U) {
      int extra = snprintf(pose_line + length, sizeof(pose_line) - length,
          "nav_link dropped=%lu\r\n", (unsigned long)navigation_relay_dropped);
      if (extra < 0 || (size_t)extra >= sizeof(pose_line) - length) { length = 0; }
      else { length += (size_t)extra; }
    }
#endif
    if (length != 0U && HAL_UART_Transmit_IT(&uart, (uint8_t *)pose_line, (uint16_t)length) == HAL_OK) {
      last_pose_report = now;
      return;
    }
  }
  if (now - last_identity >= 200U)
  {
    uint32_t identity_mask = Lock();
    unsigned output_enabled = supervisor.enabled && hardware_awake;
    unsigned driver_fault_mask = supervisor.driver_fault_mask;
    Unlock(identity_mask);
    int identity_length = snprintf(identity_line, sizeof(identity_line),
        "identity t=%lu profile=%s target=%s motor_mask=%u encoder_mask=%u output_enabled=%u driver_fault_mask=%u git_revision=%s git_dirty=%s source_sha256=%s\r\n",
        (unsigned long)now, FIRMWARE_PROFILE, FIRMWARE_TARGET,
        CONTROL_MOTOR_MASK, CONTROL_ENCODER_MASK, output_enabled, driver_fault_mask,
        ACAR_BUILD_GIT_REVISION, ACAR_BUILD_GIT_DIRTY, ACAR_BUILD_SOURCE_SHA256);
    last_identity = now;
    if (identity_length > 0 && (size_t)identity_length < sizeof(identity_line) &&
        HAL_UART_Transmit_IT(&uart, (uint8_t *)identity_line,
                             (uint16_t)identity_length) == HAL_OK)
    {
      return;
    }
  }
#ifdef ACAR_HEADING_BENCH
  static char angle_line[512];static uint32_t last_angle_report;
  if(heading_status_requested||now-last_angle_report>=100U){
    size_t length=HeadingBenchReport(angle_line,sizeof(angle_line));
    if(length&&HAL_UART_Transmit_IT(&uart,(uint8_t*)angle_line,(uint16_t)length)==HAL_OK){
      last_angle_report=now;heading_status_requested=false;return;
    }
  }
#endif
#ifdef ACAR_PATH_BENCH
  static char path_line[PATH_BENCH_TELEMETRY_BYTES];static uint32_t last_path_report;
  if(path_status_requested||now-last_path_report>=100U){
    size_t length=PathBenchReport(path_line,sizeof(path_line));
    if(length&&HAL_UART_Transmit_IT(&uart,(uint8_t*)path_line,(uint16_t)length)==HAL_OK){
      last_path_report=now;path_status_requested=false;return;
    }
  }
#endif
  static char diagnostic_line[AC_DIAGNOSTIC_FRAME_BYTES];
  static uint32_t last_diagnostic_report;
  if (now - last_diagnostic_report >= 500U) {
    AcDiagnostic diagnostic = DiagnosticSnapshot(now);
    size_t length = AcDiagnostic_Format(diagnostic_line, sizeof(diagnostic_line), &diagnostic);
    if (length != 0U && HAL_UART_Transmit_IT(&uart, (uint8_t *)diagnostic_line,
                                           (uint16_t)length) == HAL_OK) {
      last_diagnostic_report = now;
      return;
    }
  }
#ifdef ACAR_MANUAL_DRIVE
  static char manual_line[256];
  static uint32_t last_manual_report;
  if (now - last_manual_report >= 200U) {
    AcManualStatus status = ManualStatus();
    uint32_t mode_mask = Lock();
    bool full_power = manual.full_power;
    Unlock(mode_mask);
    int length = snprintf(manual_line, sizeof(manual_line),
        "manual t=%lu session=%lu ackseq=%lu state=%lu faults=%lu valid=%lu reason=%lu calibrated=%u full_power=%u max_rpm=%u\r\n",
        (unsigned long)status.uptime, (unsigned long)status.session,
        (unsigned long)status.ackseq, (unsigned long)status.state,
        (unsigned long)status.faults, (unsigned long)status.valid,
        (unsigned long)status.reason, (unsigned)DIRECTION_CALIBRATED, (unsigned)full_power,
        (unsigned)(full_power ? AC_MANUAL_FULL_MAX_RPM : AC_MANUAL_NORMAL_MAX_RPM));
    if (length > 0 && (size_t)length < sizeof(manual_line) &&
        HAL_UART_Transmit_IT(&uart, (uint8_t *)manual_line, (uint16_t)length) == HAL_OK) {
      last_manual_report = now;
      return;
    }
  }
#endif
  if (HAL_GetTick() - last_report < 200U) { return; }
  EncoderBankReading readings[4];
  float duty[4];
  float cpr[4];
  int8_t signs[4];
  float references[4];
  float ramped_references[4];
  int8_t directions[4];
  SpeedControllerConfig gains[4];
  uint32_t mask = Lock();
  memcpy(readings, encoder_readings, sizeof(readings));
  memcpy(duty, supervisor.duty, sizeof(duty));
  memcpy(cpr, counts_per_revolution, sizeof(cpr));
  memcpy(signs, encoder_sign, sizeof(signs));
  memcpy(references, supervisor.targets, sizeof(references));
  memcpy(ramped_references, supervisor.ramped_target, sizeof(ramped_references));
  memcpy(directions, supervisor.direction, sizeof(directions));
  memcpy(gains, supervisor.enabled ? supervisor.config.speed : configuration.speed,
         sizeof(gains));
  uint32_t timestamp = sample_ms;
  unsigned state = supervisor.status;
  unsigned faults = supervisor.faults;
  unsigned driver_faults = supervisor.driver_fault_mask;
  uint32_t link_errors = uart_error_count;
  uint32_t link_isr_bits = uart_isr_bits;
  uint32_t link_rearm_failures = uart_rearm_failures;
  uint32_t link_tick_max_cycles = tick_max_cycles;
  Unlock(mask);
#ifdef ACAR_DRV8871_REAR_PAIR
  references[3] = references[2];
  ramped_references[3] = ramped_references[2];
  directions[3] = directions[2];
  gains[3] = gains[2];
  duty[3] = duty[2];
#endif

  size_t used = (size_t)snprintf(tx_line, sizeof(tx_line), "t=%lu ", (unsigned long)timestamp);
  for (unsigned wheel = 0; wheel < 4; ++wheel)
  {
    char position[21];
    Encoder_FormatPosition(position, readings[wheel].position);
    int length = snprintf(tx_line + used, sizeof(tx_line) - used,
                          "%s=%s A/B=%u/%u err=%lu%s", labels[wheel], position,
                          readings[wheel].a, readings[wheel].b,
                          (unsigned long)readings[wheel].read_errors,
                          wheel == 3 ? "\r\n" : " | ");
    if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
    used += (size_t)length;
  }
  unsigned valid_mask = 0;
  for (unsigned wheel = 0; wheel < 4; ++wheel)
  {
    if (ControlProfile_EncoderEnabled(wheel) && readings[wheel].valid)
    {
      valid_mask |= 1U << wheel;
    }
  }
  int length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "control state=%u faults=%u drivers=%u valid=%u rpm_milli=%ld,%ld,%ld,%ld duty_milli=%u,%u,%u,%u cpr_milli=%lu,%lu,%lu,%lu sign=%d,%d,%d,%d\r\n",
      state, faults, driver_faults, valid_mask,
      RpmMilli(readings[0].rpm), RpmMilli(readings[1].rpm),
      RpmMilli(readings[2].rpm), RpmMilli(readings[3].rpm),
      (unsigned)(duty[0] * 1000), (unsigned)(duty[1] * 1000),
      (unsigned)(duty[2] * 1000), (unsigned)(duty[3] * 1000),
      (unsigned long)(cpr[0] * 1000), (unsigned long)(cpr[1] * 1000),
      (unsigned long)(cpr[2] * 1000), (unsigned long)(cpr[3] * 1000),
      signs[0], signs[1], signs[2], signs[3]);
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "pid t=%lu ref_milli=%ld,%ld,%ld,%ld ramp_milli=%ld,%ld,%ld,%ld kp_bits=%lu,%lu,%lu,%lu ki_bits=%lu,%lu,%lu,%lu kd_bits=%lu,%lu,%lu,%lu",
      (unsigned long)timestamp,
      RpmMilli(references[0]), RpmMilli(references[1]),
      RpmMilli(references[2]), RpmMilli(references[3]),
      RpmMilli(ramped_references[0] * directions[0]),
      RpmMilli(ramped_references[1] * directions[1]),
      RpmMilli(ramped_references[2] * directions[2]),
      RpmMilli(ramped_references[3] * directions[3]),
      (unsigned long)FloatBits(gains[0].kp), (unsigned long)FloatBits(gains[1].kp),
      (unsigned long)FloatBits(gains[2].kp), (unsigned long)FloatBits(gains[3].kp),
      (unsigned long)FloatBits(gains[0].ki), (unsigned long)FloatBits(gains[1].ki),
      (unsigned long)FloatBits(gains[2].ki), (unsigned long)FloatBits(gains[3].ki),
      (unsigned long)FloatBits(gains[0].kd), (unsigned long)FloatBits(gains[1].kd),
      (unsigned long)FloatBits(gains[2].kd), (unsigned long)FloatBits(gains[3].kd));
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#ifdef ACAR_DRV8871_REAR_PAIR
  float physical_rpm[4];
  bool physical_valid[4];
  float feedback[4];
  bool feedback_valid[4];
  for (unsigned wheel = 0; wheel < 4; ++wheel)
  {
    physical_rpm[wheel] = readings[wheel].rpm;
    physical_valid[wheel] = readings[wheel].valid;
  }
  RearPair_MapFeedback(physical_rpm, physical_valid, feedback, feedback_valid);
  feedback[3] = feedback[2];
  feedback_valid[3] = feedback_valid[2];
  unsigned feedback_mask = 0U;
  for (unsigned wheel = 0; wheel < 4; ++wheel)
  {
    if (feedback_valid[wheel]) { feedback_mask |= 1U << wheel; }
  }
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      " groups=0,1,2,2 feedback_milli=%ld,%ld,%ld,%ld feedback_valid=%u\r\n",
      RpmMilli(feedback[0]), RpmMilli(feedback[1]),
      RpmMilli(feedback[2]), RpmMilli(feedback[3]), feedback_mask);
#else
  length = snprintf(tx_line + used, sizeof(tx_line) - used, "\r\n");
#endif
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#ifdef ACAR_DRV8871_BENCH
  /* Practice evidence: report the actual error used after reference shaping. */
  float active_reference = ramped_references[0] * directions[0];
  bool lf_valid = (valid_mask & 1U) != 0U;
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "loop t=%lu wheel=LF ref_milli=%ld ramp_milli=%ld measured_milli=%ld error_milli=%ld duty_milli=%u valid=%u\r\n",
      (unsigned long)timestamp, RpmMilli(references[0]),
      RpmMilli(active_reference), RpmMilli(readings[0].rpm),
      lf_valid ? RpmMilli(active_reference - readings[0].rpm) : 0L,
      (unsigned)(duty[0] * 1000.0f), lf_valid ? 1U : 0U);
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#endif
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "link t=%lu uart_errors=%lu isr_bits=%lu rearm_failures=%lu tick_max_cycles=%lu\r\n",
      (unsigned long)timestamp, (unsigned long)link_errors,
      (unsigned long)link_isr_bits, (unsigned long)link_rearm_failures,
      (unsigned long)link_tick_max_cycles);
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#ifdef ACAR_BMI088
  Bmi088Sample motion = ImuStm32_Sample();
  ImuStm32Info bus_info = ImuStm32_Info();
  AcImuFrame imu_frame = ImuStm32_Frame(diagnostics.record.boot_id, HAL_GetTick());
  size_t imu_length = AcImu_Format(tx_line + used, sizeof(tx_line) - used, &imu_frame);
  if (imu_length == 0U) { return; }
  used += imu_length;
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "imu t=%lu present=%u configured=%u valid=%u bias_valid=%u yaw_valid=%u cal=%u cal_n=%lu rejected=%lu acc_id=%u gyro_id=%u samples=%lu errors=%lu write_errors=%lu gaps=%lu fault=%u accel_milli=%ld,%ld,%ld gyro_milli=%ld,%ld,%ld bias_milli=%ld,%ld,%ld yaw_milli=%ld yaw_axis=2 yaw_sign=-1 bus=%u kernel=%lu bus_errors=%lu hal_error=%lu berr_cleared=%lu scl=%u sda=%u\r\n",
      (unsigned long)motion.timestamp_ms, (unsigned)motion.present,
      (unsigned)motion.configured, (unsigned)motion.sample_valid,
      (unsigned)motion.bias_valid, (unsigned)motion.yaw_valid,
      (unsigned)motion.calibration, (unsigned long)motion.calibration_samples,
      (unsigned long)motion.calibration_rejections, motion.accel_id, motion.gyro_id,
      (unsigned long)motion.samples, (unsigned long)motion.read_errors, (unsigned long)motion.write_errors,
      (unsigned long)motion.discontinuities, (unsigned)motion.fault,
      RpmMilli(motion.accel_mps2[0]), RpmMilli(motion.accel_mps2[1]), RpmMilli(motion.accel_mps2[2]),
      RpmMilli(motion.gyro_dps[0]), RpmMilli(motion.gyro_dps[1]), RpmMilli(motion.gyro_dps[2]),
      RpmMilli(motion.bias_dps[0]), RpmMilli(motion.bias_dps[1]), RpmMilli(motion.bias_dps[2]),
      RpmMilli(motion.yaw_degrees), (unsigned)bus_info.bus_initialized,
      (unsigned long)bus_info.kernel_hz, (unsigned long)bus_info.bus_errors,
      (unsigned long)bus_info.last_hal_error, (unsigned long)bus_info.berr_cleared,
      bus_info.scl, bus_info.sda);
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#ifdef ACAR_LIDAR_TIMED_STREAM
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "imu_bus_clear attempts=%lu successes=%lu failures=%lu max_pulses=9 stretch_ms=3 retry_limit=1\r\n",
      (unsigned long)bus_info.bus_clear_attempts, (unsigned long)bus_info.bus_clear_successes,
      (unsigned long)bus_info.bus_clear_failures);
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#endif
  char yaw[24] = "na";
  if (motion.yaw_valid) {
    long value = RpmMilli(motion.yaw_degrees);
    unsigned long magnitude = (unsigned long)(value < 0 ? -value : value);
    (void)snprintf(yaw, sizeof(yaw), "%s%lu.%03lu", value < 0 ? "-" : "",
                   magnitude / 1000UL, magnitude % 1000UL);
  }
  length = snprintf(tx_line + used, sizeof(tx_line) - used,
      "sensor t=%lu yaw=%s front=na\r\n", (unsigned long)motion.timestamp_ms, yaw);
  if (length <= 0 || (size_t)length >= sizeof(tx_line) - used) { return; }
  used += (size_t)length;
#endif
  if (HAL_UART_Transmit_IT(&uart, (uint8_t *)tx_line, (uint16_t)used) == HAL_OK)
  {
    last_report = HAL_GetTick();
  }
}

int main(void)
{
  uint32_t reset_flags = RCC->RSR;
  MotorDiagnostics_Init(&diagnostics, 0, reset_flags);
  __HAL_RCC_CLEAR_RESET_FLAGS();
  SystemCoreClockUpdate();
  HAL_Init();
  if (HAL_InitTick(7U) != HAL_OK) { Error_Handler(); }
  if (!MotorOutput_Init() || !EncoderBank_Init()) { Error_Handler(); }
  BoardLed_Init();
  MotorSupervisor_Init(&supervisor);
  Odometry_Init(&odometry);
#ifdef ACAR_AUTONOMY
  ACarFusedNavigationConfig fused_config=ACarFusedNavigation_DefaultConfig();
  if(!ACarFusedNavigation_Init(&fused,&fused_config))Error_Handler();
#endif
#ifdef ACAR_MANUAL_DRIVE
  ManualDrive_Init(&manual);
  manual_configuration.ramp_rpm_per_second = MANUAL_RAMP_RPM_PER_SECOND;
  manual_configuration.response = (MotorResponseConfig){
    .enabled = true, .min_target_rpm = MANUAL_RESPONSE_MIN_TARGET_RPM,
    .min_ramped_rpm = MANUAL_RESPONSE_MIN_RAMPED_RPM, .min_duty = MANUAL_RESPONSE_MIN_DUTY,
    .min_revolutions = MANUAL_RESPONSE_MIN_REVOLUTIONS, .window_ms = MANUAL_RESPONSE_WINDOW_MS
  };
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    manual_configuration.speed[wheel] = (SpeedControllerConfig){
      .kp = MANUAL_KP, .feedforward_gain = MANUAL_FEEDFORWARD,
      .output_limit = MANUAL_DUTY_LIMIT, .derivative_filter_seconds = 0.03f
    };
#ifdef ACAR_AUTONOMY
    /* Retain the wheel gains verified on the angular bench. GUI updates
       remain authoritative for both manual driving and route following. */
    manual_configuration.speed[wheel].kp=.002f;
    manual_configuration.speed[wheel].ki=.003f;
#endif
    manual_configuration.forward_phase[wheel] = (FORWARD_PHASE_MASK & (1U << wheel)) != 0U;
  }
#ifndef ACAR_HEADING_BENCH
  if (!ManualUart_Init()) { Error_Handler(); }
#endif
#endif
  __HAL_RCC_USART3_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {
    .Pin = GPIO_PIN_8 | GPIO_PIN_9, .Mode = GPIO_MODE_AF_PP,
    .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF7_USART3
  };
  HAL_GPIO_Init(GPIOD, &gpio);
  uart.Init = (UART_InitTypeDef){
    .BaudRate = 230400, .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16, .ClockPrescaler = UART_PRESCALER_DIV1
  };
  if (HAL_UART_Init(&uart) != HAL_OK) { Error_Handler(); }
  if (HAL_UARTEx_SetTxFifoThreshold(&uart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_SetRxFifoThreshold(&uart, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK ||
      HAL_UARTEx_EnableFifoMode(&uart) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  if (HAL_UART_Receive_IT(&uart, &rx_byte, 1) != HAL_OK) { Error_Handler(); }
#ifdef ACAR_BMI088
  (void)ImuStm32_Init();
#endif
#ifdef ACAR_LIDAR_C1
  LidarProbe_Init();
#endif
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  previous_cycles = DWT->CYCCNT;
  sample_ms = HAL_GetTick();
#ifdef ACAR_HEADING_BENCH
  (void)MotorDiagnostics_Identify(&diagnostics,ManualBootTag(sample_ms|1U,DWT->CYCCNT));
#endif
#ifdef ACAR_PCB4_PROFILE
  if (!Odometry_Configure(&odometry, ACAR_WHEEL_DIAMETER_MM, ACAR_TRACK_WIDTH_MM, odometry_cpr) ||
      !Odometry_Zero(&odometry, sample_ms)) { Error_Handler(); }
#endif
  ready = true;
  while (1)
  {
#ifdef ACAR_LIDAR_C1
    LidarProbe_SetSession(diagnostics.record.boot_id);
#ifdef ACAR_LIDAR_TIMED_STREAM
    uint32_t lidar_now=HAL_GetTick();
    AcNavigationPose lidar_pose=NavigationPose(lidar_now);
    (void)LidarPoseWitness_Add(&lidar_pose_history,&lidar_pose);
    bool lidar_expired=LidarRadioLease_Expired(&lidar_radio_lease,lidar_now);
    bool lidar_session_changed=lidar_radio_lease.active&&
        lidar_radio_lease.requests.last.car_session!=manual.session;
    if(lidar_expired||lidar_session_changed){
      LidarRadioLease_Stop(&lidar_radio_lease);LidarProbe_Stop(lidar_now);lidar_radio_pending=false;
    }
#endif
    LidarProbe_Process(HAL_GetTick());
#ifdef ACAR_LIDAR_TIMED_STREAM
    if(lidar_radio_lease.active&&!LidarProbe_Busy()){
      LidarRadioLease_Stop(&lidar_radio_lease);lidar_radio_pending=false;
    }
#endif
#endif
    ProcessCommand();
#if defined(ACAR_MANUAL_DRIVE) && !defined(ACAR_HEADING_BENCH)
    ProcessManual();
#endif
#ifdef ACAR_BMI088
    ImuStm32_Process();
#ifdef ACAR_AUTONOMY
    Bmi088Sample current_imu=ImuStm32_Sample();
    float clockwise=(current_imu.gyro_dps[IMU_STM32_YAW_AXIS]-current_imu.bias_dps[IMU_STM32_YAW_AXIS])*(float)IMU_STM32_YAW_SIGN;
    uint32_t imu_lock=Lock();
    gyro_ccw_rad_s=ACarFusedNavigation_GyroCwDpsToCcwRadS(clockwise);
    gyro_sample_ms=current_imu.timestamp_ms;
    gyro_ready=current_imu.present&&current_imu.configured&&current_imu.sample_valid&&
      current_imu.bias_valid&&current_imu.calibration==BMI088_CALIBRATED&&current_imu.fault==BMI088_FAULT_NONE;
    Unlock(imu_lock);
    ControllerCalibrationProcess(&current_imu,HAL_GetTick());
    uint32_t route_lock=Lock();ControllerRouteProcess(HAL_GetTick());Unlock(route_lock);
#endif
#endif
    Report();
#ifdef ACAR_LIDAR_C1
    if (!reply_pending && uart.gState == HAL_UART_STATE_READY) {
      static char lidar_line[448];
      size_t length = LidarProbe_PeekLine(lidar_line, sizeof(lidar_line));
      if (length && HAL_UART_Transmit_IT(&uart, (uint8_t *)lidar_line, (uint16_t)length) == HAL_OK) {
        LidarProbe_LineSent();
      }
    }
#endif
  }
}

void Error_Handler(void)
{
  RecordDiagnostic(AC_DIAG_SOURCE_INTERNAL);
  MotorOutput_Sleep();
  __disable_irq();
  while (1) {}
}
