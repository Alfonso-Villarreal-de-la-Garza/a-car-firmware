#include "../pcb_autonomy_guard.h"
#include "../xbox_home_config.h"
#include "../xbox_route.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static bool StopDue(const MotorSupervisor *motor,const ACarFusedNavigation *nav,
    const XboxRouteGuard *guard,uint32_t now)
{
  return PcbDiagnostic_StopDueForAutonomy(motor,nav,now,false,false,false,true,2U,
      XboxRouteGuard_Fresh(guard,5U,now));
}

int main(void)
{
  const float zero[4]={0};
  const bool valid[4]={true,true,true,true};
  const float turn[4]={-.168f,.168f,-.168f,.168f};
  MotorSupervisorConfig config={.ramp_rpm_per_second=200.0f,
    .response={.enabled=true,.min_target_rpm=8,.min_ramped_rpm=5,
      .min_duty=.08f,.min_revolutions=.02f,.window_ms=1000U}};
  for(unsigned w=0;w<4;++w)config.speed[w]=(SpeedControllerConfig){
    .kp=.002f,.ki=.003f,.feedforward_gain=.003f,
    .output_limit=ACAR_AUTONOMY_XBOX_OUTPUT_LIMIT,.static_feedforward=.14f};
  MotorSupervisor motor;MotorSupervisor_Init(&motor);
  for(uint32_t now=0;now<=500U;now+=10U)
    MotorSupervisor_Update(&motor,zero,valid,0U,now,.01f);
  assert(MotorSupervisor_Command(&motor,turn,500U));
  assert(MotorSupervisor_Arm(&motor,&config,500U));
  ACarFusedNavigation nav={.configured=true,.valid=true,.state=ACAR_FUSED_RUNNING,
    .mode=ACAR_FUSED_PATH};
  nav.mission.configured=true;nav.mission.circuit_mode=true;
  nav.mission.pursuit_config=ACarXboxCircuitConfig();
  memcpy(nav.target_rpm,turn,sizeof(turn));
  XboxRouteGuard guard;XboxRouteGuard_Begin(&guard,5U,100U,500U);

  /* Reproduce the captured failure at first ARM: the USB envelope rejects
   * four .85 PID configs, while the explicit guarded Xbox dispatch accepts. */
  assert(PcbDiagnostic_StopDueForOwner(motor.config.speed,500U,501U,false,false,false));
  assert(!StopDue(&motor,&nav,&guard,501U));
  MotorSupervisor snapshot=motor;
  assert(!StopDue(&motor,&nav,&guard,501U));
  assert(memcmp(&snapshot,&motor,sizeof(motor))==0); /* Observation never arms/resets. */

  /* Permission and ownership cannot be inferred from a retained route. */
  assert(PcbDiagnostic_StopDueForAutonomy(&motor,&nav,501U,false,false,true,true,2U,true));
  assert(PcbDiagnostic_StopDueForAutonomy(&motor,&nav,501U,false,false,false,false,2U,true));
  assert(PcbDiagnostic_StopDueForAutonomy(&motor,&nav,501U,false,false,false,true,1U,true));
  assert(PcbDiagnostic_StopDueForAutonomy(&motor,&nav,501U,true,false,false,true,2U,true));
  assert(PcbDiagnostic_StopDueForAutonomy(&motor,&nav,501U,false,true,false,true,2U,true));
  assert(StopDue(&motor,NULL,&guard,501U));
  nav.state=ACAR_FUSED_STOPPED;assert(StopDue(&motor,&nav,&guard,501U));nav.state=ACAR_FUSED_RUNNING;
  nav.mode=ACAR_FUSED_HEADING;assert(StopDue(&motor,&nav,&guard,501U));nav.mode=ACAR_FUSED_PATH;
  nav.valid=false;assert(StopDue(&motor,&nav,&guard,501U));nav.valid=true;
  nav.mission.circuit_mode=false;assert(StopDue(&motor,&nav,&guard,501U));nav.mission.circuit_mode=true;
  nav.mission.pursuit_config.limit_policy=PURE_PURSUIT_POLICY_LEGACY;
  assert(StopDue(&motor,&nav,&guard,501U));nav.mission.pursuit_config=ACarXboxCircuitConfig();
  nav.mission.pursuit_config.adaptive_speed=false;
  assert(StopDue(&motor,&nav,&guard,501U));nav.mission.pursuit_config=ACarXboxCircuitConfig();

  /* The route's exact actuator envelope still applies during this exception. */
  nav.mission.pursuit_config.max_turn_rad_s=.6f;
  assert(StopDue(&motor,&nav,&guard,501U));nav.mission.pursuit_config=ACarXboxCircuitConfig();
  nav.mission.pursuit_config.max_wheel_rpm=264.1f;
  assert(StopDue(&motor,&nav,&guard,501U));nav.mission.pursuit_config=ACarXboxCircuitConfig();
  for(unsigned w=0;w<4;++w){
    motor.config.speed[w].output_limit=.851f;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
    motor.config.speed[w].output_limit=NAN;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
    nav.target_rpm[w]=264.1f;assert(StopDue(&motor,&nav,&guard,501U));nav.target_rpm[w]=turn[w];
    motor.targets[w]=-264.1f;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
    motor.ramped_target[w]=264.1f;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
    motor.duty[w]=.851f;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
    motor.targets[w]=NAN;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
  }
  motor.faults=MOTOR_FAULT_RESPONSE;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
  motor.live_driver_fault_mask=1U;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
  motor.live_feedback_valid_mask=7U;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;
  motor.last_update_ms=450U;assert(StopDue(&motor,&nav,&guard,501U));motor=snapshot;

  /* A real 150-ms controller packet expiry still stops, even with fresh
   * wheel feedback; observing the route cannot renew that lease. */
  MotorSupervisor_Update(&motor,zero,valid,0U,640U,.01f);
  assert(StopDue(&motor,&nav,&guard,650U));
  XboxRouteGuard_Begin(&guard,5U,100U,650U);
  assert(!StopDue(&motor,&nav,&guard,650U));
  XboxRouteGuard_Stop(&guard);assert(StopDue(&motor,&nav,&guard,650U));

  /* USB single-wheel feedforward diagnostics retain their original 3-s
   * ARM-anchored deadline and cannot claim the Xbox exemption. */
  MotorSupervisor usb={.armed_ms=100U};
  usb.config.speed[1]=(SpeedControllerConfig){.feedforward_gain=1,.output_limit=1};
  assert(!PcbDiagnostic_StopDueForAutonomy(&usb,NULL,3099U,false,false,true,false,0U,false));
  assert(PcbDiagnostic_StopDueForAutonomy(&usb,NULL,3100U,false,false,true,false,0U,false));
  assert(PcbDiagnostic_StopDueForAutonomy(&usb,&nav,3100U,false,false,true,true,2U,true));
  puts("PCB production autonomous/USB diagnostic owner dispatch checks passed");
  return 0;
}
