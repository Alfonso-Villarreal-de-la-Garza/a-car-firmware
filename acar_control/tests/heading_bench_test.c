#include "../heading_bench.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
  AngleBenchCommand command;
  assert(AngleBench_Parse("ANGLE STATUS",&command)&&command.op==ANGLE_STATUS);
  assert(AngleBench_Parse("ANGLE ZERO\r\n",&command)&&command.op==ANGLE_ZERO);
  assert(AngleBench_Parse("ANGLE HB",&command)&&command.op==ANGLE_HEARTBEAT);
  assert(AngleBench_Parse("ANGLE STOP",&command)&&command.op==ANGLE_STOP);
  assert(AngleBench_Parse("ANGLE START -180",&command)&&command.op==ANGLE_START&&command.values[0]==-180);
  assert(AngleBench_Parse("ANGLE START 180",&command)&&command.values[0]==180);
  assert(AngleBench_Parse("ANGLE START 0",&command)&&command.values[0]==0);
  assert(AngleBench_Parse("ANGLE PID 1.5 0 .15",&command)&&command.op==ANGLE_PID&&command.values[1]==0);
  assert(AngleBench_Parse("ANGLE PID .001 3 3",&command));
  const char *invalid[]={"","ANGLE","ANGLE start 0","ANGLE START 181","ANGLE START -180.01",
    "ANGLE START nan","ANGLE START inf","ANGLE START 0;ARM","ANGLE START 0 extra",
    "ANGLE PID 0 1 0","ANGLE PID .0009 0 0","ANGLE PID 10.01 0 0","ANGLE PID 1 -1 0",
    "ANGLE PID 1 0 3.001","ANGLE PID nan 0 0","ANGLE PID 1 0 0 0","ANGLE ZERO NOW",
    "@C1,7", "ARM", "SET 0 0 0 0", "ANGLE STATUS\nANGLE START 0"};
  for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);i++){
    command.op=ANGLE_START;assert(!AngleBench_Parse(invalid[i],&command));assert(command.op==ANGLE_INVALID);
  }
  char long_line[140];memset(long_line,' ',sizeof(long_line));long_line[139]=0;
  assert(!AngleBench_Parse(long_line,&command));assert(!AngleBench_Parse(NULL,&command));
  assert(!AngleBench_Parse("ANGLE STOP",NULL));
  char wire[512];AngleBenchTelemetry value={.time_ms=UINT32_MAX,.target_deg=-180,
    .yaw_deg=179,.error_deg=1,.rate_dps=-500,.turn_rad_s=-.6f,.integral_rad_s=.4f,
    .kp=1.5f,.ki=0,.kd=.15f,.state=1,.valid=true,.enabled=true};
  size_t n=AngleBench_Format(wire,sizeof(wire),&value);
  assert(n>0&&n<sizeof(wire)&&strlen(wire)==n);
  assert(strstr(wire,"target_deg=-180.000")&&strstr(wire,"error_deg=1.000")&&strstr(wire,"valid=1 enabled=1"));
  char tiny[10];assert(!AngleBench_Format(tiny,sizeof(tiny),&value)&&tiny[0]==0);
  value.yaw_deg=NAN;assert(!AngleBench_Format(wire,sizeof(wire),&value)&&wire[0]==0);
  assert(!AngleBench_Format(NULL,1,&value));
  puts("USB ANGLE parser bounds, nonfinite rejection, command isolation and telemetry tests passed");
  return 0;
}
