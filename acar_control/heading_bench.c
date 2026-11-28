#include "heading_bench.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool Number(const char *text, float *out)
{
  char *end;
  *out=strtof(text,&end);
  return *text && !*end && isfinite(*out);
}
bool AngleBench_Parse(const char *line, AngleBenchCommand *out)
{
  if (!out) return false;
  *out=(AngleBenchCommand){0};
  if (!line || strlen(line)>=128U) return false;
  char copy[128];strcpy(copy,line);
  char *tokens[6];unsigned count=0;
  for(char *token=strtok(copy," \t\r\n");token;token=strtok(NULL," \t\r\n")){
    if(count==6U)return false;
    tokens[count++]=token;
  }
  if(count<2U||strcmp(tokens[0],"ANGLE"))return false;
  AngleBenchCommand command={0};
  if(count==2U){
    if(!strcmp(tokens[1],"STATUS"))command.op=ANGLE_STATUS;
    else if(!strcmp(tokens[1],"ZERO"))command.op=ANGLE_ZERO;
    else if(!strcmp(tokens[1],"HB"))command.op=ANGLE_HEARTBEAT;
    else if(!strcmp(tokens[1],"STOP"))command.op=ANGLE_STOP;
  }else if(count==3U&&!strcmp(tokens[1],"START")&&Number(tokens[2],&command.values[0])&&
      command.values[0]>=-180&&command.values[0]<=180)command.op=ANGLE_START;
  else if(count==5U&&!strcmp(tokens[1],"PID")&&Number(tokens[2],&command.values[0])&&
      Number(tokens[3],&command.values[1])&&Number(tokens[4],&command.values[2])&&
      command.values[0]>=.001f&&command.values[0]<=10&&command.values[1]>=0&&
      command.values[1]<=3&&command.values[2]>=0&&command.values[2]<=3)command.op=ANGLE_PID;
  if(command.op==ANGLE_INVALID)return false;
  *out=command;return true;
}
size_t AngleBench_Format(char *out,size_t capacity,const AngleBenchTelemetry *v)
{
  if(!out||!capacity)return 0;
  out[0]='\0';
  if(!v)return 0;
  const float values[]={v->target_deg,v->yaw_deg,v->error_deg,v->rate_dps,
    v->turn_rad_s,v->integral_rad_s,v->kp,v->ki,v->kd};
  for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);i++)if(!isfinite(values[i]))return 0;
  int n=snprintf(out,capacity,
    "angle t=%lu target_deg=%.3f yaw_deg=%.3f error_deg=%.3f rate_dps=%.3f turn_rad_s=%.4f integral_rad_s=%.4f kp=%.6g ki=%.6g kd=%.6g state=%lu reason=%lu holding=%u valid=%u enabled=%u faults=%lu\r\n",
    (unsigned long)v->time_ms,(double)v->target_deg,(double)v->yaw_deg,(double)v->error_deg,
    (double)v->rate_dps,(double)v->turn_rad_s,(double)v->integral_rad_s,
    (double)v->kp,(double)v->ki,(double)v->kd,(unsigned long)v->state,
    (unsigned long)v->reason,v->holding?1U:0U,v->valid?1U:0U,v->enabled?1U:0U,
    (unsigned long)v->faults);
  if(n<0||(size_t)n>=capacity){out[0]='\0';return 0;}
  return (size_t)n;
}
