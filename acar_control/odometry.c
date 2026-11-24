#include "odometry.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static const double pi = 3.14159265358979323846;
static uint32_t NextFrame(uint32_t value) { ++value; return value == 0U ? 1U : value; }

void Odometry_Init(Odometry *state)
{
  if (state != NULL) memset(state, 0, sizeof(*state));
}
bool Odometry_Configure(Odometry *state, float diameter, float track, const float cpr[4])
{
  if (state == NULL || cpr == NULL || !isfinite(diameter) || diameter < 10.0f || diameter > 1000.0f ||
      !isfinite(track) || track < 10.0f || track > 3000.0f) return false;
  for (unsigned wheel=0; wheel<4U; ++wheel) {
    if (!isfinite(cpr[wheel]) || cpr[wheel]<1.0f || cpr[wheel]>1000000.0f) return false;
  }
  state->wheel_diameter_mm=diameter; state->track_mm=track;
  for (unsigned wheel=0; wheel<4U; ++wheel) state->counts_per_rev[wheel]=cpr[wheel];
  state->configured=true; state->valid=false;
  state->x_mm=0; state->y_mm=0; state->heading_rad=0;
  state->frame_seq=NextFrame(state->frame_seq); ++state->seq;
  return true;
}
bool Odometry_Zero(Odometry *state, uint32_t now_ms)
{
  if (state == NULL || !state->configured) return false;
  state->x_mm=0; state->y_mm=0; state->heading_rad=0;
  state->frame_seq=NextFrame(state->frame_seq); ++state->seq;
  state->time_ms=now_ms; state->valid=true;
  return true;
}
void Odometry_Step(Odometry *state, const int16_t raw_delta[4], uint8_t valid_mask,
                    float elapsed_seconds, uint32_t now_ms)
{
  if (state == NULL) return;
  uint32_t gap=now_ms-state->time_ms;
  state->time_ms=now_ms; ++state->seq;
  if (!state->configured || !state->valid || raw_delta == NULL || valid_mask != 15U ||
      !isfinite(elapsed_seconds) || elapsed_seconds<=0.0f || elapsed_seconds>0.05f || gap==0U || gap>50U) {
    state->valid=false; return;
  }
  double wheel[4];
  static const int signs[4]={-1,1,-1,1};
  for (unsigned index=0; index<4U; ++index) {
    if (raw_delta[index]==INT16_MIN) { state->valid=false; return; }
    wheel[index]=(double)signs[index]*(double)raw_delta[index]*pi*state->wheel_diameter_mm/state->counts_per_rev[index];
  }
  const double left=(wheel[0]+wheel[2])/2.0, right=(wheel[1]+wheel[3])/2.0;
  const double distance=(left+right)/2.0, turn=(right-left)/state->track_mm;
  const double half=turn/2.0, sinc=fabs(half)<1e-9 ? 1.0-half*half/6.0 : sin(half)/half;
  const double x=state->x_mm+distance*sinc*cos(state->heading_rad+half);
  const double y=state->y_mm+distance*sinc*sin(state->heading_rad+half);
  const double heading=remainder(state->heading_rad+turn,2.0*pi);
  if (!isfinite(x) || !isfinite(y) || !isfinite(heading) || fabs(x)>1000000000.0 || fabs(y)>1000000000.0) {
    state->valid=false; return;
  }
  state->x_mm=x; state->y_mm=y; state->heading_rad=heading;
}
AcNavigationPose Odometry_Snapshot(const Odometry *state, uint32_t boot_id)
{
  AcNavigationPose pose={0}; pose.boot_id=boot_id;
  if (state == NULL) return pose;
  pose.frame_seq=state->frame_seq; pose.seq=state->seq; pose.time_ms=state->time_ms;
  pose.valid=state->valid && state->configured && boot_id!=0U ? 1U : 0U;
  pose.x_mm=(int32_t)lround(state->x_mm); pose.y_mm=(int32_t)lround(state->y_mm);
  pose.heading_mdeg=(int32_t)lround(state->heading_rad*180000.0/pi);
  pose.wheel_diameter_um=state->configured ? (uint32_t)lround(state->wheel_diameter_mm*1000.0) : 0U;
  pose.track_um=state->configured ? (uint32_t)lround(state->track_mm*1000.0) : 0U;
  return pose;
}
