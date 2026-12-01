#include "lidar_pose_witness.h"
#include <math.h>
#include <string.h>

void LidarPoseWitness_Init(LidarPoseWitnessHistory *history)
{
  if(history)memset(history,0,sizeof(*history));
}

static bool SameEpoch(const AcNavigationPose *a,const AcNavigationPose *b)
{
  return a->boot_id==b->boot_id && a->frame_seq==b->frame_seq &&
      a->wheel_diameter_um==b->wheel_diameter_um && a->track_um==b->track_um;
}

bool LidarPoseWitness_Add(LidarPoseWitnessHistory *history,const AcNavigationPose *pose)
{
  if(!history)return false;
  if(!AcNavigation_ValidPose(pose)||!pose->valid){history->count=0U;return false;}
  if(history->count){
    const AcNavigationPose *last=&history->samples[history->count-1U];
    if(!SameEpoch(last,pose)){
      /* A retired frame in the current boot cannot reactivate old history. */
      if(last->boot_id==pose->boot_id && last->frame_seq!=pose->frame_seq &&
          AcLidar_TimeDelta(pose->frame_seq,last->frame_seq)<=0)return false;
      history->count=0U;
    }else{
      const int32_t elapsed=AcLidar_TimeDelta(pose->time_ms,last->time_ms);
      if(elapsed<0 || AcLidar_TimeDelta(pose->seq,last->seq)<=0)return false;
      if(elapsed==0){
        if(pose->x_mm!=last->x_mm||pose->y_mm!=last->y_mm||pose->heading_mdeg!=last->heading_mdeg)
          history->count=0U;
        return false;
      }
    }
  }
  if(history->count==LIDAR_POSE_WITNESS_SAMPLES){
    memmove(history->samples,history->samples+1U,
        (LIDAR_POSE_WITNESS_SAMPLES-1U)*sizeof(history->samples[0]));
    --history->count;
  }
  history->samples[history->count++]=*pose;
  return true;
}

static AcLidarPoseWitness Witness(const AcNavigationPose *p)
{
  AcLidarPoseWitness out={p->frame_seq,p->seq,p->time_ms,p->valid,
      p->x_mm,p->y_mm,p->heading_mdeg,p->wheel_diameter_um,p->track_um};
  return out;
}

bool LidarPoseWitness_Select(const LidarPoseWitnessHistory *history,uint32_t boot_id,
    uint32_t midpoint_ms,uint32_t duration_ms,AcLidarPoseWitness out[AC_LIDAR_PARTS])
{
  if(!out)return false;
  memset(out,0,sizeof(AcLidarPoseWitness)*AC_LIDAR_PARTS);
  if(!history||history->count<2U||history->count>LIDAR_POSE_WITNESS_SAMPLES||
      !boot_id||duration_ms<1U||duration_ms>1000U)return false;
  const uint32_t start=midpoint_ms-duration_ms/2U,end=start+duration_ms;
  int before=-1,after=-1,middle=-1;
  uint32_t nearest=UINT32_MAX;
  for(unsigned i=0;i<history->count;++i){
    const AcNavigationPose *p=&history->samples[i];
    if(!p->valid||p->boot_id!=boot_id||!SameEpoch(p,&history->samples[0]))return false;
    if(AcLidar_TimeDelta(start,p->time_ms)>=0)before=(int)i;
    if(after<0&&AcLidar_TimeDelta(p->time_ms,end)>=0)after=(int)i;
    const int32_t delta=AcLidar_TimeDelta(p->time_ms,midpoint_ms);
    const uint32_t distance=delta<0?(uint32_t)(-(int64_t)delta):(uint32_t)delta;
    if(distance<nearest){nearest=distance;middle=(int)i;}
  }
  if(before<0||after<0||middle<before||middle>after||before>=after)return false;
  double translation=0.0;
  uint32_t rotation=0U;
  for(int i=before+1;i<=after;++i){
    const AcNavigationPose *a=&history->samples[i-1],*b=&history->samples[i];
    const int32_t elapsed=AcLidar_TimeDelta(b->time_ms,a->time_ms);
    if(elapsed<=0||elapsed>(int32_t)LIDAR_POSE_WITNESS_BRACKET_MS)return false;
    const double dx=(double)b->x_mm-a->x_mm,dy=(double)b->y_mm-a->y_mm;
    translation+=hypot(dx,dy);
    int32_t turn=b->heading_mdeg-a->heading_mdeg;
    if(turn>180000)turn-=360000;
    if(turn<-180000)turn+=360000;
    rotation+=(uint32_t)(turn<0?-turn:turn);
  }
  if(translation>LIDAR_POSE_WITNESS_TRANSLATION_MM||rotation>LIDAR_POSE_WITNESS_ROTATION_MDEG)return false;
  AcLidarCloud bounds={0};
  bounds.boot_id=boot_id;bounds.probe=1U;bounds.seq=1U;bounds.time_ms=midpoint_ms;bounds.duration_ms=duration_ms;
  bounds.pose[0]=Witness(&history->samples[before]);
  bounds.pose[1]=Witness(&history->samples[middle]);
  bounds.pose[2]=Witness(&history->samples[after]);
  if(!AcLidar_CloudHasPose(&bounds))return false;
  memcpy(out,bounds.pose,sizeof(bounds.pose));
  return true;
}
