#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../lidar_pose_witness.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static AcNavigationPose Pose(uint32_t seq,uint32_t time,int32_t x,int32_t heading)
{
  AcNavigationPose p={42U,2U,seq,time,1U,x,0,heading,68000U,200000U};return p;
}
static void OriginalWitnessesAndNoExtrapolation(void)
{
  LidarPoseWitnessHistory h;LidarPoseWitness_Init(&h);AcLidarPoseWitness out[3];
  AcNavigationPose p=Pose(1,1000,0,179000);assert(LidarPoseWitness_Add(&h,&p));
  assert(!LidarPoseWitness_Select(&h,42,1050,100,out));
  for(unsigned i=1;i<=10;++i){p=Pose(1U+i,1000+10U*i,(int32_t)i,179000+(int32_t)i*20);assert(LidarPoseWitness_Add(&h,&p));}
  assert(LidarPoseWitness_Select(&h,42,1050,100,out));
  assert(out[0].seq==1&&out[1].seq==6&&out[2].seq==11);
  assert(out[0].time_ms==1000&&out[1].time_ms==1050&&out[2].time_ms==1100);
  assert(out[1].x_mm==5&&out[1].heading_mdeg==179100);
  assert(!LidarPoseWitness_Select(&h,42,1040,100,out)&&out[0].valid==0);
  assert(!LidarPoseWitness_Select(&h,42,1060,100,out)&&out[2].valid==0);
  assert(!LidarPoseWitness_Select(&h,99,1050,100,out));
}
static void DenseOutAndBackMotionIsNotHidden(void)
{
  LidarPoseWitnessHistory h;LidarPoseWitness_Init(&h);AcLidarPoseWitness out[3];
  for(unsigned i=0;i<=10;++i){AcNavigationPose p=Pose(i+1U,1000+10U*i,i==3?20:0,0);assert(LidarPoseWitness_Add(&h,&p));}
  assert(!LidarPoseWitness_Select(&h,42,1050,100,out));
  assert(out[0].valid==0&&out[1].valid==0&&out[2].valid==0);
  LidarPoseWitness_Init(&h);
  for(unsigned i=0;i<=10;++i){AcNavigationPose p=Pose(i+1U,1000+10U*i,0,i==7?2000:0);assert(LidarPoseWitness_Add(&h,&p));}
  assert(!LidarPoseWitness_Select(&h,42,1050,100,out));
}
static void FramesInvalidityGapsAndCapacity(void)
{
  LidarPoseWitnessHistory h;LidarPoseWitness_Init(&h);AcLidarPoseWitness out[3];
  AcNavigationPose p=Pose(1,1000,0,0);assert(LidarPoseWitness_Add(&h,&p));
  p=Pose(2,1300,0,0);assert(LidarPoseWitness_Add(&h,&p));
  assert(!LidarPoseWitness_Select(&h,42,1150,100,out));
  p=Pose(3,1310,0,0);p.valid=0;assert(!LidarPoseWitness_Add(&h,&p)&&h.count==0);
  p=Pose(4,1320,0,0);assert(LidarPoseWitness_Add(&h,&p));
  p=Pose(5,1330,0,0);p.frame_seq=3;assert(LidarPoseWitness_Add(&h,&p)&&h.count==1);
  p=Pose(6,1340,0,0);assert(!LidarPoseWitness_Add(&h,&p)&&h.count==1);
  for(unsigned i=0;i<40;++i){p=Pose(7U+i,1400+10U*i,0,0);p.frame_seq=3;assert(LidarPoseWitness_Add(&h,&p));}
  assert(h.count==32U&&h.samples[0].time_ms==1480U);
  assert(LidarPoseWitness_Select(&h,42,1740,100,out));
  p=Pose(100,1790,10,0);p.frame_seq=3;assert(!LidarPoseWitness_Add(&h,&p)&&h.count==0);
}
static void TimestampWrapAndHeadingWrap(void)
{
  LidarPoseWitnessHistory h;LidarPoseWitness_Init(&h);AcLidarPoseWitness out[3];
  AcNavigationPose p=Pose(UINT32_MAX-1U,UINT32_MAX-49U,0,179500);assert(LidarPoseWitness_Add(&h,&p));
  p=Pose(UINT32_MAX,0U,0,-180000);assert(LidarPoseWitness_Add(&h,&p));
  p=Pose(0U,50U,0,-179500);assert(LidarPoseWitness_Add(&h,&p));
  assert(LidarPoseWitness_Select(&h,42,0U,100U,out));
  assert(out[0].time_ms==UINT32_MAX-49U&&out[2].seq==0);
  assert(!LidarPoseWitness_Select(&h,42,0U,0U,out));
  assert(!LidarPoseWitness_Select(NULL,42,0U,100U,out));
  assert(!LidarPoseWitness_Add(NULL,&p));LidarPoseWitness_Init(NULL);
}
int main(void)
{
  OriginalWitnessesAndNoExtrapolation();DenseOutAndBackMotionIsNotHidden();
  FramesInvalidityGapsAndCapacity();TimestampWrapAndHeadingWrap();
  puts("lidar_pose_witness_test: PASS");return 0;
}
