#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/AcLidarProtocol.h"
#include "../../AcManualProtocol/src/AcManualProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static AcLidarCloud Sample(void)
{
  AcLidarCloud v;
  memset(&v,0,sizeof(v));
  v.boot_id=42U;v.probe=9U;v.seq=3U;v.time_ms=1050U;v.duration_ms=100U;
  for(unsigned i=0;i<180U;++i)v.bins[i]=(uint16_t)(i*359U);
  for(unsigned i=0;i<3U;++i){
    AcLidarPoseWitness p={2U,20U+i,1000U+50U*i,1U,-10+(int32_t)i*10,0,
        -180000+(int32_t)i,68000U,200000U};v.pose[i]=p;
  }
  return v;
}

static void BinaryRoundTripAndCanonicalLayout(void)
{
  AcLidarCloud v=Sample(),decoded;
  uint8_t bytes[AC_LIDAR_CLOUD_BINARY_BYTES+1U];
  memset(bytes,0xcc,sizeof(bytes));
  assert(AcLidar_CloudHasPose(&v));
  assert(AcLidar_EncodeCloudBinary(bytes,sizeof(bytes),&v)==488U);
  assert(bytes[488]==0xcc && bytes[0]==42 && bytes[4]==9);
  assert(bytes[20]==0 && bytes[21]==0 && bytes[22]==0x67 && bytes[23]==1);
  assert(bytes[380]==2 && bytes[384]==20 && bytes[396]==0xf6 && bytes[399]==0xff);
  assert(AcLidar_DecodeCloudBinary(bytes,488,&decoded));
  assert(decoded.time_ms==v.time_ms && decoded.bins[179]==v.bins[179]);
  assert(decoded.pose[0].x_mm==-10 && decoded.pose[2].time_ms==1100U);
  decoded.boot_id=99U;
  assert(!AcLidar_DecodeCloudBinary(bytes,487,&decoded) && decoded.boot_id==99U);
  assert(!AcLidar_DecodeCloudBinary(NULL,488,&decoded));
  assert(!AcLidar_EncodeCloudBinary(bytes,487,&v));
  bytes[16]=0;bytes[17]=0;bytes[18]=0;bytes[19]=0;
  assert(!AcLidar_DecodeCloudBinary(bytes,488,&decoded));
}

static void PartsRoundTripCrcAndExactBudget(void)
{
  AcLidarCloud v=Sample();char wire[AC_LIDAR_PART_BUFFER_BYTES];
  for(unsigned part=0;part<3U;++part){
    AcLidarPart p;size_t n=AcLidar_FormatCloudPart(wire,sizeof(wire),&v,part);
    assert(n && n<=394U && wire[n]=='\0' && wire[n-1]=='\n');
    assert(AcLidar_ParsePart(wire,n,&p));
    assert(p.part==part && p.pose.seq==v.pose[part].seq && p.bins[0]==v.bins[part*60U]);
    wire[10]=(wire[10]=='9'?'8':'9');
    assert(!AcLidar_ParsePart(wire,n,&p));
  }
  v.boot_id=v.probe=v.seq=v.time_ms=UINT32_MAX;v.duration_ms=1000U;
  for(unsigned i=0;i<3U;++i)v.pose[i].valid=0U;
  size_t n=AcLidar_FormatCloudPart(wire,sizeof(wire),&v,2U);
  assert(n==383U && n<=AC_LIDAR_PART_MAX_FORMATTED_BYTES);
  AcManualStatus status;memset(&status,0xff,sizeof(status));
  char s[AC_MANUAL_FRAME_BYTES];size_t length=AcManual_FormatStatus(s,sizeof(s),&status);
  assert(length==86U && n+length==469U && n+length<=480U);
  assert((n+length)*10000U/115200U<50U);
  char exact[384];assert(AcLidar_FormatCloudPart(exact,sizeof(exact),&v,2U)==n);
  assert(!AcLidar_FormatCloudPart(exact,sizeof(exact)-1U,&v,2U));
  n=AcLidar_FormatL2Part(wire,sizeof(wire),&v,2U);
  assert(n==310U && !strncmp(wire,"@L2,",4));
  printf("LiDAR UART maxima: L3=383, S1=86, total469 <=480, binary488\n");
}

static void PoseBindingAndTimeWrap(void)
{
  AcLidarCloud v=Sample();
  v.pose[1].frame_seq++;assert(!AcLidar_ValidCloud(&v));
  v=Sample();v.pose[2].track_um++;assert(!AcLidar_ValidCloud(&v));
  v=Sample();v.pose[0].time_ms=1001U;assert(!AcLidar_CloudHasPose(&v));
  v=Sample();v.pose[2].time_ms=1099U;assert(!AcLidar_ValidCloud(&v));
  v=Sample();v.pose[2].time_ms=1400U;assert(!AcLidar_ValidCloud(&v));
  v=Sample();v.pose[0].valid=0;assert(!AcLidar_ValidCloud(&v));
  v=Sample();v.pose[1].seq=v.pose[0].seq;assert(!AcLidar_ValidCloud(&v));
  v=Sample();v.pose[1]=v.pose[0];assert(AcLidar_ValidCloud(&v));
  v.pose[1].x_mm++;assert(!AcLidar_ValidCloud(&v));
  memset(v.pose,0,sizeof(v.pose));assert(AcLidar_ValidCloud(&v)&&!AcLidar_CloudHasPose(&v));
  v=Sample();v.time_ms=0U;
  v.pose[0].time_ms=UINT32_MAX-49U;v.pose[1].time_ms=0U;v.pose[2].time_ms=50U;
  assert(AcLidar_CloudHasPose(&v));
  v.pose[1].valid=2;assert(!AcLidar_ValidCloud(&v));
}

static void StatusRoundTripAndMalformed(void)
{
  AcLidarStatus v={UINT32_MAX,UINT32_MAX,UINT32_MAX,15U,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX},out;
  char line[AC_LIDAR_STATUS_BUFFER_BYTES];size_t n=AcLidar_FormatStatus(line,sizeof(line),&v);
  assert(n>0U && n<sizeof(line)&&AcLidar_ParseStatus(line,n,&out));
  assert(out.flags==15U && out.dropped==UINT32_MAX && out.boot_id==UINT32_MAX);
  line[n-2U]=line[n-2U]=='0'?'1':'0';assert(!AcLidar_ParseStatus(line,n,&out));
  v.flags=16;assert(!AcLidar_FormatStatus(line,sizeof(line),&v));
  v.flags=0;v.probe=v.token=0;assert(AcLidar_FormatStatus(line,sizeof(line),&v));
  v.boot_id=0;assert(!AcLidar_FormatStatus(line,sizeof(line),&v));
}

int main(void)
{
  BinaryRoundTripAndCanonicalLayout();PartsRoundTripCrcAndExactBudget();
  PoseBindingAndTimeWrap();StatusRoundTripAndMalformed();
  puts("AcLidarProtocol: PASS");return 0;
}
