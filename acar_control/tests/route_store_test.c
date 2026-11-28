#include "../route_store.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { CLIENT=11, CAR=22, BOOT=33, FRAME=55, TOKEN=123 };
static AcControlCommand Command(uint32_t op,uint32_t a,uint32_t b,uint32_t c)
{
  static uint32_t request=1;
  return (AcControlCommand){.client_session=CLIENT,.request=request++,
    .car_session=CAR,.boot_id=BOOT,.telemetry_sequence=44,.op=op,.a=a,.b=b,.c=c};
}
static AcControlResult Apply(RouteStore *r,uint32_t op,uint32_t a,uint32_t b,uint32_t c)
{AcControlCommand command=Command(op,a,b,c);return RouteStore_Apply(r,&command,CAR,BOOT,FRAME);}
static RouteStore Points(unsigned count)
{
  RouteStore r;RouteStore_Reset(&r);
  assert(Apply(&r,AC_CONTROL_PATH_BEGIN,count,TOKEN,FRAME)==AC_CONTROL_OK);
  for(unsigned i=0;i<count;i++)
    assert(Apply(&r,AC_CONTROL_PATH_POINT,3000U+i*20U,3000,i)==AC_CONTROL_OK);
  return r;
}
static uint32_t IndependentHash(const RouteStore *r)
{
  uint32_t words[6+2*PURE_PURSUIT_MAX_POINTS]={r->frame_seq,r->token,r->count,
    r->speed_mm_s,r->lookahead_mm,(uint32_t)r->home_heading_mdeg};
  for(unsigned i=0;i<r->count;i++){
    words[6+2*i]=(uint32_t)(int32_t)lroundf(r->points[i].x_m*1000);
    words[7+2*i]=(uint32_t)(int32_t)lroundf(r->points[i].y_m*1000);
  }
  uint32_t hash=2166136261U;
  for(unsigned w=0;w<6+2*r->count;w++)for(unsigned byte=0;byte<4;byte++)
    hash=(hash^((words[w]>>(8*byte))&255U))*16777619U;
  return hash;
}
static void SetConfiguration(RouteStore *r)
{
  assert(Apply(r,AC_CONTROL_PATH_CONFIG,80,200,TOKEN)==AC_CONTROL_OK);
  assert(Apply(r,AC_CONTROL_PATH_HOME,168000,TOKEN,0)==AC_CONTROL_OK);
  assert(r->home_heading_mdeg==-12000);
}
static void AtomicCommitAndImmutability(void)
{
  RouteStore r=Points(4);assert(!r.committed&&RouteStore_Checksum(&r)==0);
  assert(Apply(&r,AC_CONTROL_PATH_START,TOKEN,FRAME,0)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,4,0)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_CONFIG,80,200,TOKEN)==AC_CONTROL_OK);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,4,0)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_HOME,168000,TOKEN,0)==AC_CONTROL_OK);
  const uint32_t hash=RouteStore_Checksum(&r);assert(hash==IndependentHash(&r));
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,4,hash^1U)==AC_CONTROL_RANGE&&!r.committed);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN+1,4,hash)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,3,hash)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,4,hash)==AC_CONTROL_OK&&r.committed&&r.checksum==hash);
  RouteStore committed=r;
  assert(Apply(&r,AC_CONTROL_PATH_POINT,3500,3000,3)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_CONFIG,100,300,TOKEN)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_HOME,180000,TOKEN,0)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,4,hash)==AC_CONTROL_STATE);
  assert(memcmp(&r,&committed,sizeof(r))==0);
  assert(Apply(&r,AC_CONTROL_PATH_START,TOKEN,FRAME,0)==AC_CONTROL_OK);
  assert(Apply(&r,AC_CONTROL_PATH_START,TOKEN+1,FRAME,0)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_START,TOKEN,FRAME+1,0)==AC_CONTROL_STATE);
  assert(memcmp(&r,&committed,sizeof(r))==0);
}
static void SequentialOwnerAndFrameGuards(void)
{
  RouteStore r;RouteStore_Reset(&r);
  assert(Apply(&r,AC_CONTROL_PATH_BEGIN,2,TOKEN,FRAME)==AC_CONTROL_OK);
  RouteStore before=r;
  assert(Apply(&r,AC_CONTROL_PATH_POINT,3000,3000,1)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_CONFIG,80,200,TOKEN)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_HOME,180000,TOKEN,0)==AC_CONTROL_STATE);
  assert(memcmp(&r,&before,sizeof(r))==0);
  AcControlCommand command=Command(AC_CONTROL_PATH_POINT,3000,3000,0);command.client_session++;
  assert(RouteStore_Apply(&r,&command,CAR,BOOT,FRAME)==AC_CONTROL_IDENTITY);
  command=Command(AC_CONTROL_PATH_POINT,3000,3000,0);
  assert(RouteStore_Apply(&r,&command,CAR+1,BOOT,FRAME)==AC_CONTROL_IDENTITY);
  assert(RouteStore_Apply(&r,&command,CAR,BOOT+1,FRAME)==AC_CONTROL_IDENTITY);
  assert(RouteStore_Apply(&r,&command,CAR,BOOT,FRAME+1)==AC_CONTROL_IDENTITY);
  assert(Apply(&r,AC_CONTROL_PATH_BEGIN,2,TOKEN,FRAME+1)==AC_CONTROL_IDENTITY);
  assert(memcmp(&r,&before,sizeof(r))==0);
  assert(Apply(&r,AC_CONTROL_PATH_POINT,0,6000,0)==AC_CONTROL_OK);
  assert(fabsf(r.points[0].x_m+3)<.000001f&&fabsf(r.points[0].y_m-3)<.000001f);
  before=r;assert(Apply(&r,AC_CONTROL_PATH_POINT,0,6000,0)==AC_CONTROL_STATE);
  assert(memcmp(&r,&before,sizeof(r))==0);
  assert(Apply(&r,AC_CONTROL_PATH_POINT,6000,0,1)==AC_CONTROL_OK);
  assert(Apply(&r,AC_CONTROL_PATH_POINT,3000,3000,2)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_CONFIG,80,200,TOKEN+1)==AC_CONTROL_STATE);
  assert(Apply(&r,AC_CONTROL_PATH_HOME,180000,TOKEN+1,0)==AC_CONTROL_STATE);
  assert(RouteStore_Current(&r,CAR,BOOT,FRAME));
  assert(!RouteStore_Current(&r,CAR,BOOT,FRAME+1));
  assert(!RouteStore_Current(&r,CAR,BOOT+1,FRAME));
  assert(!RouteStore_Current(&r,CAR+1,BOOT,FRAME));
}
static void BoundsResetAndReplacement(void)
{
  RouteStore r=Points(32);SetConfiguration(&r);
  assert(r.count==PURE_PURSUIT_MAX_POINTS);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,32,RouteStore_Checksum(&r))==AC_CONTROL_OK);
  RouteStore before=r;
  assert(Apply(&r,AC_CONTROL_PATH_BEGIN,33,TOKEN,FRAME)==AC_CONTROL_IDENTITY);
  assert(Apply(&r,AC_CONTROL_PATH_BEGIN,1,TOKEN,FRAME)==AC_CONTROL_IDENTITY);
  assert(Apply(&r,AC_CONTROL_PATH_POINT,6001,3000,0)==AC_CONTROL_IDENTITY);
  assert(memcmp(&r,&before,sizeof(r))==0);
  assert(Apply(&r,AC_CONTROL_PATH_INVALIDATE,0,0,0)==AC_CONTROL_OK);
  RouteStore empty={0};assert(memcmp(&r,&empty,sizeof(r))==0);
  assert(!RouteStore_Current(&r,CAR,BOOT,FRAME));
  assert(Apply(&r,AC_CONTROL_PATH_START,TOKEN,FRAME,0)==AC_CONTROL_IDENTITY);
  r=Points(2);assert(Apply(&r,AC_CONTROL_PATH_HOME,180000,TOKEN,0)==AC_CONTROL_OK);
  assert(Apply(&r,AC_CONTROL_PATH_COMMIT,TOKEN,2,0)==AC_CONTROL_STATE); /* Missing CONFIG. */
  SetConfiguration(&r);before=r;
  AcControlCommand begin=Command(AC_CONTROL_PATH_BEGIN,3,TOKEN+1,FRAME);begin.client_session=CLIENT+1;
  assert(RouteStore_Apply(&r,&begin,CAR,BOOT,FRAME)==AC_CONTROL_OK);
  assert(r.count==0&&!r.committed&&!r.config_set&&!r.home_set&&r.token==TOKEN+1);
  assert(r.client_session==CLIENT+1&&before.count==2);
  RouteStore_Reset(&r);RouteStore_Reset(NULL);
  assert(RouteStore_Checksum(NULL)==0&&memcmp(&r,&empty,sizeof(r))==0);
}
int main(void)
{
  AtomicCommitAndImmutability();SequentialOwnerAndFrameGuards();BoundsResetAndReplacement();
  puts("route store atomic staging, owner/frame, ordering, checksum, bounds and reset tests passed");return 0;
}
