#include "AcRouteProtocol.h"
#include <assert.h>
#include <stdio.h>
int main(void){
  AcRouteMeta m={1,2,3,4,10,20,2,-90000,1,0},got;
  uint32_t hash=AcRoute_ChecksumBegin(&m);hash=AcRoute_ChecksumPoint(hash,-100,0);hash=AcRoute_ChecksumPoint(hash,0,200);
  assert(hash==UINT32_C(2719205062));
  m.checksum32=hash;char wire[AC_ROUTE_FRAME_BYTES];size_t n=AcRoute_FormatMeta(wire,sizeof(wire),&m);
  assert(n&&AcRoute_ParseMeta(wire,n,&got)&&memcmp(&m,&got,sizeof(m))==0);
  wire[9]^=1;assert(!AcRoute_ParseMeta(wire,n,&got));assert(AcRoute_FormatMeta(wire,12,&m)==0);
  m.count=33;assert(!AcRoute_ValidMeta(&m));m.count=0;assert(!AcRoute_ValidMeta(&m));
  m.home_heading_mdeg=0;m.flags=0;assert(AcRoute_ValidMeta(&m));
  m=(AcRouteMeta){UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,32,-180000,1,UINT32_MAX};
  n=AcRoute_FormatMeta(wire,sizeof(wire),&m);assert(n&&n<=AC_ROUTE_META_WIRE_BOUND);
  printf("R1 worst metadata: %zu bytes; fixture hash=%" PRIu32 "\n",n,hash);
  AcRouteChunk p,pgot;memset(&p,0,sizeof(p));
  p.boot_id=p.frame_seq=p.car_session=p.revision=UINT32_MAX;
  p.part_index=3;p.part_count=4;p.point_offset=24;p.point_count=8;
  for(unsigned i=0;i<8;i++)p.x_mm[i]=p.y_mm[i]=-AC_ROUTE_MAX_COORD_MM;
  n=AcRoute_FormatChunk(wire,sizeof(wire),&p);assert(n&&n<=AC_ROUTE_CHUNK_WIRE_BOUND);
  assert(AcRoute_ParseChunk(wire,n,&pgot)&&memcmp(&p,&pgot,sizeof(p))==0);
  printf("V1 worst chunk: %zu bytes; S1+R1+V1 bounded<=404 bytes\n",n);
  wire[11]^=1;assert(!AcRoute_ParseChunk(wire,n,&pgot));
  p.point_count=9;assert(!AcRoute_ValidChunk(&p));p.point_count=8;p.x_mm[0]=AC_ROUTE_MAX_COORD_MM+1;assert(!AcRoute_ValidChunk(&p));
  p.x_mm[0]=-AC_ROUTE_MAX_COORD_MM-1;assert(!AcRoute_ValidChunk(&p));
  p.x_mm[0]=AC_ROUTE_MAX_COORD_MM;assert(AcRoute_ValidChunk(&p));
  p.x_mm[0]=0;p.point_offset=23;assert(!AcRoute_ValidChunk(&p));
  p.point_offset=24;p.part_count=3;assert(!AcRoute_ValidChunk(&p));
  puts("Authoritative route CRC, signed fields, limits and wire budgets passed");return 0;
}
