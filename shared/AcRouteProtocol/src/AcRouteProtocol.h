#ifndef AC_ROUTE_PROTOCOL_H
#define AC_ROUTE_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "AcRouteLimits.h"

#define AC_ROUTE_CHUNK_POINTS 8U
#define AC_ROUTE_FRAME_BYTES 192U
#define AC_ROUTE_META_WIRE_BOUND 128U
#define AC_ROUTE_CHUNK_WIRE_BOUND 192U
#define AC_ROUTE_HOME_VALID 1U

typedef struct {
  uint32_t boot_id,frame_seq,car_session,revision,seq,time_ms,count;
  int32_t home_heading_mdeg;
  uint32_t flags,checksum32;
} AcRouteMeta;
typedef struct {
  uint32_t boot_id,frame_seq,car_session,revision,part_index,part_count,point_offset,point_count;
  int32_t x_mm[AC_ROUTE_CHUNK_POINTS],y_mm[AC_ROUTE_CHUNK_POINTS];
} AcRouteChunk;

static inline bool AcRoute_Newer(uint32_t current,uint32_t previous) {
  uint32_t delta=current-previous;return delta && delta<UINT32_C(0x80000000);
}
static inline uint32_t AcRoute_HashWord(uint32_t hash,uint32_t value) {
  for(unsigned byte=0;byte<4;byte++){hash^=(value>>(byte*8))&255U;hash*=UINT32_C(16777619);}return hash;
}
static inline uint32_t AcRoute_ChecksumBegin(const AcRouteMeta *m) {
  uint32_t h=UINT32_C(2166136261);const uint32_t words[]={m->boot_id,m->frame_seq,m->car_session,
    m->revision,m->count,(uint32_t)m->home_heading_mdeg,m->flags};
  for(unsigned i=0;i<7;i++) {
    h=AcRoute_HashWord(h,words[i]);
  }
  return h;
}
static inline uint32_t AcRoute_ChecksumPoint(uint32_t hash,int32_t x,int32_t y) {
  return AcRoute_HashWord(AcRoute_HashWord(hash,(uint32_t)x),(uint32_t)y);
}
static inline bool AcRoute_ValidMeta(const AcRouteMeta *m) {
  return m&&m->boot_id&&m->frame_seq&&m->car_session&&m->revision&&m->count<=32U&&
    m->home_heading_mdeg>=-180000&&m->home_heading_mdeg<=180000&&
    m->flags==(m->count?AC_ROUTE_HOME_VALID:0U)&& (m->count||m->home_heading_mdeg==0);
}
static inline bool AcRoute_ValidChunk(const AcRouteChunk *p) {
  if(!p||!p->boot_id||!p->frame_seq||!p->car_session||!p->revision||!p->part_count||
     p->part_count>4U||p->part_index>=p->part_count||p->point_offset!=p->part_index*8U||
     !p->point_count||p->point_count>8U||p->point_offset+p->point_count>32U||
     (p->part_index+1U<p->part_count&&p->point_count!=8U))return false;
  for(unsigned i=0;i<p->point_count;i++)if(p->x_mm[i]<-AC_ROUTE_MAX_COORD_MM||p->x_mm[i]>AC_ROUTE_MAX_COORD_MM||
     p->y_mm[i]<-AC_ROUTE_MAX_COORD_MM||p->y_mm[i]>AC_ROUTE_MAX_COORD_MM)return false;
  return true;
}
static inline uint16_t AcRoute_Crc16(const char *data,size_t length) {
  uint16_t crc=0xffffU;
  for(size_t i=0;i<length;i++){crc^=(uint16_t)((uint16_t)(uint8_t)data[i]<<8);
    for(unsigned bit=0;bit<8;bit++)crc=(uint16_t)(((uint32_t)crc<<1)^((crc&0x8000U)?0x1021U:0U));}
  return crc;
}
static inline bool AcRoute_Number(const char *text,size_t size,bool sign,uint32_t *u,int32_t *s) {
  if(!size) {
    return false;
  }
  bool negative=sign&&text[0]=='-';
  size_t i=negative?1U:0U;
  if(i==size) {
    return false;
  }
  uint32_t value=0,limit=sign?(negative?UINT32_C(2147483648):INT32_MAX):UINT32_MAX;
  for(;i<size;i++) {
    if(text[i]<'0'||text[i]>'9') {
      return false;
    }
    unsigned digit=(unsigned)(text[i]-'0');
    if(value>(limit-digit)/10U) {
      return false;
    }
    value=value*10U+digit;
  }
  if(sign) {
    *s=negative?(value==UINT32_C(2147483648)?INT32_MIN:-(int32_t)value):(int32_t)value;
  } else {
    *u=value;
  }
  return true;
}
static inline bool AcRoute_Read(const char *line,size_t length,char tag,uint32_t *u,int32_t *s,unsigned *count) {
  if(!line||!length||length>=AC_ROUTE_FRAME_BYTES)return false;
  if(line[length-1U]=='\n') {
    length--;
  }
  if(length&&line[length-1U]=='\r') {
    length--;
  }
  if(length<10U||line[0]!='@'||line[1]!=tag||line[2]!='1'||line[3]!=','||line[length-5U]!='*')return false;
  uint16_t crc=0;for(size_t i=length-4U;i<length;i++){char c=line[i];unsigned digit;
    if(c>='0'&&c<='9')digit=(unsigned)(c-'0');else if(c>='a'&&c<='f')digit=(unsigned)(c-'a'+10);
    else if(c>='A'&&c<='F')digit=(unsigned)(c-'A'+10);else return false;
    crc=(uint16_t)((crc<<4)|digit);}
  size_t end=length-5U,cursor=4U;unsigned field=0;
  if(AcRoute_Crc16(line+1,end-1U)!=crc)return false;
  while(cursor<end){if(field>=24U)return false;size_t start=cursor;
    while(cursor<end&&line[cursor]!=',')cursor++;
    bool sign=(tag=='R'&&field==7U)||(tag=='V'&&field>=8U);
    if(!AcRoute_Number(line+start,cursor-start,sign,&u[field],&s[field]))return false;
    field++;if(cursor<end){cursor++;if(cursor==end)return false;}}
  *count=field;return true;
}
static inline bool AcRoute_ParseMeta(const char *line,size_t length,AcRouteMeta *out) {
  uint32_t u[24]={0};int32_t s[24]={0};unsigned count;
  if(!out||!AcRoute_Read(line,length,'R',u,s,&count)||count!=10U)return false;
  AcRouteMeta m={u[0],u[1],u[2],u[3],u[4],u[5],u[6],s[7],u[8],u[9]};
  if(!AcRoute_ValidMeta(&m)) {
    return false;
  }
  *out=m;
  return true;
}
static inline bool AcRoute_ParseChunk(const char *line,size_t length,AcRouteChunk *out) {
  uint32_t u[24]={0};int32_t s[24]={0};unsigned count;
  if(!out||!AcRoute_Read(line,length,'V',u,s,&count)||count<10U||u[7]>8U||count!=8U+u[7]*2U)return false;
  AcRouteChunk p;memset(&p,0,sizeof(p));p.boot_id=u[0];p.frame_seq=u[1];p.car_session=u[2];p.revision=u[3];
  p.part_index=u[4];p.part_count=u[5];p.point_offset=u[6];p.point_count=u[7];
  for(unsigned i=0;i<p.point_count;i++){p.x_mm[i]=s[8U+i*2U];p.y_mm[i]=s[9U+i*2U];}
  if(!AcRoute_ValidChunk(&p)) {
    return false;
  }
  *out=p;
  return true;
}
static inline size_t AcRoute_Finish(char *out,size_t capacity,int length,size_t bound) {
  if(length<1||(size_t)length>=capacity||capacity-(size_t)length<7U||(size_t)length+6U>bound){if(capacity)out[0]=0;return 0;}
  uint16_t crc=AcRoute_Crc16(out+1,(size_t)length-1U);
  return snprintf(out+length,capacity-(size_t)length,"*%04X\n",(unsigned)crc)==6?(size_t)length+6U:0;
}
static inline size_t AcRoute_FormatMeta(char *out,size_t capacity,const AcRouteMeta *m) {
  if(!out||!AcRoute_ValidMeta(m))return 0;
  int n=snprintf(out,capacity,"@R1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRId32 ",%" PRIu32 ",%" PRIu32,
    m->boot_id,m->frame_seq,m->car_session,m->revision,m->seq,m->time_ms,m->count,m->home_heading_mdeg,m->flags,m->checksum32);
  return AcRoute_Finish(out,capacity,n,AC_ROUTE_META_WIRE_BOUND);
}
static inline size_t AcRoute_FormatChunk(char *out,size_t capacity,const AcRouteChunk *p) {
  if(!out||!AcRoute_ValidChunk(p))return 0;
  int n=snprintf(out,capacity,"@V1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
    p->boot_id,p->frame_seq,p->car_session,p->revision,p->part_index,p->part_count,p->point_offset,p->point_count);
  if(n<1||(size_t)n>=capacity)return 0;
  for(unsigned i=0;i<p->point_count;i++){int extra=snprintf(out+n,capacity-(size_t)n,",%" PRId32 ",%" PRId32,p->x_mm[i],p->y_mm[i]);
    if(extra<1||(size_t)extra>=capacity-(size_t)n){if(capacity)out[0]=0;return 0;}n+=extra;}
  return AcRoute_Finish(out,capacity,n,AC_ROUTE_CHUNK_WIRE_BOUND);
}
#endif
