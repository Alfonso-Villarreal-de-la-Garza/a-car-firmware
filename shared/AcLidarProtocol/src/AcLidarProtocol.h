#ifndef AC_LIDAR_PROTOCOL_H
#define AC_LIDAR_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "../../AcNavigationProtocol/src/AcNavigationProtocol.h"

#define AC_LIDAR_BINS 180U
#define AC_LIDAR_PARTS 3U
#define AC_LIDAR_BINS_PER_PART 60U
#define AC_LIDAR_WITNESS_BYTES 36U
#define AC_LIDAR_CLOUD_BINARY_BYTES 488U
#define AC_LIDAR_PART_MAX_FORMATTED_BYTES 394U
#define AC_LIDAR_PART_BUFFER_BYTES (AC_LIDAR_PART_MAX_FORMATTED_BYTES + 1U)
#define AC_LIDAR_STATUS_FIELDS 8U
#define AC_LIDAR_STATUS_BINARY_BYTES 32U
#define AC_LIDAR_STATUS_BUFFER_BYTES 128U

typedef struct {
  uint32_t frame_seq, seq, time_ms, valid;
  int32_t x_mm, y_mm, heading_mdeg;
  uint32_t wheel_diameter_um, track_um;
} AcLidarPoseWitness;

typedef struct {
  uint32_t boot_id, probe, seq, time_ms, duration_ms;
  uint16_t bins[AC_LIDAR_BINS];
  AcLidarPoseWitness pose[AC_LIDAR_PARTS];
} AcLidarCloud;

typedef struct {
  uint32_t boot_id, probe, seq, time_ms, duration_ms, part;
  uint16_t bins[AC_LIDAR_BINS_PER_PART];
  AcLidarPoseWitness pose;
} AcLidarPart;

typedef struct {
  uint32_t boot_id, seq, time_ms, flags, probe, token, errors, dropped;
} AcLidarStatus;

static inline int32_t AcLidar_TimeDelta(uint32_t a, uint32_t b) {
  uint32_t bits = a - b;
  int32_t value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}
static inline uint32_t AcLidar_SignedBits(int32_t value) {
  uint32_t bits; memcpy(&bits, &value, sizeof(bits)); return bits;
}
static inline int32_t AcLidar_BitsSigned(uint32_t bits) {
  int32_t value; memcpy(&value, &bits, sizeof(value)); return value;
}
static inline uint32_t AcLidar_Read32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
      ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline void AcLidar_Write32(uint8_t *p, uint32_t value) {
  p[0]=(uint8_t)value; p[1]=(uint8_t)(value>>8);
  p[2]=(uint8_t)(value>>16); p[3]=(uint8_t)(value>>24);
}
static inline bool AcLidar_ValidWitness(const AcLidarPoseWitness *p) {
  return p && p->valid <= 1U &&
      AcNavigation_Coordinates(p->x_mm,p->y_mm,p->heading_mdeg) &&
      AcNavigation_Geometry(p->wheel_diameter_um,p->track_um) &&
      (!p->valid || (p->frame_seq && p->wheel_diameter_um));
}
static inline bool AcLidar_SameWitness(const AcLidarPoseWitness *a,const AcLidarPoseWitness *b) {
  return a->frame_seq==b->frame_seq && a->seq==b->seq && a->time_ms==b->time_ms &&
      a->valid==b->valid && a->x_mm==b->x_mm && a->y_mm==b->y_mm &&
      a->heading_mdeg==b->heading_mdeg && a->wheel_diameter_um==b->wheel_diameter_um &&
      a->track_um==b->track_um;
}
static inline bool AcLidar_CloudHasPose(const AcLidarCloud *v) {
  if (!v || !v->boot_id || !v->probe || !v->seq || v->duration_ms<1U || v->duration_ms>1000U)
    return false;
  for (unsigned n=0;n<AC_LIDAR_PARTS;++n) {
    const AcLidarPoseWitness *p=&v->pose[n];
    if (!AcLidar_ValidWitness(p) || !p->valid ||
        p->frame_seq!=v->pose[0].frame_seq ||
        p->wheel_diameter_um!=v->pose[0].wheel_diameter_um ||
        p->track_um!=v->pose[0].track_um) return false;
  }
  const uint32_t start=v->time_ms-v->duration_ms/2U;
  const uint32_t end=start+v->duration_ms;
  const int32_t left=AcLidar_TimeDelta(start,v->pose[0].time_ms);
  const int32_t right=AcLidar_TimeDelta(v->pose[2].time_ms,end);
  const int32_t first=AcLidar_TimeDelta(v->pose[1].time_ms,v->pose[0].time_ms);
  const int32_t last=AcLidar_TimeDelta(v->pose[2].time_ms,v->pose[1].time_ms);
  for(unsigned n=1U;n<AC_LIDAR_PARTS;++n){
    const int32_t span=AcLidar_TimeDelta(v->pose[n].time_ms,v->pose[n-1U].time_ms);
    if(span==0 && !AcLidar_SameWitness(&v->pose[n],&v->pose[n-1U]))return false;
    if(span>0 && AcLidar_TimeDelta(v->pose[n].seq,v->pose[n-1U].seq)<=0)return false;
  }
  return left>=0 && left<=250 && right>=0 && right<=250 &&
      first>=0 && first<=250 && last>=0 && last<=250;
}
static inline bool AcLidar_ValidCloud(const AcLidarCloud *v) {
  if (!v || !v->boot_id || !v->probe || !v->seq || v->duration_ms<1U || v->duration_ms>1000U)
    return false;
  for (unsigned n=0;n<AC_LIDAR_PARTS;++n)
    if (!AcLidar_ValidWitness(&v->pose[n])) return false;
  if (!v->pose[0].valid && !v->pose[1].valid && !v->pose[2].valid) return true;
  return AcLidar_CloudHasPose(v);
}
static inline bool AcLidar_ValidPart(const AcLidarPart *v) {
  return v && v->boot_id && v->probe && v->seq && v->part<AC_LIDAR_PARTS &&
      v->duration_ms>=1U && v->duration_ms<=1000U && AcLidar_ValidWitness(&v->pose);
}
static inline void AcLidar_EncodeWitness(uint8_t *out,const AcLidarPoseWitness *p) {
  const uint32_t fields[9]={p->frame_seq,p->seq,p->time_ms,p->valid,
      AcLidar_SignedBits(p->x_mm),AcLidar_SignedBits(p->y_mm),AcLidar_SignedBits(p->heading_mdeg),
      p->wheel_diameter_um,p->track_um};
  for (unsigned n=0;n<9U;++n) AcLidar_Write32(out+n*4U,fields[n]);
}
static inline void AcLidar_DecodeWitness(const uint8_t *bytes,AcLidarPoseWitness *p) {
  p->frame_seq=AcLidar_Read32(bytes); p->seq=AcLidar_Read32(bytes+4U);
  p->time_ms=AcLidar_Read32(bytes+8U); p->valid=AcLidar_Read32(bytes+12U);
  p->x_mm=AcLidar_BitsSigned(AcLidar_Read32(bytes+16U));
  p->y_mm=AcLidar_BitsSigned(AcLidar_Read32(bytes+20U));
  p->heading_mdeg=AcLidar_BitsSigned(AcLidar_Read32(bytes+24U));
  p->wheel_diameter_um=AcLidar_Read32(bytes+28U); p->track_um=AcLidar_Read32(bytes+32U);
}
/* Explicit canonical LE encoding: padding and host endianness never cross a link. */
static inline size_t AcLidar_EncodeCloudBinary(uint8_t *out,size_t capacity,const AcLidarCloud *v) {
  if (!out || capacity<AC_LIDAR_CLOUD_BINARY_BYTES || !AcLidar_ValidCloud(v)) return 0U;
  const uint32_t header[5]={v->boot_id,v->probe,v->seq,v->time_ms,v->duration_ms};
  for (unsigned n=0;n<5U;++n) AcLidar_Write32(out+4U*n,header[n]);
  for (unsigned n=0;n<AC_LIDAR_BINS;++n) {
    out[20U+2U*n]=(uint8_t)v->bins[n]; out[21U+2U*n]=(uint8_t)(v->bins[n]>>8);
  }
  for (unsigned n=0;n<AC_LIDAR_PARTS;++n) AcLidar_EncodeWitness(out+380U+36U*n,&v->pose[n]);
  return AC_LIDAR_CLOUD_BINARY_BYTES;
}
static inline bool AcLidar_DecodeCloudBinary(const uint8_t *bytes,size_t length,AcLidarCloud *out) {
  if (!bytes || !out || length!=AC_LIDAR_CLOUD_BINARY_BYTES) return false;
  AcLidarCloud v;
  v.boot_id=AcLidar_Read32(bytes); v.probe=AcLidar_Read32(bytes+4U);
  v.seq=AcLidar_Read32(bytes+8U); v.time_ms=AcLidar_Read32(bytes+12U);
  v.duration_ms=AcLidar_Read32(bytes+16U);
  for (unsigned n=0;n<AC_LIDAR_BINS;++n) v.bins[n]=(uint16_t)(bytes[20U+2U*n]|((uint16_t)bytes[21U+2U*n]<<8));
  for (unsigned n=0;n<AC_LIDAR_PARTS;++n) AcLidar_DecodeWitness(bytes+380U+36U*n,&v.pose[n]);
  if (!AcLidar_ValidCloud(&v)) return false;
  *out=v; return true;
}
static inline int AcLidar_Hex(char c) {
  if (c>='0'&&c<='9') return c-'0';
  if (c>='A'&&c<='F') return c-'A'+10;
  if (c>='a'&&c<='f') return c-'a'+10;
  return -1;
}
static inline void AcLidar_HexBytes(char *out,const uint8_t *bytes,size_t count) {
  static const char hex[]="0123456789ABCDEF";
  for (size_t n=0;n<count;++n) { out[2U*n]=hex[bytes[n]>>4];out[2U*n+1U]=hex[bytes[n]&15U]; }
}
static inline bool AcLidar_Unhex(const char *text,size_t count,uint8_t *out) {
  for (size_t n=0;n<count;++n) {
    const int high=AcLidar_Hex(text[2U*n]),low=AcLidar_Hex(text[2U*n+1U]);
    if (high<0||low<0) return false;
    out[n]=(uint8_t)((unsigned)high*16U+(unsigned)low);
  }
  return true;
}
static inline size_t AcLidar_Finish(char *out,size_t capacity,size_t used) {
  if (capacity<=used+6U) { if (capacity) out[0]='\0'; return 0U; }
  const uint16_t crc=AcNavigation_Crc16(out+1U,used-1U);
  return snprintf(out+used,capacity-used,"*%04X\n",(unsigned)crc)==6 ? used+6U : 0U;
}
static inline size_t AcLidar_FormatPartKind(char *out,size_t capacity,const AcLidarPart *v,bool witness) {
  if (!out || !capacity || !AcLidar_ValidPart(v)) return 0U;
  int formatted=snprintf(out,capacity,"@L%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
      ",%" PRIu32 ",3,%" PRIu32 ",60,",witness?3U:2U,v->boot_id,v->probe,v->seq,v->time_ms,
      v->duration_ms,v->part,v->part*AC_LIDAR_BINS_PER_PART);
  if (formatted<1 || (size_t)formatted>=capacity) return 0U;
  size_t used=(size_t)formatted;
  const size_t extra=(witness?73U:0U)+240U+6U;
  if (extra>=capacity-used) { out[0]='\0';return 0U; }
  if (witness) {
    uint8_t encoded[AC_LIDAR_WITNESS_BYTES];AcLidar_EncodeWitness(encoded,&v->pose);
    AcLidar_HexBytes(out+used,encoded,sizeof(encoded));used+=72U;out[used++]=',';
  }
  static const char hex[]="0123456789ABCDEF";
  for (unsigned n=0;n<AC_LIDAR_BINS_PER_PART;++n) {
    const uint16_t value=v->bins[n];
    out[used++]=hex[(value>>12)&15U];out[used++]=hex[(value>>8)&15U];
    out[used++]=hex[(value>>4)&15U];out[used++]=hex[value&15U];
  }
  return AcLidar_Finish(out,capacity,used);
}
static inline size_t AcLidar_FormatPart(char *out,size_t capacity,const AcLidarPart *v) {
  return AcLidar_FormatPartKind(out,capacity,v,true);
}
static inline bool AcLidar_CloudPart(const AcLidarCloud *v,unsigned part,AcLidarPart *out) {
  if (!out || !AcLidar_ValidCloud(v) || part>=AC_LIDAR_PARTS) return false;
  out->boot_id=v->boot_id;out->probe=v->probe;out->seq=v->seq;
  out->time_ms=v->time_ms;out->duration_ms=v->duration_ms;out->part=part;
  memcpy(out->bins,v->bins+part*AC_LIDAR_BINS_PER_PART,sizeof(out->bins));out->pose=v->pose[part];return true;
}
static inline size_t AcLidar_FormatCloudPart(char *out,size_t capacity,const AcLidarCloud *v,unsigned part) {
  AcLidarPart p;return AcLidar_CloudPart(v,part,&p)?AcLidar_FormatPart(out,capacity,&p):0U;
}
static inline size_t AcLidar_FormatL2Part(char *out,size_t capacity,const AcLidarCloud *v,unsigned part) {
  AcLidarPart p;return AcLidar_CloudPart(v,part,&p)?AcLidar_FormatPartKind(out,capacity,&p,false):0U;
}
static inline bool AcLidar_CheckWire(const char *line,size_t *length,char kind) {
  if (!line || !length || *length<10U) return false;
  size_t n=*length;
  if (line[n-1U]=='\n') --n;
  if (n && line[n-1U]=='\r') --n;
  if (n<10U || line[0]!='@'||line[1]!='L'||line[2]!=kind||line[3]!=','||line[n-5U]!='*') return false;
  uint16_t crc=0U;
  for (size_t i=n-4U;i<n;++i) { int h=AcLidar_Hex(line[i]);if(h<0)return false;crc=(uint16_t)((crc<<4)|(unsigned)h); }
  if (crc!=AcNavigation_Crc16(line+1U,n-6U)) return false;
  *length=n-5U;return true;
}
static inline bool AcLidar_ReadUnsignedField(const char *line,size_t end,size_t *at,uint32_t *out,bool comma) {
  const size_t start=*at;while(*at<end && line[*at]!=',')++*at;
  if (!AcNavigation_Unsigned(line+start,*at-start,UINT32_MAX,out))return false;
  if (comma) { if(*at==end)return false;++*at; }
  else if (*at!=end) return false;
  return true;
}
static inline bool AcLidar_ParsePart(const char *line,size_t length,AcLidarPart *out) {
  if (!out || length>AC_LIDAR_PART_MAX_FORMATTED_BYTES || !AcLidar_CheckWire(line,&length,'3'))return false;
  uint32_t fields[9];size_t at=4U;
  for(unsigned i=0;i<9U;++i)if(!AcLidar_ReadUnsignedField(line,length,&at,&fields[i],true))return false;
  if (fields[5]>=3U||fields[6]!=3U||fields[7]!=fields[5]*60U||fields[8]!=60U || length-at!=72U+1U+240U)return false;
  AcLidarPart v;v.boot_id=fields[0];v.probe=fields[1];v.seq=fields[2];v.time_ms=fields[3];v.duration_ms=fields[4];v.part=fields[5];
  uint8_t encoded[36];if(!AcLidar_Unhex(line+at,36U,encoded)||line[at+72U]!=',')return false;
  AcLidar_DecodeWitness(encoded,&v.pose);at+=73U;
  for(unsigned i=0;i<60U;++i){
    uint8_t bytes[2];if(!AcLidar_Unhex(line+at+4U*i,2U,bytes))return false;
    v.bins[i]=(uint16_t)(((uint16_t)bytes[0]<<8)|bytes[1]);
  }
  if(!AcLidar_ValidPart(&v))return false;
  *out=v;return true;
}
static inline bool AcLidar_ValidStatus(const AcLidarStatus *v) {
  return v && v->boot_id && v->seq && v->flags<=15U;
}
static inline size_t AcLidar_FormatStatus(char *out,size_t capacity,const AcLidarStatus *v) {
  if(!out||!AcLidar_ValidStatus(v))return 0U;
  int n=snprintf(out,capacity,"@L4,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32
      ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,v->boot_id,v->seq,v->time_ms,v->flags,v->probe,v->token,v->errors,v->dropped);
  return n>0 && (size_t)n<capacity?AcLidar_Finish(out,capacity,(size_t)n):0U;
}
static inline bool AcLidar_ParseStatus(const char *line,size_t length,AcLidarStatus *out) {
  if(!out||length>=AC_LIDAR_STATUS_BUFFER_BYTES||!AcLidar_CheckWire(line,&length,'4'))return false;
  uint32_t f[8];size_t at=4U;
  for(unsigned i=0;i<8U;++i)if(!AcLidar_ReadUnsignedField(line,length,&at,&f[i],i<7U))return false;
  AcLidarStatus v={f[0],f[1],f[2],f[3],f[4],f[5],f[6],f[7]};
  if(!AcLidar_ValidStatus(&v))return false;
  *out=v;return true;
}

#endif
