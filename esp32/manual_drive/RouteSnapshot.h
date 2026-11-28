#ifndef ACAR_ROUTE_SNAPSHOT_H
#define ACAR_ROUTE_SNAPSHOT_H
#include <AcRouteProtocol.h>

static constexpr size_t ACAR_ROUTE_JSON_BOUND=896U;
class RouteSnapshot {
 public:
  void SetSession(uint32_t session){*this=RouteSnapshot();session_=session;}
  bool Observe(const AcRouteMeta &m,uint32_t now){
    if(!AcRoute_ValidMeta(&m)||m.car_session!=session_)return false;
    for(unsigned i=0;i<4;i++)if(retired_[i]==m.boot_id)return false;
    bool same_boot=have_meta_&&meta_.boot_id==m.boot_id;
    bool same_frame=same_boot&&meta_.frame_seq==m.frame_seq;
    bool same_revision=same_frame&&meta_.revision==m.revision;
    if(same_boot&&!same_frame&&!AcRoute_Newer(m.frame_seq,meta_.frame_seq))return false;
    if(same_frame&&!same_revision&&!AcRoute_Newer(m.revision,meta_.revision))return false;
    if(same_frame&&(!AcRoute_Newer(m.seq,meta_.seq)||!AcRoute_Newer(m.time_ms,meta_.time_ms)))return false;
    if(same_revision&&(m.count!=meta_.count||m.home_heading_mdeg!=meta_.home_heading_mdeg||
       m.flags!=meta_.flags||m.checksum32!=meta_.checksum32))return false;
    if(!same_revision){
      if(have_meta_&&!same_boot){for(unsigned i=3;i>0;i--)retired_[i]=retired_[i-1];retired_[0]=meta_.boot_id;}
      have_=false;parts_=0;
    }
    meta_=m;received_=now;have_meta_=true;
    if(!m.count){have_=m.checksum32==AcRoute_ChecksumBegin(&m);parts_=0;}
    return true;
  }
  bool Accept(const AcRouteChunk &p,uint32_t now){
    if(!have_meta_||!AcRoute_ValidChunk(&p)||now-received_>=2000U||p.boot_id!=meta_.boot_id||
       p.frame_seq!=meta_.frame_seq||p.car_session!=session_||p.revision!=meta_.revision||
       p.part_count!=(meta_.count+7U)/8U||p.point_offset>=meta_.count)return false;
    unsigned expected=meta_.count-p.point_offset;if(expected>8U)expected=8U;
    if(p.point_count!=expected)return false;
    const uint8_t bit=(uint8_t)(1U<<p.part_index);
    if(parts_&bit)return false;
    for(unsigned i=0;i<p.point_count;i++){x_[p.point_offset+i]=p.x_mm[i];y_[p.point_offset+i]=p.y_mm[i];}
    parts_|=bit;
    if(parts_==(uint8_t)((1U<<p.part_count)-1U)){
      uint32_t hash=AcRoute_ChecksumBegin(&meta_);
      for(unsigned i=0;i<meta_.count;i++)hash=AcRoute_ChecksumPoint(hash,x_[i],y_[i]);
      if(hash!=meta_.checksum32){parts_=0;have_=false;return false;}have_=true;
    }
    return true;
  }
  void Invalidate(){have_=false;parts_=0;}
  bool Have()const{return have_;}
  const AcRouteMeta &Meta()const{return meta_;}
  uint32_t ReceivedMs()const{return received_;}
  int32_t X(unsigned i)const{return i<32U?x_[i]:0;}
  int32_t Y(unsigned i)const{return i<32U?y_[i]:0;}
 private:
  AcRouteMeta meta_={};int32_t x_[32]={},y_[32]={};uint32_t retired_[4]={};
  uint32_t session_=0,received_=0;uint8_t parts_=0;bool have_=false,have_meta_=false;
};

inline bool RouteSnapshot_AppendJson(char *out,size_t cap,size_t &used,const RouteSnapshot &route,uint32_t now){
  if(!out||used>=cap)return false;size_t start=used;int n;
  if(!route.Have())n=snprintf(out+used,cap-used,",\"route\":null");
  else{
    const AcRouteMeta &m=route.Meta();
    n=snprintf(out+used,cap-used,",\"route\":{\"boot_id\":%" PRIu32 ",\"frame_seq\":%" PRIu32 ",\"car_session\":%" PRIu32
      ",\"revision\":%" PRIu32 ",\"seq\":%" PRIu32 ",\"time_ms\":%" PRIu32 ",\"count\":%" PRIu32
      ",\"home_heading_mdeg\":%" PRId32 ",\"flags\":%" PRIu32 ",\"checksum32\":%" PRIu32 ",\"age_ms\":%" PRIu32 ",\"points_mm\":[",
      m.boot_id,m.frame_seq,m.car_session,m.revision,m.seq,m.time_ms,m.count,m.home_heading_mdeg,m.flags,m.checksum32,now-route.ReceivedMs());
    if(n<0||(size_t)n>=cap-used)return false;used+=(size_t)n;
    for(unsigned i=0;i<m.count;i++){n=snprintf(out+used,cap-used,"%s[%" PRId32 ",%" PRId32 "]",i?",":"",route.X(i),route.Y(i));
      if(n<0||(size_t)n>=cap-used){used=start;return false;}used+=(size_t)n;}
    n=snprintf(out+used,cap-used,"]}");
  }
  if(n<0||(size_t)n>=cap-used){used=start;return false;}used+=(size_t)n;
  if(used-start>ACAR_ROUTE_JSON_BOUND){used=start;return false;}return true;
}
#endif
