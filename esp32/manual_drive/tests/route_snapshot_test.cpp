#include "../RouteSnapshot.h"
#include "../ControllerHoldRequest.h"
#include "../ControllerGestureDiagnostics.h"
#include "../FirmwareInfo.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../../shared/AcEspNowProtocol/src/AcEspNowProtocol.h"

static AcRouteMeta Meta(uint32_t count=32){
  AcRouteMeta m={UINT32_MAX,UINT32_MAX,3,4,10,20,count,-180000,count?1U:0U,0};
  if(!count)m.home_heading_mdeg=0;
  uint32_t hash=AcRoute_ChecksumBegin(&m);
  for(unsigned i=0;i<count;i++)hash=AcRoute_ChecksumPoint(hash,-AC_ROUTE_MAX_COORD_MM,-AC_ROUTE_MAX_COORD_MM);
  m.checksum32=hash;return m;
}
static AcRouteChunk Chunk(const AcRouteMeta &m,unsigned part){
  AcRouteChunk c={};c.boot_id=m.boot_id;c.frame_seq=m.frame_seq;c.car_session=m.car_session;c.revision=m.revision;
  c.part_index=part;c.part_count=(m.count+7)/8;c.point_offset=part*8;c.point_count=m.count-c.point_offset;
  if(c.point_count>8)c.point_count=8;
  for(unsigned i=0;i<c.point_count;i++)c.x_mm[i]=c.y_mm[i]=-AC_ROUTE_MAX_COORD_MM;return c;
}
int main(){
  static_assert(AcarFirmware::kEspNowVersion>=34U,"264 RPM Xbox route observation requires ESP32 34+");
  RouteSnapshot route;route.SetSession(3);auto m=Meta();assert(route.Observe(m,100));assert(!route.Have());
  assert(!route.Observe(m,200));assert(route.ReceivedMs()==100);
  assert(route.Accept(Chunk(m,2),101));assert(route.Accept(Chunk(m,0),102));assert(!route.Have());
  assert(!route.Accept(Chunk(m,0),104));assert(route.Accept(Chunk(m,1),105));assert(!route.Have());
  assert(route.Accept(Chunk(m,3),106));assert(route.Have());
  char json[1024]={};size_t used=0;
  assert(RouteSnapshot_AppendJson(json,sizeof(json),used,route,UINT32_MAX));
  assert(used<=ACAR_ROUTE_JSON_BOUND);printf("32-point route JSON: %zu bytes (bound %zu); total snapshot with pad/version bound4070<4096\n",used,ACAR_ROUTE_JSON_BOUND);
  assert(strstr(json,"\"count\":32")&&strstr(json,"\"points_mm\":[[-100000,-100000]"));
  RouteSnapshot maximum;maximum.SetSession(UINT32_MAX);
  AcRouteMeta maxmeta={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,32,-180000,1,0};
  maxmeta.checksum32=AcRoute_ChecksumBegin(&maxmeta);
  for(unsigned i=0;i<32;i++)maxmeta.checksum32=AcRoute_ChecksumPoint(maxmeta.checksum32,-AC_ROUTE_MAX_COORD_MM,-AC_ROUTE_MAX_COORD_MM);
  assert(maximum.Observe(maxmeta,0));
  for(unsigned i=0;i<4;i++)assert(maximum.Accept(Chunk(maxmeta,i),i));
  used=0;assert(RouteSnapshot_AppendJson(json,sizeof(json),used,maximum,UINT32_MAX));
  printf("32-point JSON with maximum metadata and age: %zu bytes; fixed bound896\n",used);
  assert(used<=ACAR_ROUTE_JSON_BOUND);
  ControllerGestureDiagnostics diagnostics;
  diagnostics.Note(ControllerGestureDiagnostics::MENU,'S',ControllerGestureDiagnostics::BEGAN,42);
  diagnostics.HoldReset(2,1,ControllerGestureDiagnostics::RESET_ACK);
  auto pad=diagnostics.Snapshot(1,50,242,77);
  assert(pad.gesture==ControllerGestureDiagnostics::MENU&&pad.opcode=='S'&&pad.result==ControllerGestureDiagnostics::RESET_ACK);
  assert(pad.request_seq==42&&pad.ack_seq==77&&pad.input_age_ms==50);
  diagnostics.Note(ControllerGestureDiagnostics::MENU,'K',ControllerGestureDiagnostics::SENT,43);
  diagnostics.HoldReset(3,1,ControllerGestureDiagnostics::RESET_ACK);
  pad=diagnostics.Snapshot(1,60,243,80);
  assert(pad.opcode=='K'&&pad.result==ControllerGestureDiagnostics::SENT&&pad.request_seq==43);
  ControllerGestureRecord maximum_pad={};
  maximum_pad.buttons=maximum_pad.hold_flags=maximum_pad.gesture=maximum_pad.opcode=maximum_pad.result=255;
  maximum_pad.input_age_ms=maximum_pad.request_seq=maximum_pad.ack_seq=UINT32_MAX;
  char pad_json[100]={};size_t pad_used=0;
  assert(ControllerGesture_AppendJson(pad_json,sizeof(pad_json),pad_used,maximum_pad,UINT32_MAX));
  assert(pad_used<=ACAR_CONTROLLER_DIAG_JSON_BOUND);
  assert(strstr(pad_json,",\"pad\":[255,4294967295,255,255,255,255,4294967295,4294967295]"));
  printf("Controller diagnostic worst JSON: %zu bytes (bound80)\n",pad_used);
  size_t tiny_used=0;char tiny[8];assert(!ControllerGesture_AppendJson(tiny,sizeof(tiny),tiny_used,maximum_pad));
  assert(tiny_used==0);
  char version_json[40];int version_bytes=snprintf(version_json,sizeof(version_json),",\"esp_version\":%u",UINT32_MAX);
  assert(version_bytes>0&&(size_t)version_bytes<=AcarFirmware::kBootVersionJsonBound);
  static_assert(1919U+375U+192U+368U+208U+896U+ACAR_CONTROLLER_DIAG_JSON_BOUND+AcarFirmware::kBootVersionJsonBound==4070U,"full producer budget");
  char snapshot[4096];size_t snapshot_used=(size_t)snprintf(snapshot,sizeof(snapshot),"{\"schema\":1,\"session\":3,\"sequence\":1,\"age_ms\":0,\"manual\":{\"connected\":1");
  assert(ControllerGesture_AppendJson(snapshot,sizeof(snapshot),snapshot_used,maximum_pad));
  snapshot[snapshot_used++]='}';snapshot[snapshot_used]=0;
  assert(RouteSnapshot_AppendJson(snapshot,sizeof(snapshot),snapshot_used,maximum,UINT32_MAX));
  int boot_bytes=snprintf(snapshot+snapshot_used,sizeof(snapshot)-snapshot_used,
      ",\"boot\":{\"esp_session\":3,\"esp_version\":%u,\"esp_reset_reason\":1,\"stm_boot_id\":4294967295}",AcarFirmware::kEspNowVersion);
  assert(boot_bytes>0&&(size_t)boot_bytes<sizeof(snapshot)-snapshot_used);snapshot_used+=(size_t)boot_bytes;
  const char suffix[] = ",\"legacy_budget_padding\":\"";
  memcpy(snapshot+snapshot_used,suffix,sizeof(suffix)-1U);snapshot_used+=sizeof(suffix)-1U;
  while(snapshot_used<4093U)snapshot[snapshot_used++]='a';
  snapshot[snapshot_used++]='\"';snapshot[snapshot_used++]='}';snapshot[snapshot_used]=0;
  assert(snapshot_used==4095U);
  AcEspNow::Assembler assembler;uint8_t packet[AcEspNow::kMaxPacketBytes];
  uint32_t crc=AcEspNow::Crc32(snapshot,snapshot_used);unsigned fragments=AcEspNow::FragmentCount(snapshot_used);
  for(unsigned part=0;part<fragments;part++){
    size_t bytes=AcEspNow::Encode(packet,sizeof(packet),3,1,snapshot,snapshot_used,crc,(uint8_t)part);
    assert(bytes);auto result=assembler.Accept(packet,bytes,100U+part*3U);
    assert(result==(part+1U==fragments?AcEspNow::Result::Complete:AcEspNow::Result::Partial));
  }
  assert(assembler.Size()==snapshot_used&&!memcmp(assembler.Data(),snapshot,snapshot_used));
  char receiver_usb[4352];
  int prefix=snprintf(receiver_usb,sizeof(receiver_usb),"{\"bridge\":\"espnow\",\"receiver_session\":4294967295,\"publication_sequence\":4294967295,\"transport_age_ms\":1000,\"snapshot\":");
  assert(prefix>0&&(size_t)prefix+snapshot_used+3U<sizeof(receiver_usb));
  printf("32-point radio fixture: %zu-byte snapshot, %u fragments, receiver USB envelope %zu<4352\n",snapshot_used,fragments,(size_t)prefix+snapshot_used+2U);
  auto wrong=m;wrong.checksum32++;wrong.seq++;wrong.time_ms++;assert(!route.Observe(wrong,110));
  wrong=m;wrong.revision++;wrong.seq++;wrong.time_ms++;wrong.checksum32++;
  assert(route.Observe(wrong,120));assert(!route.Have());
  for(unsigned part=0;part<3;part++)assert(route.Accept(Chunk(wrong,part),121+part));
  assert(!route.Accept(Chunk(wrong,3),125));assert(!route.Have());
  route.Invalidate();assert(!route.Observe(wrong,130));
  auto empty=Meta(0);empty.revision=6;empty.seq=20;empty.time_ms=30;empty.checksum32=AcRoute_ChecksumBegin(&empty);
  assert(route.Observe(empty,140)&&route.Have()&&route.Meta().count==0);
  auto replay=empty;replay.frame_seq--;replay.seq++;replay.time_ms++;assert(!route.Observe(replay,150));
  RouteSnapshot fresh;fresh.SetSession(3);assert(fresh.Observe(m,100));assert(!fresh.Accept(Chunk(m,0),2100));
  ControllerHoldRequest hold;assert(hold.State()==0);
  assert(hold.Poll(true,true,0,1000)==ControllerHoldRequest::NONE);assert(hold.State()==0);
  assert(hold.Poll(false,true,1,1000)==ControllerHoldRequest::NONE);
  assert(hold.State()==1);
  assert(hold.Poll(true,true,2,1000)==ControllerHoldRequest::BEGIN);
  assert(hold.State()==2);
  assert(hold.Poll(true,true,1001,1000)==ControllerHoldRequest::NONE);
  assert(hold.Poll(true,true,1002,1000)==ControllerHoldRequest::FIRE);
  assert(hold.State()==3);
  assert(hold.Poll(true,true,2002,1000)==ControllerHoldRequest::NONE);
  assert(hold.Poll(true,false,2003,1000)==ControllerHoldRequest::NONE);
  assert(hold.State()==0);
  assert(hold.Poll(true,true,4003,1000)==ControllerHoldRequest::NONE);
  puts("Authoritative route assembly, replay, CRC/FNV, JSON and Xbox hold tests passed");
}
