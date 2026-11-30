#include "../EspNowFamilies.h"
#include "../TelemetryLinesJson.h"
#include "../RouteSnapshot.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <string>

using namespace AcarEspNowFamilies;
static const char fixture[] = R"({"schema":1,"session":42,"sequence":77,"age_ms":123,"lines":["counts","control","pid"],"manual":{"connected":1,"pad":[0,12,3]},"navigation":{"pose":"@P1,unchanged","pose_age_ms":247,"events":["escaped\" comma, brace } and slash\\"],"autonomy":{"wire":"@N1,unchanged","age_ms":51}},"path":{"wire":"@Q1,unchanged","age_ms":52},"imu":{"wire":"@I1,unchanged","age_ms":53},"remote_ack":null,"route":{"revision":7,"age_ms":99,"points_mm":[[0,0],[100,-100]]},"diagnostic":{"source":5},"network":{"heap":1234},"boot":{"stm_boot_id":91,"esp_session":42}})";

static void Selection() {
  char out[4096]; size_t n = 99;
  for (Family family : {Family::Core,Family::Navigation,Family::Route,Family::Status}) {
    assert(Select(fixture,strlen(fixture),family,out,sizeof(out),&n));
    assert(n==strlen(out));
    assert(strstr(out,"\"session\":42")&&strstr(out,"\"sequence\":77")&&strstr(out,"\"age_ms\":123"));
    assert(strstr(out,"\"boot\":{\"stm_boot_id\":91,\"esp_session\":42}"));
    assert(strstr(out,Name(family)));
    assert((strstr(out,"\"lines\":")!=nullptr)==(family==Family::Core));
    assert((strstr(out,"\"manual\":")!=nullptr)==(family==Family::Core));
    assert((strstr(out,"\"navigation\":")!=nullptr)==(family==Family::Navigation));
    assert((strstr(out,"\"path\":")!=nullptr)==(family==Family::Navigation));
    assert((strstr(out,"\"imu\":")!=nullptr)==(family==Family::Navigation));
    assert((strstr(out,"\"route\":")!=nullptr)==(family==Family::Route));
    assert((strstr(out,"\"diagnostic\":")!=nullptr)==(family==Family::Status));
    if(family==Family::Navigation) {
      assert(strstr(out,"\"pose_age_ms\":247")&&strstr(out,"\"age_ms\":51")&&strstr(out,"\"age_ms\":52"));
      assert(strstr(out,"escaped\\\" comma, brace } and slash\\\\"));
    }
  }
  assert(Select(fixture,strlen(fixture),Family::Core,out,sizeof(out),&n));
  const size_t exact=n+1;
  char expected[4096];memcpy(expected,out,exact);
  assert(Select(fixture,strlen(fixture),Family::Core,out,exact,&n));
  assert(strcmp(out,expected)==0);
  for(size_t cap=0;cap<exact;cap++) {
    memset(out,0xa5,sizeof(out)); n=123;
    assert(!Select(fixture,strlen(fixture),Family::Core,out,cap,&n));
    assert(n==0);if(cap)assert(out[0]==0);
    assert((unsigned char)out[cap]==0xa5);
  }
  std::string waiting(fixture); const size_t start=waiting.find("\"lines\":");
  const size_t end=waiting.find("\"navigation\":");
  waiting.replace(start,end-start,"\"error\":\"waiting_for_stm32\",");
  assert(Select(waiting.c_str(),waiting.size(),Family::Core,out,sizeof(out),&n));
  assert(strstr(out,"waiting_for_stm32")&&!strstr(out,"\"lines\":"));
  for(const char *bad:{"{}","{\"schema\":1}","{\"schema\":1,\"schema\":1}","{\"x\":[}","{\"x\":\"\\q\"}"})
    assert(!Select(bad,strlen(bad),Family::Core,out,sizeof(out),&n));
}

static void ScheduleAndCoherence() {
  Schedule s;Family f;
  assert(s.Take(0,1,&f)&&f==Family::Core);
  assert(!s.Take(99,1,&f));
  assert(s.Take(100,1,&f)&&f==Family::Route);
  assert(s.Take(200,1,&f)&&f==Family::Core);
  assert(s.Take(300,1,&f)&&f==Family::Navigation);
  assert(s.Take(400,1,&f)&&f==Family::Core);
  assert(s.Take(500,1,&f)&&f==Family::Status);
  assert(s.Take(600,1,&f)&&f==Family::Core);
  assert(s.Take(700,1,&f)&&f==Family::Navigation);
  assert(s.Take(10000,2,&f)&&f==Family::Core); // one current slot, no burst backlog
  assert(!s.Take(10000,2,&f));
  Schedule churn;uint32_t core=0,nav=0,status=0;bool have_core=false,have_nav=false,have_status=false,last_aux_meta=false;
  for(uint32_t now=0;now<20000;now+=100) {
    assert(churn.Take(now,now/100,&f));
    if(f==Family::Core){if(have_core)assert(now-core==200);core=now;have_core=true;}
    else {
      bool meta=f!=Family::Navigation;assert(!(meta&&last_aux_meta));last_aux_meta=meta;
      if(f==Family::Navigation){if(have_nav)assert(now-nav<=400);nav=now;have_nav=true;}
      if(f==Family::Status){if(have_status)assert(now-status<=3400);status=now;have_status=true;}
    }
  }
  assert(have_core&&have_nav&&have_status);
  Schedule wrap;assert(wrap.Take(UINT32_MAX-50,1,&f));assert(!wrap.Take(40,1,&f));assert(wrap.Take(49,1,&f));
  AcControlNavigation n={};AcControlPath p={};n.boot_id=p.boot_id=1;n.frame_seq=p.frame_seq=2;n.seq=p.seq=3;n.time_ms=p.time_ms=4;
  assert(Coherent(&n,&p));++n.seq;assert(!Coherent(&n,&p));p.seq=n.seq;assert(Coherent(&n,&p));
  ++n.time_ms;assert(!Coherent(&n,&p));assert(!Coherent(nullptr,&p));assert(!Coherent(&n,nullptr));
}

static void WorstRouteAndCore() {
  RouteSnapshot route;route.SetSession(UINT32_MAX);
  AcRouteMeta meta={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,32,-180000,1,0};
  meta.checksum32=AcRoute_ChecksumBegin(&meta);
  for(unsigned i=0;i<32;i++)meta.checksum32=AcRoute_ChecksumPoint(meta.checksum32,-AC_ROUTE_MAX_COORD_MM,AC_ROUTE_MAX_COORD_MM);
  assert(route.Observe(meta,0));
  for(unsigned part=0;part<4;part++){
    AcRouteChunk chunk={};chunk.boot_id=meta.boot_id;chunk.frame_seq=meta.frame_seq;chunk.car_session=meta.car_session;
    chunk.revision=meta.revision;chunk.part_index=part;chunk.part_count=4;chunk.point_offset=part*8;chunk.point_count=8;
    for(unsigned i=0;i<8;i++){chunk.x_mm[i]=-AC_ROUTE_MAX_COORD_MM;chunk.y_mm[i]=AC_ROUTE_MAX_COORD_MM;}
    assert(route.Accept(chunk,part));
  }
  char full[4096],out[4096];size_t used=(size_t)snprintf(full,sizeof(full),
      "{\"schema\":1,\"session\":4294967295,\"sequence\":4294967295,\"age_ms\":4294967295,\"boot\":{\"stm_boot_id\":4294967295,\"esp_session\":4294967295,\"esp_version\":35}");
  assert(RouteSnapshot_AppendJson(full,sizeof(full),used,route,UINT32_MAX));
  full[used++]='}';full[used]=0;size_t bytes;
  assert(Select(full,used,Family::Route,out,sizeof(out),&bytes));
  assert(bytes<=1320);printf("32-point maximum-metadata route family: %zu bytes, <=6 fragments\n",bytes);
  AcTelemetryWheel wheels[4]={};
  for(unsigned i=0;i<4;i++){
    auto &w=wheels[i];w.wheel=i;w.time=UINT32_MAX;w.counts=INT64_MIN;w.ab=3;w.errors=UINT32_MAX;
    w.rpm_milli=INT32_MIN;w.duty_milli=1000;w.cpr_milli=1000000000;w.sign=-1;
    w.ref_milli=w.ramp_milli=INT32_MIN;w.kp_bits=w.ki_bits=w.kd_bits=0x7f7fffff;w.state=3;w.faults=UINT32_MAX;w.drivers=w.valid=15;
  }
  used=(size_t)snprintf(full,sizeof(full),"{\"schema\":1,\"session\":4294967295,\"sequence\":4294967295,\"age_ms\":4294967295,\"boot\":{\"stm_boot_id\":4294967295,\"esp_session\":4294967295,\"esp_version\":35}");
  assert(AcarTelemetryJson::AppendLines(full,sizeof(full),used,wheels));
  const char manual[]=",\"manual\":{\"connected\":1,\"ble_guard\":1,\"permission\":2,\"stm_state\":4,\"faults\":4294967295,\"valid\":15,\"reason\":4294967295,\"ack_age\":4294967295,\"pad\":[255,4294967295,255,255,255,255,4294967295,4294967295]}}";
  assert(used+sizeof(manual)<sizeof(full));memcpy(full+used,manual,sizeof(manual));used+=sizeof(manual)-1;
  assert(Select(full,used,Family::Core,out,sizeof(out),&bytes));
  assert(bytes<=1320);printf("Maximum-width core family: %zu bytes, <=6 fragments\n",bytes);
}
int main(){Selection();ScheduleAndCoherence();WorstRouteAndCore();puts("ESP-NOW family isolation, source-age preservation, scheduling and bounds passed");}
