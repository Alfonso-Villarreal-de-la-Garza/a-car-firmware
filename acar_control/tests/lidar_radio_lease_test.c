#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../lidar_radio_lease.h"
#include <assert.h>
#include <stdio.h>

static AcControlCommand Command(uint32_t request,uint32_t op,uint32_t token)
{
  return (AcControlCommand){.client_session=11,.request=request,.car_session=22,
    .boot_id=33,.telemetry_sequence=44,.op=op,.a=token};
}
static AcControlResult Apply(LidarRadioLease *s,AcControlCommand c,bool quiet,
    uint32_t now,LidarRadioAction *action)
{ return LidarRadioLease_Command(s,&c,22,33,quiet,now,action); }

int main(void)
{
  LidarRadioLease s={0}; LidarRadioAction action;
  AcControlCommand start=Command(1,AC_CONTROL_LIDAR_START,71);
  assert(Apply(&s,start,false,10,&action)==AC_CONTROL_BUSY && action==LIDAR_RADIO_NONE && !s.active);
  start.request=2;
  assert(Apply(&s,start,true,20,&action)==AC_CONTROL_OK && action==LIDAR_RADIO_START && s.token==71);
  assert(Apply(&s,start,false,2500,&action)==AC_CONTROL_OK && action==LIDAR_RADIO_NONE);
  assert(s.renewed_ms==20 && !LidarRadioLease_Expired(&s,3019));
  assert(LidarRadioLease_Expired(&s,3020) && !s.active);
  assert(!LidarRadioLease_Expired(&s,3021));

  start.request=3;
  assert(Apply(&s,start,true,4000,&action)==AC_CONTROL_OK);
  AcControlCommand renew=Command(4,AC_CONTROL_LIDAR_RENEW,71);
  renew.client_session=99;
  assert(Apply(&s,renew,false,4100,&action)==AC_CONTROL_STATE && s.renewed_ms==4000);
  renew.client_session=11;renew.a=72;
  assert(Apply(&s,renew,false,4100,&action)==AC_CONTROL_STATE && s.renewed_ms==4000);
  renew.a=71;
  assert(Apply(&s,renew,false,4500,&action)==AC_CONTROL_OK && action==LIDAR_RADIO_RENEW);
  assert(Apply(&s,renew,false,7000,&action)==AC_CONTROL_OK && action==LIDAR_RADIO_NONE && s.renewed_ms==4500);
  renew.request=5;
  assert(Apply(&s,renew,false,7500,&action)==AC_CONTROL_STATE && action==LIDAR_RADIO_STOP && !s.active);
  assert(Apply(&s,renew,false,7501,&action)==AC_CONTROL_STATE && action==LIDAR_RADIO_NONE);

  start.request=6;
  assert(Apply(&s,start,true,8000,&action)==AC_CONTROL_OK);
  AcControlCommand stop=Command(1,AC_CONTROL_LIDAR_STOP,0);stop.client_session=99;
  assert(Apply(&s,stop,false,8100,&action)==AC_CONTROL_OK && action==LIDAR_RADIO_STOP && !s.active);
  assert(Apply(&s,stop,false,8200,&action)==AC_CONTROL_OK && action==LIDAR_RADIO_STOP);
  start.request=7;start.boot_id=99;
  assert(Apply(&s,start,true,8300,&action)==AC_CONTROL_IDENTITY && !s.active);
  start.boot_id=33;
  assert(Apply(&s,start,true,8400,&action)==AC_CONTROL_OK);
  LidarRadioLease_Reply(&s,&start,AC_CONTROL_STATE);
  assert(!s.active);
  assert(Apply(&s,start,true,8500,&action)==AC_CONTROL_STATE && action==LIDAR_RADIO_NONE);

  s=(LidarRadioLease){0};start=Command(1,AC_CONTROL_LIDAR_START,72);
  assert(Apply(&s,start,true,UINT32_MAX-1000U,&action)==AC_CONTROL_OK);
  assert(!LidarRadioLease_Expired(&s,1998U));
  assert(LidarRadioLease_Expired(&s,1999U));
  assert(!AcControl_ValidCommand(&(AcControlCommand){.client_session=1,.request=1,.car_session=1,
      .boot_id=1,.op=AC_CONTROL_LIDAR_START}));
  puts("lidar_radio_lease_test: PASS (identity, quiet, token, replay, expiry, wrap; no motor state)");
  return 0;
}
