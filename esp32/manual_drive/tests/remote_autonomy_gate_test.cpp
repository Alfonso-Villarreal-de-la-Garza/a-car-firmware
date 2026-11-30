#include <assert.h>
#include <stdio.h>
#include "../RemoteAutonomyGate.h"
#include "../PathSnapshot.h"
#include "../PathStartRequest.h"
#include <string.h>

static AcControlNavigation Nav(uint32_t seq=10,uint32_t time=1000) {
  AcControlNavigation n={};n.boot_id=9;n.frame_seq=2;n.seq=seq;n.time_ms=time;n.flags=31;
  return n;
}
static AcControlPath Path(uint32_t seq=10,uint32_t time=1000) {
  AcControlPath q={};q.boot_id=9;q.frame_seq=2;q.seq=seq;q.time_ms=time;q.mode=2;
  q.route_token=99;q.count=2;q.checksum32=1383491156;return q;
}
static void TestPathSnapshot() {
  PathSnapshot snapshot;auto nav=Nav();auto path=Path();
  assert(!snapshot.Accept(path,100));
  assert(snapshot.ObserveOrigin(nav,100));assert(snapshot.Accept(path,101));
  assert(snapshot.Have() && snapshot.ReceivedMs()==101);
  assert(!snapshot.Accept(path,102));assert(!snapshot.ObserveOrigin(nav,103));
  nav=Nav(11,1050);assert(snapshot.ObserveOrigin(nav,150));
  path=Path(11,1050);path.frame_seq++;assert(!snapshot.Accept(path,151));
  path.frame_seq--;assert(!snapshot.Accept(path,300));assert(snapshot.Accept(path,151));
  snapshot.Invalidate();assert(!snapshot.Have());assert(!snapshot.Accept(path,152));
  assert(!snapshot.ObserveOrigin(nav,152));
  nav=Nav(12,1100);path=Path(12,1100);assert(snapshot.ObserveOrigin(nav,200));
  assert(snapshot.Accept(path,201));
  // Fast Xbox N1 references must anchor Q1 without weakening epoch/age checks.
  nav=Nav(13,1120);nav.left_rpm_milli=-264000;nav.right_rpm_milli=264000;
  path=Path(13,1120);path.owner=2;
  assert(snapshot.ObserveOrigin(nav,220));assert(snapshot.Accept(path,221));
  auto too_fast=Nav(14,1140);too_fast.left_rpm_milli=264001;
  assert(!snapshot.ObserveOrigin(too_fast,222));
  too_fast.left_rpm_milli=-264001;assert(!snapshot.ObserveOrigin(too_fast,222));
  nav.frame_seq=3;nav.seq=1;nav.time_ms=1150;
  assert(snapshot.ObserveOrigin(nav,250));assert(!snapshot.Have());
  path.frame_seq=3;path.seq=1;path.time_ms=1150;assert(snapshot.Accept(path,251));
  nav.boot_id=10;nav.frame_seq=1;nav.seq=1;nav.time_ms=1;
  assert(snapshot.ObserveOrigin(nav,300));assert(!snapshot.ObserveOrigin(Nav(13,1150),301));
  char json[256]="{}";size_t used=2;
  path=Path();const size_t before=used;
  assert(PathSnapshot_AppendJson(json,sizeof(json),used,&path,UINT32_MAX));
  assert(used-before<=ACAR_PATH_JSON_BOUND && strstr(json,"\"path\":{\"wire\":\"@Q1,"));
  size_t small=0;char tiny[8];assert(!PathSnapshot_AppendJson(tiny,sizeof(tiny),small,&path,0));
  assert(small==0);
  path={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,2,UINT32_MAX,32,31,
      -AC_ROUTE_MAX_COORD_MM,-AC_ROUTE_MAX_COORD_MM,-1000000,
      AC_ROUTE_TELEMETRY_DISTANCE_MM,AC_ROUTE_TELEMETRY_DISTANCE_MM,AC_ROUTE_TELEMETRY_DISTANCE_MM,UINT32_MAX,2,7,-180000};
  used=0;assert(PathSnapshot_AppendJson(json,sizeof(json),used,&path,UINT32_MAX));
  assert(used<=ACAR_PATH_JSON_BOUND);
  printf("Q1 JSON worst valid field: %zu bytes (bound %zu)\n",used,ACAR_PATH_JSON_BOUND);
}
static void TestPathRequest() {
  PathStartRequest request;
  assert(PathStartRequest::LocalStartStateAllowed(AC_CONTROL_NAV_IDLE,0));
  assert(PathStartRequest::LocalStartStateAllowed(AC_CONTROL_NAV_STOPPED,1));
  assert(PathStartRequest::LocalStartStateAllowed(AC_CONTROL_NAV_COMPLETE,0));
  assert(!PathStartRequest::LocalStartStateAllowed(AC_CONTROL_NAV_RUNNING,0));
  for(unsigned reason=0;reason<=10;reason++)
    assert(PathStartRequest::LocalStartStateAllowed(AC_CONTROL_NAV_FAULT,reason)==(reason==7));
  assert(!request.Edge(true,true));assert(!request.Edge(true,true));
  assert(!request.Edge(false,true));assert(request.Edge(true,true));
  assert(!request.Edge(true,true));assert(!request.Edge(false,false));
  assert(!request.Edge(true,true));assert(!request.Edge(false,true));
  assert(request.Edge(true,true));request.Reset();assert(!request.Edge(true,true));
  auto nav=Nav();auto path=Path();
  assert(PathStartRequest::RouteReady(path,100,nav,100,101));
  assert(!PathStartRequest::RouteReady(path,100,nav,100,600));
  path.route_token=0;assert(!PathStartRequest::RouteReady(path,100,nav,100,101));
  path=Path();nav.flags=15;assert(!PathStartRequest::RouteReady(path,100,nav,100,101));
  nav=Nav();nav.state=AC_CONTROL_NAV_RUNNING;
  assert(!PathStartRequest::RouteReady(path,100,nav,100,101));
  nav=Nav();nav.frame_seq++;assert(!PathStartRequest::RouteReady(path,100,nav,100,101));
}
static void TestPathOwnership() {
  RemoteAutonomyGate gate;auto nav=Nav();auto path=Path();
  AcControlCommand start={7,20,8,9,10,AC_CONTROL_PATH_START,0,99,2,0};
  gate.Begin(start,100);assert(gate.PathActive() && gate.Owner()==1);
  AcControlAck ack={7,20,AC_CONTROL_NAV_START,AC_CONTROL_GUARD,9,0};
  assert(!gate.ObserveAck(ack));ack.op=AC_CONTROL_PATH_START;assert(gate.ObserveAck(ack));
  ack.status=AC_CONTROL_OK;assert(!gate.ObserveAck(ack));
  nav.state=AC_CONTROL_NAV_RUNNING;assert(!gate.ObserveNavigation(nav));
  path.owner=1;assert(!gate.ObservePath(path,200));
  assert(!gate.MustStop(699,true,true,699));assert(gate.MustStop(700,true,true,700));
  path.route_token++;assert(gate.ObservePath(path,250));path.route_token--;
  path.owner=2;assert(gate.ObservePath(path,250));gate.Revoke();
  gate.BeginController(8,9,2,99,1000);assert(gate.Owner()==2);
  assert(!gate.MustStop(3999,true,true,3999));assert(gate.MustStop(4000,true,true,4000));
  auto old_path=path;old_path.route_token=0;old_path.count=0;old_path.owner=0;
  assert(!gate.ObservePath(old_path,1200));
  AcControlCommand beat=start;beat.op=AC_CONTROL_HEARTBEAT;
  assert(!gate.HeartbeatAllowed(beat,1001,true,true,1001));
  assert(!gate.ObserveNavigation(nav));assert(!gate.ObservePath(path,1050));
  assert(!gate.MustStop(1549,true,true,1549));assert(gate.MustStop(1550,true,true,1550));
  path.frame_seq++;assert(gate.ObservePath(path,1100));
  gate.Revoke();assert(gate.Owner()==0 && !gate.PathActive());
}

static void TestHighReferenceIsOnlyObservation() {
  RemoteAutonomyGate gate;auto nav=Nav();auto path=Path();
  nav.state=AC_CONTROL_NAV_RUNNING;nav.left_rpm_milli=264000;nav.right_rpm_milli=-264000;
  char wire[AC_CONTROL_NAVIGATION_BYTES];AcControlNavigation parsed;
  size_t length=AcControl_FormatNavigation(wire,sizeof(wire),&nav);
  assert(length && AcControl_ParseNavigation(wire,length,&parsed));
  AcControlCommand beat={7,21,8,9,10,AC_CONTROL_HEARTBEAT,0,0,0,0};
  assert(gate.ObserveNavigation(parsed)); // unsolicited RUNNING requests STOP
  assert(gate.State()==RemoteAutonomyGate::IDLE && gate.Owner()==0);
  assert(!gate.HeartbeatAllowed(beat,100,true,true,100));
  gate.BeginController(8,9,2,99,100);
  assert(!gate.ObserveNavigation(parsed));path.owner=2;
  assert(!gate.ObservePath(path,101));
  assert(!gate.MustStop(600,true,true,600));
  assert(gate.MustStop(601,true,true,601)); // path freshness stays bounded
  assert(!gate.HeartbeatAllowed(beat,101,true,true,101)); // GUI cannot own Xbox lease
  path.owner=1;assert(gate.ObservePath(path,102));path.owner=2;
  path.route_token++;assert(gate.ObservePath(path,102));path.route_token--;
  assert(gate.MustStop(102,false,true,102));
  gate.Revoke();assert(!gate.HeartbeatAllowed(beat,103,true,true,103));
}

static void TestAuthoritativeStartFeedback() {
  PathStartFeedback feedback;auto nav=Nav(11,1050);auto path=Path(11,1050);
  nav.state=AC_CONTROL_NAV_RUNNING;path.owner=2;
  feedback.Begin(8,9,2,99,2,77,10,1000,100);
  assert(feedback.Pending()&&feedback.Request()==77);
  assert(!feedback.Confirm(7,nav,path)); // another ESP session
  auto wrong=path;wrong.owner=1;assert(!feedback.Confirm(8,nav,wrong));
  wrong=path;wrong.route_token++;assert(!feedback.Confirm(8,nav,wrong));
  wrong=path;wrong.count++;assert(!feedback.Confirm(8,nav,wrong));
  wrong=path;wrong.frame_seq++;assert(!feedback.Confirm(8,nav,wrong));
  wrong=path;wrong.boot_id++;assert(!feedback.Confirm(8,nav,wrong));
  wrong=path;wrong.seq++;assert(!feedback.Confirm(8,nav,wrong));
  wrong=path;wrong.time_ms++;assert(!feedback.Confirm(8,nav,wrong));
  auto stopped=nav;stopped.state=AC_CONTROL_NAV_STOPPED;assert(!feedback.Confirm(8,stopped,path));
  auto prior=Nav(10,1000);prior.state=AC_CONTROL_NAV_RUNNING;
  auto prior_path=Path(10,1000);prior_path.owner=2;
  assert(!feedback.Confirm(8,prior,prior_path)); // queued previous running publication
  assert(feedback.Confirm(8,nav,path));
  assert(!feedback.Pending()&&!feedback.Confirm(8,nav,path)); // rumble once
  feedback.Begin(8,9,2,99,2,78,10,1000,100);
  assert(!feedback.TimedOut(3099)&&feedback.TimedOut(3100));
  assert(!feedback.TimedOut(3101)&&!feedback.Confirm(8,nav,path));
  feedback.Begin(8,9,2,99,2,79,10,1000,100);feedback.Cancel();
  assert(!feedback.Confirm(8,nav,path)); // B/link stop cannot later confirm an old request
  feedback.Begin(8,9,2,99,2,80,UINT32_MAX,UINT32_MAX,UINT32_MAX-99U);
  nav.seq=nav.time_ms=path.seq=path.time_ms=1;
  assert(feedback.Confirm(8,nav,path));
  feedback.Begin(8,9,2,99,4,81,10,1000,100);
  nav=Nav(12,1120);nav.state=AC_CONTROL_NAV_RUNNING;nav.progress_mm=400000;
  path=Path(12,1120);path.owner=2;path.count=4;path.segment=3;path.phase=1;path.progress_mm=400000;
  assert(feedback.Confirm(8,nav,path)); // full circuit keeps the original four captures and correlated lease
}

static void TestLongRouteDistances() {
  assert(PathStartRequest::NearLastPoint(100000,100000,99900,99900));
  assert(PathStartRequest::NearLastPoint(100150,100000,100000,100000));
  assert(!PathStartRequest::NearLastPoint(100151,100000,100000,100000));
  assert(!PathStartRequest::NearLastPoint(100000,0,-100000,0));
  assert(!PathStartRequest::NearLastPoint(INT32_MIN,INT32_MIN,INT32_MAX,INT32_MAX));
  assert(PathStartRequest::DirectReturnAllowed(100000,0,0,0));
  assert(PathStartRequest::DirectReturnAllowed(-100000,0,0,0));
  assert(PathStartRequest::DirectReturnAllowed(-50000,-50000,10000,30000)); // 60/80/100m triangle
  assert(!PathStartRequest::DirectReturnAllowed(100000,0,-100000,0)); // 4e10 squared
  assert(!PathStartRequest::DirectReturnAllowed(100000,100000,0,0));
  assert(!PathStartRequest::DirectReturnAllowed(INT32_MIN,0,0,0));
  assert(!PathStartRequest::DirectReturnAllowed(INT32_MAX,0,0,0));
}

int main() {
  TestPathSnapshot();TestPathRequest();TestPathOwnership();TestHighReferenceIsOnlyObservation();TestAuthoritativeStartFeedback();TestLongRouteDistances();
  RemoteAutonomyGate gate;
  AcControlCommand start = {7,20,8,9,5,AC_CONTROL_NAV_START,0,1000,100,0};
  AcControlCommand beat = start; beat.request = 21; beat.op = AC_CONTROL_HEARTBEAT;
  AcControlNavigation prior = {}; prior.boot_id = 9; prior.state = AC_CONTROL_NAV_COMPLETE;
  assert(!gate.HeartbeatAllowed(beat,100,true,true,100));
  gate.Begin(start,100);
  assert(!gate.ObserveNavigation(prior)); // previous trial's terminal N1 in UART
  assert(gate.State() == RemoteAutonomyGate::PENDING);
  assert(gate.HeartbeatAllowed(beat,200,true,true,50));
  // Wheel source may be older than 600 ms; HB uses bound owner + physical/N1
  // supervision and can only renew an already requested STM32 lease.
  assert(gate.HeartbeatAllowed(beat,800,true,true,0));
  AcControlCommand stranger = beat; stranger.client_session = 88;
  assert(!gate.HeartbeatAllowed(stranger,200,true,true,200));
  stranger = beat; stranger.boot_id = 10;
  assert(!gate.HeartbeatAllowed(stranger,200,true,true,200));
  assert(gate.MustStop(850,true,true,850));
  AcControlAck ack = {7,20,AC_CONTROL_NAV_START,AC_CONTROL_OK,9,0};
  assert(!gate.ObserveAck(ack));
  prior.state = AC_CONTROL_NAV_RUNNING;
  assert(!gate.ObserveNavigation(prior));
  assert(gate.State() == RemoteAutonomyGate::RUNNING);
  assert(gate.HeartbeatAllowed(beat,900,true,true,800));
  assert(!gate.HeartbeatAllowed(beat,1300,true,true,800));
  assert(!gate.HeartbeatAllowed(beat,900,false,true,800));
  prior.state = AC_CONTROL_NAV_COMPLETE;
  assert(gate.ObserveNavigation(prior)); gate.Revoke();
  assert(!gate.HeartbeatAllowed(beat,910,true,true,910));
  gate.Begin(start,1000); prior.state = AC_CONTROL_NAV_STOPPED;
  assert(!gate.ObserveNavigation(prior));
  ack.status = AC_CONTROL_GUARD; assert(gate.ObserveAck(ack)); gate.Revoke();
  gate.Begin(start,2000); ack.status = AC_CONTROL_OK;
  assert(!gate.ObserveAck(ack));
  assert(gate.ObserveNavigation(prior)); // correlated accepted trial stopped
  puts("remote autonomy ownership, pending N1 race and bounded heartbeat tests passed");
}
