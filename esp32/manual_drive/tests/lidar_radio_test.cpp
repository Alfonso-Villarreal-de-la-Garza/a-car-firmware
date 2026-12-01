#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../LidarRelay.h"
#include "../LidarRadioPriority.h"
#include "../LidarUartFreshness.h"
#include "../EspNowFamilies.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static AcLidarCloud Cloud(uint32_t seq = 1U) {
  AcLidarCloud cloud = {};
  cloud.boot_id = 7; cloud.probe = 3; cloud.seq = seq; cloud.time_ms = 1000; cloud.duration_ms = 100;
  for (unsigned i = 0; i < 180U; ++i) cloud.bins[i] = (uint16_t)(4000U + i);
  for (unsigned i = 0; i < 3U; ++i) cloud.pose[i] = {2U, 20U + i, 950U + i * 50U, 1U,
      (int32_t)i, -(int32_t)i, (int32_t)i, 68000U, 200000U};
  assert(AcLidar_ValidCloud(&cloud)); return cloud;
}
static AcLidarStatus Status(uint32_t seq = 1U) { return {7U,seq,1100U,15U,3U,99U,0U,0U}; }
static AcLidarPart Part(const AcLidarCloud &cloud, unsigned index) {
  AcLidarPart value = {};
  char wire[AC_LIDAR_PART_BUFFER_BYTES];
  size_t length = AcLidar_FormatCloudPart(wire, sizeof(wire), &cloud, index);
  assert(length && AcLidar_ParsePart(wire, length, &value)); return value;
}
static void IndependentFramingAndIntegrity() {
  const auto cloud = Cloud(); const uint32_t ages[] = {200U,150U,100U};
  uint8_t body[AcLidarRadio::kMaxBytes];
  assert(AcLidarRadio::EncodeScan(body,sizeof(body),cloud,100U,ages)==505U);
  AcLidarRadio::Payload decoded;
  assert(AcLidarRadio::Decode(body,sizeof(body),&decoded));
  assert(decoded.cloud.bins[179] == cloud.bins[179] && decoded.pose_age_ms[1] == 150U);
  uint8_t packets[3][AcEspNow::kMaxPacketBytes]; size_t lengths[3];
  const uint32_t crc = AcEspNow::Crc32(body,sizeof(body));
  for (unsigned i=0;i<3U;++i) {
    lengths[i]=AcEspNow::Encode(packets[i],sizeof(packets[i]),11U,15U,body,sizeof(body),crc,(uint8_t)i,2U);
    assert(lengths[i] && packets[i][5]==2U);
  }
  AcEspNow::Assembler normal, lidar(2U,300U);
  assert(normal.Accept(packets[0],lengths[0],0U)==AcEspNow::Result::Rejected);
  assert(lidar.Accept(packets[2],lengths[2],0U)==AcEspNow::Result::Partial);
  assert(lidar.Accept(packets[0],lengths[0],20U)==AcEspNow::Result::Partial);
  uint8_t legacy[AcEspNow::kMaxPacketBytes]; const char json[]="{\"schema\":1}";
  size_t legacy_size=AcEspNow::Encode(legacy,sizeof(legacy),11U,88U,json,strlen(json),AcEspNow::Crc32(json,strlen(json)),0U);
  assert(legacy_size && legacy[5]==1U);
  assert(normal.Accept(legacy,legacy_size,30U)==AcEspNow::Result::Complete);
  assert(lidar.Accept(legacy,legacy_size,30U)==AcEspNow::Result::Rejected);
  assert(lidar.Accept(packets[1],lengths[1],40U)==AcEspNow::Result::Complete);
  assert(lidar.Size()==sizeof(body) && !memcmp(lidar.Data(),body,sizeof(body)));
  packets[0][35]^=1U;
  AcEspNow::Assembler corrupted(2U,300U);
  assert(corrupted.Accept(packets[0],lengths[0],0U)==AcEspNow::Result::Rejected);
  packets[0][35]^=1U;
  AcEspNow::Assembler expired(2U,300U);
  assert(expired.Accept(packets[0],lengths[0],0U)==AcEspNow::Result::Partial);
  assert(expired.Accept(packets[0],lengths[0],290U)==AcEspNow::Result::Rejected);
  assert(expired.Expire(300U));
  assert(expired.Accept(packets[1],lengths[1],301U)==AcEspNow::Result::Rejected);
  assert(!AcLidarRadio::Decode(body,sizeof(body)-1U,&decoded));
}
static void UsbIsAtomicAndPreservesOriginalWitnesses() {
  AcLidarRadio::Payload value = {}; value.kind=AcLidarRadio::kScan;value.cloud=Cloud();value.age_ms=100U;
  value.pose_age_ms[0]=200U;value.pose_age_ms[1]=150U;value.pose_age_ms[2]=100U;
  char output[AcLidarRadio::kUsbBytes]; size_t written=0;
  assert(AcLidarRadio::FormatUsb(output,sizeof(output),value,12U,11U,15U,250U,&written));
  assert(written>1000U && written<sizeof(output) && output[written-1U]=='\n');
  assert(strstr(output,"\"bridge\":\"espnow-lidar\"") && strstr(output,"\"age_ms\":200"));
  assert(strstr(output,"@L2,7,3,1,1000,100,0,3,0,60,") && strstr(output,"@P1,7,2,20,950,1,0,0,0,68000,200000*"));
  assert(!AcLidarRadio::FormatUsb(output,100U,value,12U,11U,15U,250U,&written) && written==0U);
  uint8_t status_body[AcLidarRadio::kMaxBytes];
  assert(AcLidarRadio::EncodeStatus(status_body,sizeof(status_body),Status(),60U)==37U);
  assert(AcLidarRadio::Decode(status_body,37U,&value) && value.kind==AcLidarRadio::kStatus);
  assert(AcLidarRadio::FormatUsb(output,sizeof(output),value,12U,11U,16U,250U,&written));
  assert(strstr(output,"\"kind\":\"status\"") && strstr(output,"@L4,7,1,1100,15,3,99,0,0*"));
}
static void UartAssemblyCoherenceAndRealSourceAges() {
  LidarRelay relay; const auto cloud=Cloud();
  assert(relay.Status(Status(),0U)); relay.Clock(1100U,0U);
  assert(!relay.Part(Part(cloud,2U),0U));
  assert(!relay.Part(Part(cloud,0U),25U));
  assert(relay.Part(Part(cloud,1U),50U));
  AcLidarRadio::Payload value;
  assert(relay.CopyCloud(&value,50U));
  assert(value.age_ms==150U && value.pose_age_ms[0]==250U && value.pose_age_ms[2]==150U);
  assert(!relay.Part(Part(cloud,1U),60U)); // completed duplicates cannot renew age.
  assert(!relay.CopyCloud(&value,350U));
  relay.Clock(900U,400U); assert(!relay.CopyStatus(&value,400U)); // future time is rejected, never clamped.
  relay.Clock(1200U,500U); assert(!relay.CopyStatus(&value,800U)); // old source-clock witness.
  relay.Invalidate(); assert(!relay.CopyCloud(&value,501U));
  assert(relay.Status(Status(),0U)); relay.Clock(1100U,0U);
  const auto next=Cloud(2U);
  assert(!relay.Part(Part(next,0U),0U));
  assert(!relay.Part(Part(next,1U),249U));
  assert(!relay.Part(Part(next,2U),250U)); assert(relay.Expired()==1U);
  const auto after=Cloud(3U); auto conflict=Part(after,1U); conflict.duration_ms=101U;
  assert(!relay.Part(Part(after,0U),260U)); assert(!relay.Part(conflict,261U));
  assert(!relay.Part(Part(after,2U),262U));
  auto wrong=Part(Cloud(4U),0U);wrong.boot_id=9U;assert(!relay.Part(wrong,270U));
}
static void RawOnlyWitnessesDoNotAcquireAFalsePose() {
  auto cloud=Cloud(); memset(cloud.pose,0,sizeof(cloud.pose)); assert(AcLidar_ValidCloud(&cloud));
  LidarRelay relay;relay.Status(Status(),0U);relay.Clock(1100U,0U);
  for(unsigned i=0;i<3U;++i)relay.Part(Part(cloud,i),i);
  AcLidarRadio::Payload value;assert(relay.CopyCloud(&value,10U));
  assert(value.pose_age_ms[0]==UINT32_MAX && value.cloud.pose[0].valid==0U);
  char output[AcLidarRadio::kUsbBytes];size_t written;
  assert(AcLidarRadio::FormatUsb(output,sizeof(output),value,1U,2U,3U,250U,&written));
  assert(strstr(output,"@P1,7,0,0,0,0,0,0,0,0,0*") && strstr(output,"4294967295"));
}
static void ADelayedSensorCallbackCannotConsumeTheNormalSlot() {
  AcarEspNowFamilies::Schedule normal, reference;
  LidarRadioPriority priority;
  AcarEspNowFamilies::Family actual, expected;
  assert(!priority.SensorAllowed(0U));
  assert(priority.NormalAllowed(0U,false) && normal.Take(0U,1U,&actual));
  assert(reference.Take(0U,1U,&expected) && actual==expected);
  priority.NormalTaken(0U);
  assert(priority.SensorAllowed(49U) && priority.SensorAllowed(50U));
  assert(!priority.SensorAllowed(51U));
  // A sensor packet submitted at t=50 remains pending past the next deadline.
  assert(priority.NormalAllowed(99U,true) && !normal.Take(99U,1U,&actual));
  assert(!priority.NormalAllowed(100U,true));
  assert(!priority.NormalAllowed(110U,true));
  assert(!priority.SensorAllowed(110U));
  // Retiring that callback makes the SAME normal family due, not its successor.
  assert(priority.NormalAllowed(120U,false) && normal.Take(120U,1U,&actual));
  assert(reference.Take(100U,1U,&expected) && actual==expected);
  priority.NormalTaken(120U);
  assert(priority.Deferrals()==1U && priority.MaximumDeferralMs()==20U);
  assert(priority.NormalAllowed(220U,false) && normal.Take(220U,1U,&actual));
  assert(reference.Take(200U,1U,&expected) && actual==expected);
  LidarRadioPriority wrap;wrap.NormalTaken(UINT32_MAX-40U);
  assert(wrap.SensorAllowed(9U) && !wrap.SensorAllowed(10U));
  assert(!wrap.NormalAllowed(59U,true));
  assert(wrap.NormalAllowed(64U,false) && wrap.MaximumDeferralMs()==5U);
}
static void BufferedOldStatusCannotRejuvenateLidarAcquisition() {
  LidarUartFreshness policy;
  assert(!policy.Begin(512U));
  assert(policy.LineMayStart() && policy.AcceptClock(true));
  assert(policy.SensorAllowed(true));
  // A prior partial line is invalidated together with the sensor cache.
  bool partial_line_started_fresh = true;
  assert(policy.Begin(1025U)); partial_line_started_fresh = false;
  assert(!policy.LineMayStart() && !policy.AcceptClock(partial_line_started_fresh));
  assert(!policy.SensorAllowed(true));
  policy.End(200U); // still queued, so a later loop cannot reuse S1 yet.
  assert(!policy.Begin(200U));
  assert(!policy.LineMayStart() && !policy.AcceptClock(true));
  policy.End(0U);
  assert(!policy.LineMayStart() && !policy.AcceptClock(true)); // same drain loop.
  assert(!policy.Begin(40U));
  assert(policy.LineMayStart());
  assert(!policy.AcceptClock(partial_line_started_fresh)); // old partial S1 completes now.
  assert(!policy.SensorAllowed(true));
  assert(policy.AcceptClock(policy.LineMayStart())); // genuinely new S1 starts after drain.
  assert(policy.SensorAllowed(true));
  // A new backlog before recovery restarts the whole post-drain requirement.
  assert(policy.Begin(900U)); policy.End(0U);
  assert(!policy.Begin(30U)); assert(policy.LineMayStart());
  assert(policy.Begin(513U)); assert(!policy.AcceptClock(true));
}
static void FasterUartKeepsTheSameBacklogTimeAndPostDrainBarrier() {
  constexpr unsigned old_baud=115200U, new_baud=460800U;
  constexpr unsigned queued=(new_baud/old_baud)*512U;
  static_assert(queued*10000ULL/new_baud==512U*10000ULL/old_baud,
                "Queued wire time must not be relaxed");
  LidarUartFreshness policy(queued);
  assert(!policy.Begin(queued));
  assert(policy.AcceptClock(true));
  assert(policy.Begin(queued+1U));
  assert(!policy.AcceptClock(true) && !policy.SensorAllowed(true));
  policy.End(0U);
  assert(!policy.AcceptClock(true));
  assert(!policy.Begin(1U));
  assert(policy.LineMayStart() && !policy.SensorAllowed(true));
  assert(policy.AcceptClock(true) && policy.SensorAllowed(true));
}
int main() {
  IndependentFramingAndIntegrity(); UsbIsAtomicAndPreservesOriginalWitnesses();
  UartAssemblyCoherenceAndRealSourceAges(); RawOnlyWitnessesDoNotAcquireAFalsePose();
  ADelayedSensorCallbackCannotConsumeTheNormalSlot();
  BufferedOldStatusCannotRejuvenateLidarAcquisition();
  FasterUartKeepsTheSameBacklogTimeAndPostDrainBarrier();
  puts("lidar_radio_test: PASS"); return 0;
}
