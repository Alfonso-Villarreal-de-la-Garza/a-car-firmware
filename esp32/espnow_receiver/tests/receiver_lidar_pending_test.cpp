#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include "../espnow_receiver.ino"

static void Reset() {
  delete radioQueue; delete lidarQueue;
  radioQueue=xQueueCreate(queueDepth,sizeof(RadioPacket));
  lidarQueue=xQueueCreate(8U,sizeof(RadioPacket));
  assembler=AcEspNow::Assembler();
  lidarAssembler=AcEspNow::Assembler(AcLidarRadio::kPacketKind,AcLidarRadio::kAssemblyTimeoutMs);
  Serial=FakeSerial(); fakeNow=100U; ready=true; receiverSession=123U;
  usbLength=usbOffset=lidarUsbLength=lidarUsbOffset=0U; lidarPending=false;
  lidarUsbDrops=lidarRejected=lidarSnapshots=lidarQueueExpired=usbDrops=snapshots=0U;
}

static void Enqueue(const void *body, size_t length, uint32_t sequence, uint8_t kind) {
  const uint32_t crc=AcEspNow::Crc32(body,length);
  for(uint8_t index=0;index<AcEspNow::FragmentCount(length);++index) {
    uint8_t packet[AcEspNow::kMaxPacketBytes];
    const size_t size=AcEspNow::Encode(packet,sizeof(packet),77U,sequence,body,length,crc,index,kind);
    assert(size); ReceivePacket(carAddress,packet,static_cast<int>(size));
  }
}
static void EnqueueScan(uint32_t publication) {
  AcLidarCloud cloud={}; cloud.boot_id=7U;cloud.probe=2U;cloud.seq=114U;
  cloud.time_ms=1000U;cloud.duration_ms=100U;
  for(unsigned index=0;index<AC_LIDAR_BINS;++index)cloud.bins[index]=1000U+index;
  const uint32_t ages[3]={UINT32_MAX,UINT32_MAX,UINT32_MAX};
  uint8_t body[AcLidarRadio::kMaxBytes];
  const size_t size=AcLidarRadio::EncodeScan(body,sizeof(body),cloud,100U,ages);
  assert(size==505U);Enqueue(body,size,publication,AcLidarRadio::kPacketKind);
}
static void EnqueueStatus(uint32_t publication) {
  AcLidarStatus status={7U,5U,1100U,15U,2U,99U,0U,0U};
  uint8_t body[AcLidarRadio::kMaxBytes];
  const size_t size=AcLidarRadio::EncodeStatus(body,sizeof(body),status,50U);
  assert(size==37U);Enqueue(body,size,publication,AcLidarRadio::kPacketKind);
}
static unsigned Occurrences(const std::string &text, const std::string &value) {
  unsigned count=0;size_t at=0;
  while((at=text.find(value,at))!=std::string::npos){++count;at+=value.size();}
  return count;
}
static void CompleteScanCannotBeReplacedByFollowingStatusWhileUsbIsBusy() {
  Reset();EnqueueScan(10U);EnqueueStatus(11U);
  assert(lidarQueue->items.size()==4U);
  loop();
  assert(lidarPending&&lidarAssembler.Sequence()==10U&&lidarQueue->items.size()==1U);
  for(unsigned i=0;i<3U;++i)loop();
  assert(lidarPending&&lidarAssembler.Sequence()==10U&&lidarQueue->items.size()==1U);
  AcLidarRadio::Payload retained;
  assert(AcLidarRadio::Decode(lidarAssembler.Data(),lidarAssembler.Size(),&retained));
  assert(retained.kind==AcLidarRadio::kScan&&retained.cloud.seq==114U);
  // Core still has priority even while the completed SCAN owns its assembler.
  const char core[]="{\"schema\":1}";Enqueue(core,strlen(core),50U,1U);loop();
  assert(usbLength&&snapshots==1U&&lidarPending);
  Serial.capacity=512;
  for(unsigned i=0;i<20U;++i)loop();
  const auto coreAt=Serial.output.find("\"bridge\":\"espnow\"");
  const auto scanAt=Serial.output.find("\"kind\":\"scan\"");
  const auto statusAt=Serial.output.find("\"kind\":\"status\"");
  assert(coreAt<scanAt&&scanAt<statusAt);
  assert(Occurrences(Serial.output,"\"kind\":\"scan\"")==1U);
  assert(Occurrences(Serial.output,"\"kind\":\"status\"")==1U);
  assert(Occurrences(Serial.output,"\n")==3U);
  assert(lidarSnapshots==2U&&!lidarPending&&lidarQueue->items.empty());
  assert(!lidarUsbDrops&&!lidarRejected&&!lidarQueueExpired&&!usbDrops);
}
static void CompletedScanExpiresAtOriginal300msEvenWithUsbStillBlocked() {
  Reset();EnqueueScan(20U);loop();assert(lidarPending);
  fakeNow=399U;loop();assert(lidarPending&&lidarUsbDrops==0U);
  fakeNow=400U;loop();assert(!lidarPending&&lidarUsbDrops==1U);
  loop();assert(lidarUsbDrops==1U&&Serial.output.empty());
  EnqueueStatus(21U);loop();assert(lidarPending&&lidarAssembler.Sequence()==21U);
  Serial.capacity=512;loop();
  assert(!lidarPending&&Serial.output.find("\"kind\":\"status\"")!=std::string::npos);
  assert(Serial.output.find("\"kind\":\"scan\"")==std::string::npos);
}
static void StatisticsCannotSplitAPartiallyWrittenLidarJsonLine() {
  Reset();fakeNow=1990U;EnqueueScan(30U);Serial.capacity=512;loop();
  assert(lidarUsbLength&&lidarUsbOffset>0U&&lidarUsbOffset<lidarUsbLength);
  fakeNow=2000U;Serial.capacity=180;loop();
  assert(lidarUsbLength&&lidarUsbOffset<lidarUsbLength);
  assert(Serial.output.find("gateway_stats")==std::string::npos);
  for(unsigned i=0;i<20U;++i)loop();
  const auto newline=Serial.output.find('\n');
  const auto statistics=Serial.output.find("gateway_stats");
  assert(newline!=std::string::npos&&statistics!=std::string::npos&&statistics>newline);
  assert(Serial.output[newline-1U]=='}');
  assert(Occurrences(Serial.output,"\"kind\":\"scan\"")==1U);
}
int main() {
  CompleteScanCannotBeReplacedByFollowingStatusWhileUsbIsBusy();
  CompletedScanExpiresAtOriginal300msEvenWithUsbStillBlocked();
  StatisticsCannotSplitAPartiallyWrittenLidarJsonLine();
  puts("receiver_lidar_pending_test: PASS (production .ino, blocked USB, core priority, SCAN then L4, 300ms expiry, atomic statistics)");
}
