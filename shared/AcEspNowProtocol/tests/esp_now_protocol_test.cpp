#ifdef NDEBUG
#undef NDEBUG
#endif
#include "../src/AcEspNowProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

using AcEspNow::Assembler;
using AcEspNow::Result;

static constexpr size_t kPacketSlots = 19U;
struct Packets {
  uint8_t bytes[kPacketSlots][AcEspNow::kMaxPacketBytes];
  size_t lengths[kPacketSlots];
  uint8_t count;
};

static void Payload(uint8_t *bytes, size_t length) {
  assert(length >= 2U);
  for (size_t index = 0; index < length; ++index) { bytes[index] = (uint8_t)('a' + index % 26U); }
  bytes[0] = bytes[length - 1U] = '"';
}

static void Build(Packets &packets, uint32_t session, uint32_t sequence,
                  const uint8_t *bytes, size_t length, uint32_t crc) {
  packets.count = AcEspNow::FragmentCount(length);
  assert(packets.count != 0U && packets.count <= kPacketSlots);
  for (uint8_t index = 0; index < packets.count; ++index) {
    packets.lengths[index] = AcEspNow::Encode(packets.bytes[index], sizeof(packets.bytes[index]),
        session, sequence, bytes, length, crc, index);
    assert(packets.lengths[index] > AcEspNow::kHeaderBytes);
    assert(packets.lengths[index] <= 248U);
  }
}

static void Build(Packets &packets, uint32_t session, uint32_t sequence,
                  const uint8_t *bytes, size_t length) {
  Build(packets, session, sequence, bytes, length, AcEspNow::Crc32(bytes, length));
}

static Result Accept(Assembler &assembler, const Packets &packets, uint8_t index, uint32_t now) {
  return assembler.Accept(packets.bytes[index], packets.lengths[index], now);
}

static void AssertData(const Assembler &assembler, const uint8_t *bytes, size_t length) {
  assert(assembler.Size() == length && assembler.Data() != nullptr);
  assert(memcmp(assembler.Data(), bytes, length) == 0);
  assert(assembler.Data()[length] == 0U);
}

/* Recompute only the packet checksum after deliberately changing a header.
 * Concatenation is independent of the protocol's internal packet CRC helper. */
static void RepairPacketCrc(uint8_t *packet, size_t length) {
  uint8_t crc_input[244];
  assert(length >= 28U && length <= 248U);
  memcpy(crc_input, packet, 24U);
  memcpy(crc_input + 24U, packet + 28U, length - 28U);
  uint32_t crc = AcEspNow::Crc32(crc_input, length - 4U);
  for (unsigned byte = 0; byte < 4U; ++byte) { packet[24U + byte] = (uint8_t)(crc >> (8U * byte)); }
}

static void GoldenWireAndCrc(void) {
  assert(AcEspNow::Crc32("123456789", 9U) == UINT32_C(0xcbf43926));
  assert(AcEspNow::Crc32("", 0U) == 0U);
  assert(AcEspNow::Crc32(nullptr, 0U) == 0U);
  assert(AcEspNow::Crc32("{}", 2U) == UINT32_C(0xa3a6bf43));
  /* Golden packet generated independently with Node's zlib.crc32. */
  const uint8_t golden[] = {
    0x41,0x43,0x4e,0x31,1,1,0,1,0x78,0x56,0x34,0x12,
    0xf0,0xde,0xbc,0x9a,2,0,2,0,0x43,0xbf,0xa6,0xa3,
    0xd1,0x50,0xa8,0x07,0x7b,0x7d
  };
  uint8_t encoded[248];
  size_t size = AcEspNow::Encode(encoded, sizeof(encoded), UINT32_C(0x12345678),
      UINT32_C(0x9abcdef0), "{}", 2U, UINT32_C(0xa3a6bf43), 0U);
  assert(size == sizeof(golden) && memcmp(encoded, golden, size) == 0);
  AcEspNow::PacketView view;
  assert(AcEspNow::Decode(golden, sizeof(golden), &view));
  assert(view.session == UINT32_C(0x12345678) && view.sequence == UINT32_C(0x9abcdef0));
  assert(view.total_bytes == 2U && view.payload_bytes == 2U && view.index == 0U && view.count == 1U);
  assert(view.snapshot_crc == UINT32_C(0xa3a6bf43) && view.payload == golden + 28U);
  Assembler assembler;
  assert(assembler.Data() == nullptr && assembler.Size() == 0U && assembler.Age(50U) == UINT32_MAX);
  assert(assembler.Session() == 0U && assembler.Sequence() == 0U);
  assert(assembler.Accept(golden, sizeof(golden), 50U) == Result::Complete);
  AssertData(assembler, (const uint8_t *)"{}", 2U);
  assert(assembler.Age(70U) == 20U);
}

static void ValidatePacketShape(void) {
  uint8_t json[441], packet[248];
  Payload(json, sizeof(json));
  uint32_t crc = AcEspNow::Crc32(json, sizeof(json));
  assert(AcEspNow::FragmentCount(0U) == 0U);
  assert(AcEspNow::FragmentCount(1U) == 1U);
  assert(AcEspNow::FragmentCount(220U) == 1U);
  assert(AcEspNow::FragmentCount(221U) == 2U);
  assert(AcEspNow::FragmentCount(4095U) == 19U);
  assert(AcEspNow::FragmentCount(4096U) == 0U);
  assert(AcEspNow::FragmentCount(SIZE_MAX) == 0U);
  assert(AcEspNow::Encode(nullptr, sizeof(packet), 1, 1, json, sizeof(json), crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, sizeof(packet), 1, 1, nullptr, sizeof(json), crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, sizeof(packet), 0, 1, json, sizeof(json), crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, 247U, 1, 1, json, sizeof(json), crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, sizeof(packet), 1, 1, json, 0, crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, sizeof(packet), 1, 1, json, 4096, crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, sizeof(packet), 1, 1, json, SIZE_MAX, crc, 0) == 0U);
  assert(AcEspNow::Encode(packet, sizeof(packet), 1, 1, json, sizeof(json), crc, 3) == 0U);
  size_t length = AcEspNow::Encode(packet, sizeof(packet), 1, 0, json, sizeof(json), crc, 2);
  assert(length == 29U);
  AcEspNow::PacketView view = {};
  assert(AcEspNow::Decode(packet, length, &view));
  assert(view.index == 2U && view.count == 3U && view.payload_bytes == 1U && view.sequence == 0U);
  assert(!AcEspNow::Decode(nullptr, length, &view));
  assert(!AcEspNow::Decode(packet, length, nullptr));
  for (size_t short_length = 0; short_length < length; ++short_length) {
    assert(!AcEspNow::Decode(packet, short_length, &view));
  }
  assert(!AcEspNow::Decode(packet, length + 1U, &view));
  assert(!AcEspNow::Decode(packet, 249U, &view));
  const unsigned fields[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 16, 17, 18, 19};
  for (unsigned field : fields) {
    uint8_t changed[248]; memcpy(changed, packet, length);
    if (field == 8U) { memset(changed + 8U, 0, 4U); }
    else { changed[field] ^= 0x80U; }
    RepairPacketCrc(changed, length);
    view.session = 77U; view.payload = packet;
    assert(!AcEspNow::Decode(changed, length, &view));
    assert(view.session == 77U && view.payload == packet);
  }
}

static void ReorderDuplicatesAndLoss(void) {
  uint8_t json[661]; Payload(json, sizeof(json));
  Packets packets; Build(packets, 17U, 30U, json, sizeof(json));
  Assembler assembler;
  assert(Accept(assembler, packets, 3, 100) == Result::Partial);
  assert(Accept(assembler, packets, 1, 110) == Result::Partial);
  assert(Accept(assembler, packets, 1, 120) == Result::Rejected);
  assert(Accept(assembler, packets, 0, 130) == Result::Partial);
  assert(assembler.Data() == nullptr && assembler.Size() == 0U);
  assert(Accept(assembler, packets, 2, 249) == Result::Complete);
  AssertData(assembler, json, sizeof(json));
  assert(assembler.Age(249) == 149U);
  assert(Accept(assembler, packets, 0, 500) == Result::Rejected);
  AssertData(assembler, json, sizeof(json));
  assert(assembler.Age(500) == 400U);

  Assembler lost;
  assert(Accept(lost, packets, 0, 100) == Result::Partial);
  assert(Accept(lost, packets, 1, 200) == Result::Partial);
  assert(Accept(lost, packets, 2, 249) == Result::Partial);
  assert(Accept(lost, packets, 3, 250) == Result::Rejected);
  assert(Accept(lost, packets, 0, 251) == Result::Rejected);
  assert(Accept(lost, packets, 3, 300) == Result::Rejected);
  assert(lost.Size() == 0U && lost.Age(300) == UINT32_MAX);
  Build(packets, 17U, 31U, json, sizeof(json));
  for (uint8_t index = 0; index < packets.count; ++index) {
    assert(Accept(lost, packets, index, 400U + index) ==
        (index + 1U == packets.count ? Result::Complete : Result::Partial));
  }
  AssertData(lost, json, sizeof(json));
}

static void CorruptionAndConflictingMetadata(void) {
  uint8_t json[440]; Payload(json, sizeof(json));
  Packets good, conflict; Build(good, 10, 11, json, sizeof(json));
  Assembler assembler;
  assert(Accept(assembler, good, 0, 10) == Result::Partial);
  uint8_t corrupted[248]; memcpy(corrupted, good.bytes[1], good.lengths[1]);
  corrupted[28] ^= 1U;
  assert(assembler.Accept(corrupted, good.lengths[1], 20) == Result::Rejected);
  memcpy(corrupted, good.bytes[1], good.lengths[1]); corrupted[24] ^= 1U;
  assert(assembler.Accept(corrupted, good.lengths[1], 30) == Result::Rejected);
  Build(conflict, 10, 11, json, sizeof(json) - 1U);
  assert(Accept(assembler, conflict, 1, 40) == Result::Rejected);
  Build(conflict, 10, 11, json, sizeof(json), AcEspNow::Crc32(json, sizeof(json)) ^ 1U);
  assert(Accept(assembler, conflict, 1, 50) == Result::Rejected);
  assert(Accept(assembler, good, 1, 60) == Result::Complete);
  AssertData(assembler, json, sizeof(json));

  /* Every packet is internally CRC-valid, but the combined snapshot is not. */
  Assembler bad_snapshot;
  Build(conflict, 10, 12, json, sizeof(json), 0U);
  assert(Accept(bad_snapshot, conflict, 0, 0) == Result::Partial);
  assert(Accept(bad_snapshot, conflict, 1, 1) == Result::Rejected);
  assert(bad_snapshot.Size() == 0U && bad_snapshot.Data() == nullptr);
  Build(good, 10, 12, json, sizeof(json));
  assert(Accept(bad_snapshot, good, 0, 2) == Result::Rejected);
  assert(Accept(bad_snapshot, good, 1, 3) == Result::Rejected);
}

static void SequenceAndClockWrap(void) {
  uint8_t json[221]; Payload(json, sizeof(json));
  Packets packets; Assembler assembler;
  Build(packets, 1, UINT32_MAX - 1U, json, sizeof(json));
  assert(Accept(assembler, packets, 0, UINT32_MAX - 10U) == Result::Partial);
  assert(Accept(assembler, packets, 1, 5U) == Result::Complete);
  assert(assembler.Age(5U) == 16U);
  Build(packets, 1, UINT32_MAX, json, sizeof(json));
  assert(Accept(assembler, packets, 1, 10) == Result::Partial);
  assert(assembler.Data() == nullptr);
  Build(packets, 1, 0, json, sizeof(json));
  assert(Accept(assembler, packets, 0, 20) == Result::Partial);
  assert(Accept(assembler, packets, 1, 21) == Result::Complete);
  assert(assembler.Sequence() == 0U);
  Build(packets, 1, UINT32_MAX, json, sizeof(json));
  assert(Accept(assembler, packets, 0, 22) == Result::Rejected);
  Build(packets, 1, UINT32_C(0x80000000), json, sizeof(json));
  assert(Accept(assembler, packets, 0, 23) == Result::Rejected);
  assert(assembler.Sequence() == 0U);
  Build(packets, 1, 1, json, sizeof(json));
  assert(Accept(assembler, packets, 1, UINT32_MAX - 99U) == Result::Partial);
  assert(Accept(assembler, packets, 0, 50U) == Result::Rejected);
  assert(Accept(assembler, packets, 0, 51U) == Result::Rejected);
}

static void RandomSessionsAndRetiredReplay(void) {
  uint8_t json[221]; Payload(json, sizeof(json));
  Packets packets; Assembler assembler;
  const uint32_t sessions[] = {UINT32_MAX, 1, 5000, 2, 4000, 3, 3000, 4, 2000};
  for (size_t index = 0; index < sizeof(sessions) / sizeof(sessions[0]); ++index) {
    Build(packets, sessions[index], 9, json, sizeof(json));
    assert(Accept(assembler, packets, 1, (uint32_t)index * 10U) == Result::Partial);
    assert(Accept(assembler, packets, 0, (uint32_t)index * 10U + 1U) == Result::Complete);
    assert(assembler.Session() == sessions[index]);
  }
  for (size_t index = 0; index < 8U; ++index) {
    Build(packets, sessions[index], 10, json, sizeof(json));
    assert(Accept(assembler, packets, 0, 100U + (uint32_t)index) == Result::Rejected);
    assert(assembler.Session() == 2000U && assembler.Sequence() == 9U);
  }
  AssertData(assembler, json, sizeof(json));
}

static void MaximumAndEveryBoundary(void) {
  static_assert(sizeof(Assembler) <= 4352U, "one snapshot plus bounded metadata only");
  uint8_t json[4095]; Payload(json, sizeof(json));
  const size_t lengths[] = {2, 219, 220, 221, 439, 440, 441, 4095};
  for (size_t length : lengths) {
    Packets packets; Build(packets, 88, 99, json, length);
    Assembler assembler;
    for (uint8_t iteration = 0; iteration < packets.count; ++iteration) {
      uint8_t index = (uint8_t)(packets.count - iteration - 1U);
      assert(Accept(assembler, packets, index, iteration) ==
          (iteration + 1U == packets.count ? Result::Complete : Result::Partial));
    }
    AssertData(assembler, json, length);
  }
}

static void AssemblyObservabilityKeepsDeadline(void) {
  uint8_t json[441]; Payload(json,sizeof(json));Packets packets;Assembler a;
  Build(packets,9,1,json,sizeof(json));
  assert(Accept(a,packets,0,100)==Result::Partial);
  Build(packets,9,2,json,sizeof(json));
  assert(Accept(a,packets,0,110)==Result::Partial);
  assert(a.Superseded()==1&&a.Expired()==0);
  assert(!a.Expire(259));assert(a.Expire(260));assert(!a.Expire(261));
  assert(a.Expired()==1&&a.Size()==0&&a.Data()==nullptr);
  assert(Accept(a,packets,1,261)==Result::Rejected);
  Build(packets,9,3,json,sizeof(json));
  assert(Accept(a,packets,0,300)==Result::Partial);
  assert(Accept(a,packets,1,310)==Result::Partial);
  assert(Accept(a,packets,2,320)==Result::Complete);
  assert(a.LastPacketSpanMs()==20&&a.MaxPacketSpanMs()==20);
  assert(!a.Expire(2000)&&a.Expired()==1&&a.Superseded()==1);
  Build(packets,9,4,json,sizeof(json));
  assert(Accept(a,packets,0,2100)==Result::Partial);
  assert(Accept(a,packets,1,2140)==Result::Partial);
  assert(Accept(a,packets,2,2249)==Result::Complete);
  assert(a.LastPacketSpanMs()==149&&a.MaxPacketSpanMs()==149);
  assert(a.Superseded()==1); // completed sequence replacement is not a loss
}

int main(void) {
  GoldenWireAndCrc();
  ValidatePacketShape();
  ReorderDuplicatesAndLoss();
  CorruptionAndConflictingMetadata();
  SequenceAndClockWrap();
  RandomSessionsAndRetiredReplay();
  MaximumAndEveryBoundary();
  AssemblyObservabilityKeepsDeadline();
  puts("esp_now_protocol_test: PASS");
  return 0;
}
