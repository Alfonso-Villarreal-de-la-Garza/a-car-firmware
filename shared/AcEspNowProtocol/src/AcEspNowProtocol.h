#ifndef AC_ESP_NOW_PROTOCOL_H
#define AC_ESP_NOW_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace AcEspNow {

static constexpr size_t kMaxSnapshotBytes = 4095U;
static constexpr size_t kChunkBytes = 220U;
static constexpr size_t kHeaderBytes = 28U;
static constexpr size_t kMaxPacketBytes = kHeaderBytes + kChunkBytes;
static constexpr uint32_t kAssemblyTimeoutMs = 150U;
static constexpr size_t kRetiredSessions = 8U;

namespace Detail {
inline uint32_t UpdateCrc(uint32_t crc, const uint8_t *bytes, size_t length) {
  for (size_t index = 0; index < length; ++index) {
    crc ^= bytes[index];
    for (unsigned bit = 0; bit < 8U; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1U) ? UINT32_C(0xedb88320) : 0U);
    }
  }
  return crc;
}
inline uint16_t Read16(const uint8_t *bytes) {
  return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}
inline uint32_t Read32(const uint8_t *bytes) {
  return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
      ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}
inline void Write16(uint8_t *bytes, uint16_t value) {
  bytes[0] = (uint8_t)value; bytes[1] = (uint8_t)(value >> 8);
}
inline void Write32(uint8_t *bytes, uint32_t value) {
  bytes[0] = (uint8_t)value; bytes[1] = (uint8_t)(value >> 8);
  bytes[2] = (uint8_t)(value >> 16); bytes[3] = (uint8_t)(value >> 24);
}
inline uint32_t PacketCrc(const uint8_t *bytes, size_t payload_bytes) {
  return UpdateCrc(UpdateCrc(UINT32_MAX, bytes, 24U),
                   bytes + kHeaderBytes, payload_bytes) ^ UINT32_MAX;
}
inline bool Newer(uint32_t value, uint32_t previous) {
  uint32_t distance = value - previous;
  return distance != 0U && distance < UINT32_C(0x80000000);
}
} // namespace Detail

/* IEEE CRC-32, reflected polynomial 0xedb88320, initial/final xor 0xffffffff.
 * The CRC of an empty range is zero. Null input also returns zero. */
inline uint32_t Crc32(const void *bytes, size_t length) {
  return bytes ? Detail::UpdateCrc(UINT32_MAX, (const uint8_t *)bytes, length) ^ UINT32_MAX : 0U;
}

inline uint8_t FragmentCount(size_t length) {
  return length != 0U && length <= kMaxSnapshotBytes ?
      (uint8_t)((length + kChunkBytes - 1U) / kChunkBytes) : 0U;
}

/* Caller computes snapshot_crc once for the complete byte range. Input and
 * packet storage must not overlap. JSON content is opaque to this transport. */
inline size_t Encode(uint8_t *out, size_t capacity, uint32_t session,
    uint32_t sequence, const void *json, size_t total_bytes,
    uint32_t snapshot_crc, uint8_t index, uint8_t kind = 1U) {
  uint8_t count = FragmentCount(total_bytes);
  if (!out || !json || session == 0U || count == 0U || index >= count ||
      (kind != 1U && kind != 2U)) { return 0U; }
  size_t offset = (size_t)index * kChunkBytes;
  size_t payload_bytes = total_bytes - offset;
  if (payload_bytes > kChunkBytes) { payload_bytes = kChunkBytes; }
  size_t packet_bytes = kHeaderBytes + payload_bytes;
  if (capacity < packet_bytes) { return 0U; }
  out[0] = 'A'; out[1] = 'C'; out[2] = 'N'; out[3] = '1';
  out[4] = 1U; out[5] = kind; out[6] = index; out[7] = count;
  Detail::Write32(out + 8U, session);
  Detail::Write32(out + 12U, sequence);
  Detail::Write16(out + 16U, (uint16_t)total_bytes);
  Detail::Write16(out + 18U, (uint16_t)payload_bytes);
  Detail::Write32(out + 20U, snapshot_crc);
  memcpy(out + kHeaderBytes, (const uint8_t *)json + offset, payload_bytes);
  Detail::Write32(out + 24U, Detail::PacketCrc(out, payload_bytes));
  return packet_bytes;
}

struct PacketView {
  uint32_t session, sequence, snapshot_crc;
  uint16_t total_bytes, payload_bytes;
  uint8_t index, count;
  const uint8_t *payload;
};

/* The payload view is valid only while the caller retains the input packet.
 * Failure leaves output unchanged; no packed structs or aligned reads occur. */
inline bool Decode(const uint8_t *bytes, size_t length, PacketView *output, uint8_t kind = 1U) {
  if (!bytes || !output || length <= kHeaderBytes || length > kMaxPacketBytes ||
      bytes[0] != 'A' || bytes[1] != 'C' || bytes[2] != 'N' || bytes[3] != '1' ||
      bytes[4] != 1U || bytes[5] != kind || (kind != 1U && kind != 2U)) { return false; }
  PacketView view;
  view.session = Detail::Read32(bytes + 8U);
  view.sequence = Detail::Read32(bytes + 12U);
  view.total_bytes = Detail::Read16(bytes + 16U);
  view.payload_bytes = Detail::Read16(bytes + 18U);
  view.snapshot_crc = Detail::Read32(bytes + 20U);
  view.index = bytes[6]; view.count = bytes[7];
  uint8_t count = FragmentCount(view.total_bytes);
  if (view.session == 0U || count == 0U || view.count != count || view.index >= count) { return false; }
  size_t expected = (size_t)view.total_bytes - (size_t)view.index * kChunkBytes;
  if (expected > kChunkBytes) { expected = kChunkBytes; }
  if (view.payload_bytes != expected || length != kHeaderBytes + expected ||
      Detail::Read32(bytes + 24U) != Detail::PacketCrc(bytes, expected)) { return false; }
  view.payload = bytes + kHeaderBytes;
  *output = view;
  return true;
}

enum class Result { Rejected, Partial, Complete };

/* Single-owner assembler; caller serializes access if a radio callback and
 * another task both use it. It holds exactly one 4096-byte snapshot buffer.
 * A newer sequence supersedes prior data, including a completed snapshot.
 * Session IDs are random nonzero boot identifiers, not ordered counters.
 * The last eight retired sessions are rejected; older history is bounded.
 * This framing and its CRCs provide integrity checks, not authentication. */
class Assembler {
 public:
  explicit Assembler(uint8_t kind = 1U, uint32_t timeout_ms = kAssemblyTimeoutMs)
      : kind_(kind), timeout_ms_(timeout_ms) {}
  /* Same original deadline, also observable when no later packet arrives. */
  bool Expire(uint32_t now_ms) {
    if (have_sequence_ && !complete_ && !blocked_ && received_ &&
        (uint32_t)(now_ms - first_ms_) >= timeout_ms_) {
      blocked_ = true; ++expired_; return true;
    }
    return false;
  }
  Result Accept(const uint8_t *bytes, size_t length, uint32_t now_ms) {
    Expire(now_ms);
    PacketView view;
    if (!Decode(bytes, length, &view, kind_)) { return Result::Rejected; }
    if (!have_session_ || view.session != session_) {
      if (IsRetired(view.session)) { return Result::Rejected; }
      if (have_session_) {
        if (have_sequence_ && !complete_ && !blocked_ && received_) ++superseded_;
        retired_[retired_next_] = session_;
        retired_next_ = (uint8_t)((retired_next_ + 1U) % kRetiredSessions);
        if (retired_count_ < kRetiredSessions) { ++retired_count_; }
      }
      session_ = view.session;
      have_session_ = true;
      have_sequence_ = false;
    }
    if (have_sequence_) {
      if (view.sequence == sequence_) {
        if (complete_ || blocked_) { return Result::Rejected; }
        if ((uint32_t)(now_ms - first_ms_) >= timeout_ms_) {
          blocked_ = true;
          return Result::Rejected;
        }
        if (view.total_bytes != total_bytes_ || view.snapshot_crc != snapshot_crc_ ||
            view.count != count_) { return Result::Rejected; }
      } else {
        if (!Detail::Newer(view.sequence, sequence_)) { return Result::Rejected; }
        if (!complete_ && !blocked_ && received_) ++superseded_;
        Start(view, now_ms);
      }
    } else {
      Start(view, now_ms);
    }
    uint32_t bit = UINT32_C(1) << view.index;
    if ((received_ & bit) != 0U) { return Result::Rejected; }
    memcpy(data_ + (size_t)view.index * kChunkBytes, view.payload, view.payload_bytes);
    received_ |= bit;
    if (received_ != ((UINT32_C(1) << count_) - 1U)) { return Result::Partial; }
    if (Crc32(data_, total_bytes_) != snapshot_crc_) {
      blocked_ = true;
      return Result::Rejected;
    }
    data_[total_bytes_] = 0U;
    complete_ = true;
    last_span_ = (uint32_t)(now_ms - first_ms_);
    if (last_span_ > max_span_) max_span_ = last_span_;
    return Result::Complete;
  }

  const uint8_t *Data() const { return complete_ ? data_ : nullptr; }
  size_t Size() const { return complete_ ? total_bytes_ : 0U; }
  /* Age includes assembly time and continues after completion. */
  uint32_t Age(uint32_t now_ms) const { return complete_ ? (uint32_t)(now_ms - first_ms_) : UINT32_MAX; }
  uint32_t Session() const { return have_session_ ? session_ : 0U; }
  uint32_t Sequence() const { return have_sequence_ ? sequence_ : 0U; }
  uint32_t Superseded() const { return superseded_; }
  uint32_t Expired() const { return expired_; }
  uint32_t LastPacketSpanMs() const { return last_span_; }
  uint32_t MaxPacketSpanMs() const { return max_span_; }

 private:
  bool IsRetired(uint32_t session) const {
    for (uint8_t index = 0; index < retired_count_; ++index) {
      if (retired_[index] == session) { return true; }
    }
    return false;
  }
  void Start(const PacketView &view, uint32_t now_ms) {
    sequence_ = view.sequence;
    snapshot_crc_ = view.snapshot_crc;
    total_bytes_ = view.total_bytes;
    count_ = view.count;
    first_ms_ = now_ms;
    received_ = 0U;
    have_sequence_ = true;
    complete_ = blocked_ = false;
  }

  uint8_t data_[kMaxSnapshotBytes + 1U] = {};
  uint32_t retired_[kRetiredSessions] = {};
  uint32_t session_ = 0U, sequence_ = 0U, snapshot_crc_ = 0U;
  uint32_t first_ms_ = 0U, received_ = 0U;
  uint32_t superseded_ = 0U, expired_ = 0U, last_span_ = 0U, max_span_ = 0U;
  uint16_t total_bytes_ = 0U;
  uint8_t count_ = 0U, retired_count_ = 0U, retired_next_ = 0U;
  uint8_t kind_ = 1U;
  uint32_t timeout_ms_ = kAssemblyTimeoutMs;
  bool have_session_ = false, have_sequence_ = false, complete_ = false, blocked_ = false;
};

} // namespace AcEspNow
#endif
