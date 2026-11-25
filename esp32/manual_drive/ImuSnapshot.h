#ifndef ACAR_IMU_SNAPSHOT_H
#define ACAR_IMU_SNAPSHOT_H

#include <AcImuProtocol.h>
#include <stdint.h>

// One bounded UART report is at most 480 bytes: under 42 ms at 115200 8N1.
// This allowance is in addition to the source-reported age and ESP residence.
static constexpr uint32_t ACAR_IMU_UART_ALLOWANCE_MS = 42U;
static constexpr uint32_t ACAR_IMU_CLOCK_MAX_AGE_MS = 300U;

struct ImuSnapshotRecord {
  AcImuFrame frame = {};
  uint32_t received_ms = 0;
  uint32_t extra_age_ms = ACAR_IMU_UART_ALLOWANCE_MS;
  bool have = false;
};

static inline uint32_t ImuSnapshot_TransportAge(const ImuSnapshotRecord &value,
                                               uint32_t now) {
  if (!value.have) return UINT32_MAX;
  uint64_t age = (uint32_t)(now - value.received_ms);
  age += value.extra_age_ms;
  return age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
}

// Observational only. Invalid publications still advance sequence and revoke
// a previous heading. A duplicate never refreshes the receive timestamp.
class ImuSnapshot {
 public:
  // The timestamp is sampled before the UART write, and registered only if
  // that complete command was accepted by the writer. No actuator is touched.
  void SentCommand(uint32_t seq, uint32_t esp_sent_ms) {
    for (unsigned index = 0; index < sent_count_; ++index)
      if (sent_[index].seq == seq) return; // A retry cannot move its send time.
    sent_[sent_next_] = {seq, esp_sent_ms};
    sent_next_ = (sent_next_ + 1U) % kSentCommands;
    if (sent_count_ < kSentCommands) ++sent_count_;
  }

  bool ObserveStmStatus(uint32_t stm_uptime, uint32_t ack_seq, uint32_t esp_now) {
    if (have_ack_ && !Newer(ack_seq, last_ack_sequence_)) return false;
    for (unsigned index = 0; index < sent_count_; ++index) {
      if (sent_[index].seq != ack_seq) continue;
      uint32_t round_trip = esp_now - sent_[index].sent_ms;
      if (round_trip > ACAR_IMU_CLOCK_MAX_AGE_MS) return false;
      // STM uptime was measured somewhere inside this known round trip.
      // Adding the entire RTT gives an upper clock bound even if the whole
      // S1+I1 burst waited in the ESP receive queue before it was parsed.
      anchor_upper_uptime_ = stm_uptime + round_trip;
      anchor_ms_ = esp_now;
      have_anchor_ = have_ack_ = true;
      last_ack_sequence_ = ack_seq;
      return true;
    }
    return false;
  }

  bool Accept(const AcImuFrame &frame, uint32_t now) {
    if (!AcImu_Valid(&frame)) return false;
    bool clock_fresh = have_anchor_ && now - anchor_ms_ <= ACAR_IMU_CLOCK_MAX_AGE_MS;
    if ((frame.flags & AC_IMU_FLAG_YAW_VALID) != 0U && !clock_fresh) return false;
    uint64_t source_age_upper = (uint64_t)frame.age_ms + ACAR_IMU_UART_ALLOWANCE_MS;
    if (clock_fresh) {
      uint32_t upper_uptime = anchor_upper_uptime_ + (now - anchor_ms_);
      int32_t lag = SignedDifference(upper_uptime, frame.time_ms);
      if (lag < -(int32_t)ACAR_IMU_UART_ALLOWANCE_MS) return false;
      if (lag >= 0 && (uint64_t)(uint32_t)lag + ACAR_IMU_UART_ALLOWANCE_MS > source_age_upper)
        source_age_upper = (uint64_t)(uint32_t)lag + ACAR_IMU_UART_ALLOWANCE_MS;
    }
    if (versioned_) {
      if (frame.boot_id == last_boot_) {
        if (!Newer(frame.seq, last_sequence_)) return false;
        if (frame.origin_seq != last_origin_ &&
            !Newer(frame.origin_seq, last_origin_)) return false;
      } else {
        for (unsigned i = 0; i < retired_count_; ++i)
          if (retired_[i] == frame.boot_id) return false;
        // Boot zero is an unanchored startup publication, never valid yaw.
        if (last_boot_ != 0U) {
          retired_[retired_next_] = last_boot_;
          retired_next_ = (retired_next_ + 1U) % 4U;
          if (retired_count_ < 4U) ++retired_count_;
        }
      }
    }
    value_.frame = frame;
    value_.received_ms = now;
    uint32_t bounded_age = source_age_upper > UINT32_MAX ? UINT32_MAX : (uint32_t)source_age_upper;
    value_.extra_age_ms = bounded_age - frame.age_ms;
    value_.have = true;
    versioned_ = true;
    last_boot_ = frame.boot_id;
    last_origin_ = frame.origin_seq;
    last_sequence_ = frame.seq;
    return true;
  }

  void Invalidate() {
    value_.have = false;
    have_anchor_ = have_ack_ = false;
    sent_count_ = sent_next_ = 0;
  }
  ImuSnapshotRecord Snapshot() const { return value_; }

 private:
  static bool Newer(uint32_t value, uint32_t previous) {
    uint32_t difference = value - previous;
    return difference != 0U && difference < UINT32_C(0x80000000);
  }
  static int32_t SignedDifference(uint32_t value, uint32_t previous) {
    uint32_t difference = value - previous;
    return difference <= INT32_MAX ? (int32_t)difference :
        -(int32_t)(UINT32_MAX - difference) - 1;
  }
  static constexpr unsigned kSentCommands = 8U;
  struct Sent { uint32_t seq, sent_ms; };
  Sent sent_[kSentCommands] = {};
  unsigned sent_count_ = 0, sent_next_ = 0;
  uint32_t anchor_upper_uptime_ = 0, anchor_ms_ = 0, last_ack_sequence_ = 0;
  bool have_anchor_ = false, have_ack_ = false;
  ImuSnapshotRecord value_;
  bool versioned_ = false;
  uint32_t last_boot_ = 0, last_origin_ = 0, last_sequence_ = 0;
  uint32_t retired_[4] = {};
  unsigned retired_count_ = 0, retired_next_ = 0;
};

#endif
