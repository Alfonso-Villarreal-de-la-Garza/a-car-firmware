#ifndef ACAR_RECOVERY_REQUEST_H
#define ACAR_RECOVERY_REQUEST_H

#include <AcManualProtocol.h>

// A reply to a later HELLO/STOP must never be reported as recovery acceptance.
class RecoveryRequest {
 public:
  enum Result { NONE, ACCEPTED, REJECTED, UNCONFIRMED, TIMED_OUT };
  void Begin(uint32_t sequence, uint32_t now) {
    sequence_ = sequence;
    started_ms_ = now;
    pending_ = true;
  }
  void Cancel() { pending_ = false; }
  bool Pending() const { return pending_; }
  Result Expire(uint32_t now) {
    if (!pending_ || now - started_ms_ < 300U) { return NONE; }
    pending_ = false;
    return TIMED_OUT;
  }
  Result Observe(const AcManualStatus &status, uint32_t now) {
    Result timeout = Expire(now);
    if (timeout != NONE) { return timeout; }
    if (!pending_ || (status.ackseq != sequence_ &&
        !AcManual_SequenceNewer(status.ackseq, sequence_))) { return NONE; }
    pending_ = false;
    if (status.ackseq != sequence_) { return UNCONFIRMED; }
    if (status.reason == AC_MANUAL_REASON_RECOVERY_REJECTED) { return REJECTED; }
    if (status.reason == AC_MANUAL_REASON_RECOVERED &&
        status.state == AC_MANUAL_DISARMED && !status.faults && status.valid == 15U) {
      return ACCEPTED;
    }
    return UNCONFIRMED;
  }
 private:
  uint32_t sequence_ = 0;
  uint32_t started_ms_ = 0;
  bool pending_ = false;
};

#endif
