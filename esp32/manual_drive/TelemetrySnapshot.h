#ifndef ACAR_TELEMETRY_SNAPSHOT_H
#define ACAR_TELEMETRY_SNAPSHOT_H

#include <AcTelemetryProtocol.h>
#include <string.h>

// Only a complete, consistent, CRC-validated four-wheel snapshot is published.
class TelemetrySnapshotAssembler {
 public:
  void Reset() { started_ = false; mask_ = 0; }

  bool Accept(const AcTelemetryWheel &wheel, uint32_t now = 0) {
    if (!AcTelemetry_Valid(&wheel)) { return false; }
    if (!started_ || Newer(wheel.seq, sequence_)) {
      started_ = true;
      sequence_ = wheel.seq;
      mask_ = 0;
      first_ = wheel;
      started_ms_ = now;
    } else if (wheel.seq != sequence_) { return false; }
    if (wheel.time != first_.time || wheel.state != first_.state ||
        wheel.faults != first_.faults || wheel.drivers != first_.drivers ||
        wheel.valid != first_.valid || wheel.enabled != first_.enabled ||
        (mask_ & (1U << wheel.wheel)) != 0) { return false; }
    wheels_[wheel.wheel] = wheel;
    mask_ |= (uint8_t)(1U << wheel.wheel);
    return mask_ == 15;
  }

  const AcTelemetryWheel *Wheels() const { return wheels_; }
  uint32_t StartedMs() const { return started_ms_; }

 private:
  static bool Newer(uint32_t value, uint32_t previous) {
    uint32_t difference = value - previous;
    return difference != 0 && difference < UINT32_C(0x80000000);
  }
  bool started_ = false;
  uint8_t mask_ = 0;
  uint32_t sequence_ = 0;
  uint32_t started_ms_ = 0;
  AcTelemetryWheel first_ = {};
  AcTelemetryWheel wheels_[4] = {};
};

#endif
