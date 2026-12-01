#ifndef ACAR_LIDAR_UART_FRESHNESS_H
#define ACAR_LIDAR_UART_FRESHNESS_H
#include <stdint.h>

// Sideband-only receive-age guard. A buffered S1 line is not a fresh clock
// witness simply because the Arduino loop has just consumed it. Core parsing
// continues unchanged; only LiDAR metadata waits for a new post-drain line.
class LidarUartFreshness {
 public:
  explicit LidarUartFreshness(unsigned maximum_queued_bytes = 512U)
      : maximum_queued_bytes_(maximum_queued_bytes) {}
  bool Begin(unsigned queued_bytes) {
    ++loop_;
    if (queued_bytes <= maximum_queued_bytes_) return false;
    blocked_ = true; drained_ = false; return true;
  }
  void End(unsigned remaining_bytes) {
    if (blocked_ && !drained_ && remaining_bytes == 0U) {
      drained_ = true; drained_loop_ = loop_;
    }
  }
  bool LineMayStart() const {
    return !blocked_ || (drained_ && loop_ != drained_loop_);
  }
  bool AcceptClock(bool line_started_fresh) {
    if (!line_started_fresh) return false;
    if (!blocked_) return true;
    if (!drained_ || loop_ == drained_loop_) return false;
    blocked_ = drained_ = false; return true;
  }
  bool SensorAllowed(bool line_started_fresh) const { return !blocked_ && line_started_fresh; }
 private:
  const unsigned maximum_queued_bytes_;
  uint32_t loop_ = 0U, drained_loop_ = 0U;
  bool blocked_ = false, drained_ = false;
};
#endif
