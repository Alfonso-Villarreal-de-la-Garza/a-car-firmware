#ifndef ACAR_NETWORK_POLICY_H
#define ACAR_NETWORK_POLICY_H

#include <stdint.h>
#include <stddef.h>

namespace AcarNetwork {
static constexpr uint32_t kRequestTimeoutMs = 1000;
static constexpr uint32_t kResponseTimeoutMs = 500;
static constexpr uint32_t kPublishPeriodMs = 200;
static constexpr size_t kMaxWebSockets = 2;
static constexpr size_t kMaxConnections = 5;

// Wrap-safe absolute budgets. Progress never renews a request/response deadline.
class Deadline {
 public:
  void Start(uint32_t now) { started_ = now; active_ = true; }
  void Reset() { active_ = false; }
  bool Active() const { return active_; }
  bool Expired(uint32_t now, uint32_t budget) const {
    return active_ && (uint32_t)(now - started_) >= budget;
  }
 private:
  uint32_t started_ = 0;
  bool active_ = false;
};

// One queued server job, with no per-client payload queue. The job reads the
// current snapshot when it runs, so a slow client cannot accumulate history.
class LatestOnlyWork {
 public:
  bool TryQueue() { return !__atomic_exchange_n(&queued_, true, __ATOMIC_ACQ_REL); }
  void Complete() { __atomic_store_n(&queued_, false, __ATOMIC_RELEASE); }
  bool Queued() const { return __atomic_load_n(&queued_, __ATOMIC_ACQUIRE); }
 private:
  bool queued_ = false;
};

class WebSocketClients {
 public:
  WebSocketClients() { for (size_t i = 0; i < kMaxWebSockets; ++i) slots_[i] = -1; }
  bool Add(int fd) {
    if (fd < 0) return false;
    for (size_t i = 0; i < kMaxWebSockets; ++i) if (slots_[i] == fd) return true;
    for (size_t i = 0; i < kMaxWebSockets; ++i) {
      if (slots_[i] < 0) { slots_[i] = fd; return true; }
    }
    return false;
  }
  void Remove(int fd) {
    for (size_t i = 0; i < kMaxWebSockets; ++i) if (slots_[i] == fd) slots_[i] = -1;
  }
  int At(size_t index) const { return index < kMaxWebSockets ? slots_[index] : -1; }
  unsigned Count() const {
    unsigned count = 0;
    for (size_t i = 0; i < kMaxWebSockets; ++i) if (slots_[i] >= 0) ++count;
    return count;
  }
 private:
  int slots_[kMaxWebSockets];
};
}
#endif
