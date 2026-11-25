#ifndef ACAR_NETWORK_POLICY_H
#define ACAR_NETWORK_POLICY_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

namespace AcarNetwork {
static constexpr uint32_t kRequestTimeoutMs = 1000;
static constexpr uint32_t kResponseTimeoutMs = 500;
static constexpr uint32_t kPublishPeriodMs = 200;
static constexpr size_t kMaxWebSockets = 2;
static constexpr size_t kMaxConnections = 5;
static constexpr size_t kContentSecurityPolicyBytes = 320;
static constexpr char kContentSecurityPolicyFormat[] =
    "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
    "img-src 'self' data:; connect-src 'self' ws://%u.%u.%u.%u ws://acar.local; "
    "frame-ancestors 'none'; base-uri 'self'; form-action 'self'";
// Four decimal octets replace four two-character conversion specifiers.
static_assert(sizeof(kContentSecurityPolicyFormat) + 4U <= kContentSecurityPolicyBytes,
              "bounded CSP storage must fit every IPv4 address");

// Use the interface's numeric address, never an untrusted Host header. Safari
// versions that do not extend 'self' to WebSocket still receive exact origins.
inline bool BuildContentSecurityPolicy(char *destination, size_t capacity,
                                      uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
  if (!destination || capacity == 0U) return false;
  int length = snprintf(destination, capacity, kContentSecurityPolicyFormat,
                        (unsigned)a, (unsigned)b, (unsigned)c, (unsigned)d);
  if (length < 0 || (size_t)length >= capacity) {
    destination[0] = '\0';
    return false;
  }
  return true;
}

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

// A new request can reuse a socket whose previous response budget expired.
// IDF sends a WebSocket 101 before invoking our handler, so clear that old TX
// budget when reception begins. Further reads must not renew either deadline.
inline void BeginReceive(Deadline &receive, Deadline &transmit, uint32_t now) {
  if (!receive.Active()) {
    receive.Start(now);
    transmit.Reset();
  }
}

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
