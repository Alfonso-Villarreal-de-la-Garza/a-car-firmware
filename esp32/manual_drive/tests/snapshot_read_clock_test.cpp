#include "../SnapshotReadClock.h"
#include <assert.h>
#include <stdio.h>

struct Snapshot {
  uint32_t received_ms, manual_ms, diagnostic_ms, pose_received_ms;
  uint32_t sequence;
};

static void ProducerWinsLock(uint32_t started, uint32_t published,
                             uint32_t after_copy) {
  Snapshot shared = {started - 10U, started - 10U, started - 10U,
                     started - 10U, 1};
  Snapshot copied = {};
  unsigned phase = 0;
  uint32_t clock = started;
  const uint32_t now = AcarSnapshotReadClock::CopyThenSample(copied,
      [&](Snapshot &destination) {
        assert(phase == 0); // The reader has not sampled the clock yet.
        phase = 1;
        // Deterministic interleaving: a producer wins the mutex while this
        // reader waits, then publishes timestamps later than entry time.
        clock = published;
        shared = {published, published, published, published, 2};
        destination = shared;
        // The producer may continue after unlocking; the copy stays immutable.
        shared.sequence = 3;
        clock = after_copy;
        phase = 2;
      }, [&]() {
        assert(phase == 2); // The real helper must copy before reading time.
        phase = 3;
        return clock;
      });
  assert(phase == 3);
  assert(copied.sequence == 2);
  assert(now == after_copy);
  const uint32_t expected_age = after_copy - published;
  assert(now - copied.received_ms == expected_age);
  assert(now - copied.manual_ms == expected_age);
  assert(now - copied.diagnostic_ms == expected_age);
  assert(now - copied.pose_received_ms == expected_age);
  assert(now - copied.manual_ms < 1000U);
  // This same interleaving failed with the former clock-before-copy order.
  assert((uint32_t)(started - copied.manual_ms) >= 1000U);
}

static void OldDataStillExpires() {
  const Snapshot source = {500, 600, 400, 450, 7};
  Snapshot copied = {};
  uint32_t clock = 1599;
  uint32_t now = AcarSnapshotReadClock::CopyThenSample(copied,
      [&](Snapshot &destination) { destination = source; },
      [&]() { return clock; });
  assert(now - copied.manual_ms == 999U);
  assert(now - copied.manual_ms < 1000U);
  assert(now - copied.received_ms == 1099U); // Already stale to the GUI.
  ++clock;
  now = AcarSnapshotReadClock::CopyThenSample(copied,
      [&](Snapshot &destination) { destination = source; },
      [&]() { return clock; });
  assert(now - copied.manual_ms == 1000U);
  assert(!(now - copied.manual_ms < 1000U));
  assert(copied.sequence == 7); // Reading never renews producer timestamps.
  assert(copied.received_ms == source.received_ms);
}

int main() {
  ProducerWinsLock(1000U, 1001U, 1001U);
  ProducerWinsLock(1000U, 1005U, 1010U);
  ProducerWinsLock(UINT32_MAX - 2U, 1U, 3U); // Clock wraps while waiting.
  ProducerWinsLock(UINT32_MAX - 20U, UINT32_MAX - 10U, 5U);
  OldDataStillExpires();
  puts("Snapshot copy-before-clock ordering, interleaving, wrap and expiry tests passed");
}
