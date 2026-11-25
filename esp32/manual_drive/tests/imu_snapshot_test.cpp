#include "../ImuSnapshot.h"
#include <assert.h>
#include <stdio.h>

static AcImuFrame Frame(uint32_t boot, uint32_t origin, uint32_t sequence) {
  AcImuFrame value = {};
  value.boot_id = boot; value.origin_seq = origin; value.seq = sequence;
  value.time_ms = 1234; value.age_ms = 10;
  value.flags = 31; value.calibration = 2;
  value.yaw_mdeg = 90000; value.rate_mdps = 300;
  return value;
}

static void Anchor(ImuSnapshot &stream, uint32_t command, uint32_t now,
                   uint32_t stm_uptime = 1244U) {
  stream.SentCommand(command, now);
  assert(stream.ObserveStmStatus(stm_uptime, command, now));
}

static void WholeBurstQueueAge() {
  ImuSnapshot delayed;
  delayed.SentCommand(1, 100);
  assert(!delayed.ObserveStmStatus(5000, 1, 500)); // Entire burst queued 400 ms.
  AcImuFrame frame = Frame(11, 1, 1); frame.time_ms = 4990;
  assert(!delayed.Accept(frame, 500));
  assert(!delayed.Snapshot().have);
  frame.flags = 7; frame.calibration = 1;
  assert(delayed.Accept(frame, 500)); // Calibrating/fault status needs no clock.

  ImuSnapshot queued;
  queued.SentCommand(8, 1000);
  assert(queued.ObserveStmStatus(5000, 8, 1200)); // Known 200 ms round trip.
  frame = Frame(11, 1, 1); frame.time_ms = 4990;
  assert(queued.Accept(frame, 1200));
  assert(queued.Snapshot().extra_age_ms == 242U); // (5000+200-4990)+42-raw10.
  assert(ImuSnapshot_TransportAge(queued.Snapshot(), 1200) + frame.age_ms == 252U);
  assert(ImuSnapshot_TransportAge(queued.Snapshot(), 1250) + frame.age_ms == 302U);

  // A later acknowledged command rebases the bound, including its own RTT.
  queued.SentCommand(9, 1380);
  assert(queued.ObserveStmStatus(5200, 9, 1400));
  frame.seq = 2; frame.time_ms = 5210;
  assert(queued.Accept(frame, 1400));
  assert(queued.Snapshot().extra_age_ms == 42U);
  assert(ImuSnapshot_TransportAge(queued.Snapshot(), 1400) + frame.age_ms == 52U);
}

static void ClockLifetimeAndCommandRing() {
  ImuSnapshot stream;
  assert(!stream.Accept(Frame(11, 1, 1), 0));
  assert(!stream.ObserveStmStatus(1244, 1, 0)); // Unknown ACK cannot anchor.
  Anchor(stream, 1, 100);
  assert(!stream.ObserveStmStatus(1244, 1, 350)); // Duplicate does not renew.
  AcImuFrame frame = Frame(11, 1, 1); frame.time_ms += 300U;
  assert(stream.Accept(frame, 400)); // Exactly the 300 ms anchor limit.
  frame.seq = 2; ++frame.time_ms;
  assert(!stream.Accept(frame, 401));
  assert(stream.Snapshot().frame.seq == 1U);
  stream.Invalidate();
  assert(!stream.ObserveStmStatus(1545, 1, 402)); // Ring was cleared as well.
  Anchor(stream, 2, 402, 1545);
  frame.seq = 1;
  assert(!stream.Accept(frame, 402)); // I1 replay history was preserved.
  frame.seq = 2;
  assert(stream.Accept(frame, 402));

  ImuSnapshot ring;
  for (uint32_t command = 1; command <= 9; ++command) ring.SentCommand(command, 100U + command);
  assert(!ring.ObserveStmStatus(1244, 1, 120)); // Oldest of nine was evicted.
  assert(ring.ObserveStmStatus(1244, 2, 120));
  assert(!ring.ObserveStmStatus(1244, 1, 121));
  assert(!ring.ObserveStmStatus(1244, 2, 122));
  assert(!ring.ObserveStmStatus(1244, 100, 123));
  ImuSnapshot duplicate_send;
  duplicate_send.SentCommand(4, 0);
  duplicate_send.SentCommand(4, 250);
  assert(!duplicate_send.ObserveStmStatus(1244, 4, 301));
}

static void FutureAndWrappedClocks() {
  ImuSnapshot stream;
  Anchor(stream, UINT32_MAX, 100, 1000);
  AcImuFrame frame = Frame(11, 1, 1); frame.time_ms = 1042;
  assert(stream.Accept(frame, 100)); // One UART allowance ahead is bounded.
  frame.seq = 2; frame.time_ms = 1043;
  assert(!stream.Accept(frame, 100));
  stream.SentCommand(0, 101);
  assert(stream.ObserveStmStatus(1001, 0, 101)); // Command sequence wraps.
  frame.time_ms = 1000;
  assert(stream.Accept(frame, 101));

  ImuSnapshot wrapping;
  wrapping.SentCommand(10, UINT32_MAX - 20U);
  assert(wrapping.ObserveStmStatus(UINT32_MAX - 10U, 10, 9U)); // RTT=30 ms.
  frame = Frame(20, 1, UINT32_MAX); frame.time_ms = UINT32_MAX - 20U;
  assert(wrapping.Accept(frame, 9U));
  assert(wrapping.Snapshot().extra_age_ms == 72U); // Source lag40+42-raw10.
  assert(ImuSnapshot_TransportAge(wrapping.Snapshot(), 19U) == 82U);
  frame.seq = 0; frame.time_ms = 0;
  assert(wrapping.Accept(frame, 20U));
  assert(!wrapping.ObserveStmStatus(0, 10, 25U));
}

int main() {
  WholeBurstQueueAge();
  ClockLifetimeAndCommandRing();
  FutureAndWrappedClocks();
  ImuSnapshot stream;
  assert(ImuSnapshot_TransportAge(stream.Snapshot(), 0) == UINT32_MAX);
  Anchor(stream, 1, 100);
  assert(stream.Accept(Frame(11, 1, 1), 100));
  assert(ImuSnapshot_TransportAge(stream.Snapshot(), 100) == 42);
  assert(!stream.Accept(Frame(11, 1, 1), 200));
  assert(stream.Snapshot().received_ms == 100);
  assert(ImuSnapshot_TransportAge(stream.Snapshot(), 500) == 442);
  assert(!stream.Accept(Frame(11, 1, 0), 600));
  Anchor(stream, 2, 700);
  assert(stream.Accept(Frame(11, 2, 2), 700));
  assert(!stream.Accept(Frame(11, 1, 3), 800));
  assert(stream.Snapshot().frame.origin_seq == 2);
  AcImuFrame invalid = Frame(11, 3, 3);
  invalid.flags = 7; invalid.calibration = 1; invalid.yaw_mdeg = 0;
  assert(stream.Accept(invalid, 900));
  assert((stream.Snapshot().frame.flags & AC_IMU_FLAG_YAW_VALID) == 0);
  stream.Invalidate();
  assert(!stream.Snapshot().have);
  assert(!stream.Accept(invalid, 1000)); // Invalidating does not renew a replay.
  Anchor(stream, 3, 1100);
  assert(stream.Accept(Frame(12, 1, 1), 1100));
  assert(!stream.Accept(Frame(11, 4, 4), 1200)); // Retired boot.
  AcImuFrame bad = Frame(12, 1, 2); bad.age_ms = 31;
  assert(!stream.Accept(bad, 1300));

  ImuSnapshot wrapping;
  Anchor(wrapping, 1, UINT32_MAX - 10U, UINT32_MAX - 10U);
  AcImuFrame wrapped_frame = Frame(20, UINT32_MAX, UINT32_MAX);
  wrapped_frame.time_ms = UINT32_MAX - 20U;
  assert(wrapping.Accept(wrapped_frame, UINT32_MAX - 10U));
  wrapped_frame.origin_seq = 1; wrapped_frame.seq = 0;
  wrapped_frame.time_ms = UINT32_MAX - 15U;
  assert(wrapping.Accept(wrapped_frame, UINT32_MAX - 5U));
  assert(ImuSnapshot_TransportAge(wrapping.Snapshot(), 4) == 52);
  assert(!wrapping.Accept(Frame(20, UINT32_MAX, 1), 5));
  ImuSnapshotRecord oldest = wrapping.Snapshot();
  oldest.received_ms = 0;
  assert(ImuSnapshot_TransportAge(oldest, UINT32_MAX) == UINT32_MAX);

  ImuSnapshot startup;
  invalid = Frame(0, 1, 1); invalid.flags = 15;
  assert(startup.Accept(invalid, 0));
  Anchor(startup, 1, 10);
  assert(startup.Accept(Frame(30, 1, 2), 10));
  assert(startup.Snapshot().frame.boot_id == 30);
  puts("IMU snapshot sequence, origin, boot, acknowledged clock/queue bounds, invalidation, wrap and age tests passed");
}
