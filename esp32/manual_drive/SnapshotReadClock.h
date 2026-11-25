#ifndef ACAR_SNAPSHOT_READ_CLOCK_H
#define ACAR_SNAPSHOT_READ_CLOCK_H

#include <stdint.h>

namespace AcarSnapshotReadClock {
// The producer can update a timestamp while the reader waits for its lock.
// Copy the protected state first, then sample time: reversing this order can
// make fresh timestamps appear UINT32_MAX milliseconds old by subtraction.
// The callbacks keep the same ordering testable without an RTOS or hardware.
template <class Snapshot, class CopyProtected, class ReadClock>
uint32_t CopyThenSample(Snapshot &snapshot, CopyProtected copy_protected,
                       ReadClock read_clock) {
  copy_protected(snapshot);
  return (uint32_t)read_clock();
}
}

#endif
