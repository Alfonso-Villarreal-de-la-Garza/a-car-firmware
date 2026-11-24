#include "../BtAllocationRecovery.h"
#include <assert.h>
#include <stdio.h>

using AcarBluetooth::AllocationRecovery;
using AcarBluetooth::DiscoveryConditions;
static DiscoveryConditions idle = {true, false, 0, 0};

int main() {
  AllocationRecovery recovery;
  assert(!recovery.Due(100000, idle));
  recovery.Observe(0, 255, 0);
  assert(!recovery.Waiting());
  recovery.Observe(1, 86, 100);
  assert(!recovery.Due(5099, idle));
  assert(recovery.Due(5100, idle));
  // Synthetic fragmentation case: these heap sizes are test inputs, not
  // measurements from the board. No real allocation is attempted.
  assert(!recovery.Check(5100, idle, 3732, 20296, 3000));
  assert(recovery.MemoryWaits() == 1 && recovery.Resumes() == 0);
  assert(!recovery.Due(10099, idle));
  assert(recovery.Check(10100, idle, 3732, 30000, 12000));
  assert(recovery.Checks() == 2 && recovery.Resumes() == 1);
  assert(!recovery.Due(100000, idle));
  recovery.Observe(1, 86, 100000); // Duplicate cannot renew or re-arm recovery.
  assert(!recovery.Waiting());

  // A new failure is held while ANY HID attempt or ready device exists.
  recovery.Observe(2, 86, 110000);
  const DiscoveryConditions blocked[] = {
    {false, false, 0, 0}, {true, true, 0, 0},
    {true, false, 1, 0}, {true, false, 0, 1}, {true, false, 1, 1},
  };
  for (const DiscoveryConditions &conditions : blocked) {
    assert(!recovery.Due(140000, conditions));
    assert(!recovery.Check(140000, conditions, 3732, 30000, 12000));
  }
  assert(recovery.Checks() == 2);
  assert(recovery.Check(140000, idle, 3732, 30000, 12000));

  // Busy/authentication/radio errors are not allocation failures and must not
  // trigger this policy or cancel another connection process.
  const uint8_t other_results[] = {0, 5, 6, 7, 8, 12, 18, 62, 255};
  uint32_t sequence = 3;
  for (uint8_t result : other_results) {
    recovery.Observe(sequence++, result, 200000);
    assert(!recovery.Check(300000, idle, 3732, 30000, 12000));
  }

  recovery.Observe(sequence++, 86, 400000);
  recovery.Cancel();
  recovery.Observe(sequence - 1, 86, 400001);
  assert(!recovery.Waiting());
  assert(!recovery.Check(500000, idle, 3732, 30000, 12000));

  // Invalid and insufficient budgets are rate-limited too.
  recovery.Observe(sequence++, 86, 600000);
  assert(!recovery.Check(605000, idle, 0, 30000, 12000));
  assert(!recovery.Check(610000, idle, UINT32_MAX, 30000, 12000));
  assert(!recovery.Check(615000, idle, 3732, 16000, 12000));
  assert(!recovery.Check(620000, idle, 3732, 30000, 31000));
  assert(!recovery.Check(625000, idle, 3732, 30000, 5779));
  assert(recovery.Check(630000, idle, 3732, 16384, 5780));

  AllocationRecovery wrapping;
  wrapping.Observe(UINT32_MAX, 86, UINT32_MAX - 2000);
  assert(!wrapping.Due(2998, idle));
  assert(wrapping.Check(2999, idle, 3732, 30000, 12000));
  wrapping.Observe(0, 86, 4000); // Both counter and time rollover are supported.
  assert(wrapping.Check(9000, idle, 3732, 30000, 12000));
  puts("Bluetooth allocation recovery checks passed");
  return 0;
}
