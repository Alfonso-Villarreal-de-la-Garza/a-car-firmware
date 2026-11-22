#include "../TelemetrySnapshot.h"
#include <assert.h>
#include <stdio.h>

static AcTelemetryWheel Wheel(uint32_t sequence, uint8_t index) {
  AcTelemetryWheel value = {};
  value.seq = sequence;
  value.time = sequence * 200U;
  value.wheel = index;
  value.cpr_milli = 1132100;
  value.sign = 1;
  value.valid = 15;
  return value;
}

int main() {
  TelemetrySnapshotAssembler assembler;
  assert(!assembler.Accept(Wheel(1, 2), 50));
  assert(!assembler.Accept(Wheel(1, 0), 100));
  assert(!assembler.Accept(Wheel(1, 0), 150));
  AcTelemetryWheel inconsistent = Wheel(1, 1);
  inconsistent.faults = 1;
  assert(!assembler.Accept(inconsistent, 160));
  assert(!assembler.Accept(Wheel(1, 1), 170));
  assert(assembler.Accept(Wheel(1, 3), 200));
  assert(assembler.StartedMs() == 50);
  assert(assembler.Wheels()[2].wheel == 2);
  assert(!assembler.Accept(Wheel(1, 3), 210));
  assert(!assembler.Accept(Wheel(0, 0), 220));
  assert(!assembler.Accept(Wheel(2, 0), 250));
  assert(!assembler.Accept(Wheel(3, 1), 300));
  assert(!assembler.Accept(Wheel(2, 1), 350));
  assert(!assembler.Accept(Wheel(3, 0), 400));
  assert(!assembler.Accept(Wheel(3, 2), 450));
  assert(assembler.Accept(Wheel(3, 3), 500));
  assembler.Reset();
  assert(!assembler.Accept(Wheel(UINT32_MAX, 0), 10));
  assert(!assembler.Accept(Wheel(0, 0), 20));
  assert(!assembler.Accept(Wheel(0, 1), 30));
  assert(!assembler.Accept(Wheel(0, 2), 40));
  assert(assembler.Accept(Wheel(0, 3), 50));
  assembler.Reset();
  assert(!assembler.Accept(Wheel(0, 3), 100));
  assert(!assembler.Accept(Wheel(0, 0), 110));
  assert(!assembler.Accept(Wheel(0, 1), 120));
  assert(assembler.Accept(Wheel(0, 2), 130));
  puts("Telemetry snapshot tests passed");
}
