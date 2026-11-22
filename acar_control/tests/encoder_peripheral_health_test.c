#include "../encoder_peripheral_health.h"

#include <assert.h>
#include <stdio.h>

static EncoderTimerSnapshot Timer(void)
{
  return (EncoderTimerSnapshot){
    .clock_enabled = true, .cr1 = 1, .smcr = 3, .ccmr1 = 0x8181,
    .ccer = 0x11, .arr = UINT16_MAX, .psc = 0, .cnt = 0
  };
}

static EncoderLowPowerSnapshot LowPower(void)
{
  return (EncoderLowPowerSnapshot){
    .clock_enabled = true, .cr = 1, .cfgr = 0x01000004,
    .cfgr2 = 0, .arr = UINT16_MAX, .cnt = 0
  };
}

static void TimerChecks(void)
{
  EncoderTimerSnapshot timer = Timer();
  uint16_t count = 1234;
  assert(EncoderTimer_ReadHealthy(&timer, &count) && count == 0);
  timer.cr1 |= 0x10;  // DIR changes when reversing, without invalidating feedback.
  timer.ccer |= 0x1100;  // Unused channels do not determine CH1/CH2 health.
  timer.cnt = UINT16_MAX;
  assert(EncoderTimer_ReadHealthy(&timer, &count) && count == UINT16_MAX);

  timer = Timer();
  timer.clock_enabled = false;
  count = 1234;
  assert(!EncoderTimer_ReadHealthy(&timer, &count) && count == 1234);
  timer = Timer(); timer.cr1 = 0;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.smcr = 0;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.smcr |= 0x10000;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.smcr |= 0x4000;  // ECE would select external clock mode 2.
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.ccmr1 ^= 0x3;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.ccmr1 ^= 0x300;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.ccmr1 |= 0x4;  // Input prescaler would change conversion.
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.ccer &= ~0x10U;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.ccer |= 0x2;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.arr = 0;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  timer = Timer(); timer.psc = 1;
  assert(!EncoderTimer_ReadHealthy(&timer, &count));
  assert(!EncoderTimer_ReadHealthy(NULL, &count));
  assert(!EncoderTimer_ReadHealthy(&timer, NULL));
}

static void LowPowerChecks(void)
{
  EncoderLowPowerSnapshot timer = LowPower();
  uint16_t count = 1234;
  // A running LPTIM may read CR=ENABLE after CNTSTRT self-clears.
  assert(EncoderLowPower_ReadHealthy(&timer, &count) && count == 0);
  timer.cr |= 4;
  timer.cnt = 65530;
  assert(EncoderLowPower_ReadHealthy(&timer, &count) && count == 65530);

  timer = LowPower(); timer.clock_enabled = false;
  count = 1234;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count) && count == 1234);
  timer = LowPower(); timer.cr = 0;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count));
  timer = LowPower(); timer.cfgr &= ~0x01000000U;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count));
  timer = LowPower(); timer.cfgr ^= 4;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count));
  timer = LowPower(); timer.cfgr |= 0x200;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count));
  timer = LowPower(); timer.cfgr2 = 1;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count));
  timer = LowPower(); timer.arr = 0;
  assert(!EncoderLowPower_ReadHealthy(&timer, &count));
  assert(!EncoderLowPower_ReadHealthy(NULL, &count));
  assert(!EncoderLowPower_ReadHealthy(&timer, NULL));
}

int main(void)
{
  TimerChecks();
  LowPowerChecks();
  puts("Encoder peripheral health checks passed: healthy zero, reversing DIR, clock loss, disabled and drifted configuration.");
  return 0;
}
