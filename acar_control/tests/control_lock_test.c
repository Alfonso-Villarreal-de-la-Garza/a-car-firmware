#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "../control_lock.h"

static uint32_t basepri, primask;
static unsigned basepri_writes, primask_writes, barrier_count;
static char operations[32];
static unsigned operation_count;

static void Operation(char operation)
{
  assert(operation_count + 1U < sizeof(operations));
  operations[operation_count++] = operation;
  operations[operation_count] = '\0';
}

uint32_t __get_BASEPRI(void) { return basepri; }
uint32_t __get_PRIMASK(void) { return primask; }
void __set_BASEPRI_MAX(uint32_t value)
{
  Operation('M');
  ++basepri_writes;
  if (value != 0U && (basepri == 0U || value < basepri)) { basepri = value; }
}
void __set_BASEPRI(uint32_t value)
{ Operation('R'); ++basepri_writes; basepri = value; }
void __disable_irq(void) { Operation('D'); ++primask_writes; primask = 1U; }
void __set_PRIMASK(uint32_t value) { Operation('P'); ++primask_writes; primask = value; }
void __DSB(void) { Operation('B'); ++barrier_count; }
void __ISB(void) { Operation('I'); ++barrier_count; }

static uint32_t Encoded(unsigned priority)
{ return (uint32_t)priority << (8U - __NVIC_PRIO_BITS); }

static bool IrqRunnable(unsigned priority)
{ return primask == 0U && (basepri == 0U || Encoded(priority) < basepri); }

static void Reset(uint32_t initial_basepri, uint32_t initial_primask)
{
  basepri = initial_basepri; primask = initial_primask;
  basepri_writes = primask_writes = barrier_count = operation_count = 0U;
  operations[0] = '\0';
}

static void LockPolicyAndRestoration(void)
{
  Reset(0U, 0U);
  uint32_t token = ControlLock_Enter();
  assert(token == 0U);
  assert(!IrqRunnable(6U) && !IrqRunnable(7U));
#ifdef ACAR_LIDAR_C1
  assert(basepri == Encoded(6U) && primask == 0U);
  assert(IrqRunnable(ACAR_LIDAR_UART_IRQ_PRIORITY));
  assert(strcmp(operations, "MBI") == 0);
#else
  assert(primask == 1U && basepri == 0U);
  assert(!IrqRunnable(ACAR_LIDAR_UART_IRQ_PRIORITY));
  assert(strcmp(operations, "D") == 0);
#endif
  ControlLock_Exit(token);
  assert(basepri == 0U && primask == 0U && IrqRunnable(7U));
#ifdef ACAR_LIDAR_C1
  assert(basepri_writes == 2U && primask_writes == 0U && barrier_count == 4U);
  assert(strcmp(operations, "MBIRBI") == 0);
#else
  assert(primask_writes == 2U && basepri_writes == 0U && barrier_count == 0U);
  assert(strcmp(operations, "DP") == 0);
#endif
}

static void NestedLocksDoNotReenableProtectedInterrupts(void)
{
  Reset(0U, 0U);
  uint32_t outer = ControlLock_Enter();
  uint32_t inner = ControlLock_Enter();
  ControlLock_Exit(inner);
  assert(!IrqRunnable(6U) && !IrqRunnable(7U));
#ifdef ACAR_LIDAR_C1
  assert(inner == Encoded(6U) && IrqRunnable(5U));
#else
  assert(inner == 1U && !IrqRunnable(5U));
#endif
  ControlLock_Exit(outer);
  assert(basepri == 0U && primask == 0U && IrqRunnable(7U));
}

static void ExistingMasksAreNeverWeakenedAndAreRestored(void)
{
  const unsigned priorities[] = {0U, 1U, 4U, 5U, 6U, 7U, 15U};
  for (unsigned mask = 0U; mask <= 1U; ++mask) {
    for (unsigned index = 0U; index < sizeof(priorities) / sizeof(priorities[0]); ++index) {
      uint32_t original = Encoded(priorities[index]);
      Reset(original, mask);
      bool before[16];
      for (unsigned priority = 0U; priority < 16U; ++priority) {
        before[priority] = IrqRunnable(priority);
      }
      uint32_t outer = ControlLock_Enter();
      uint32_t inner = ControlLock_Enter();
      for (unsigned priority = 0U; priority < 16U; ++priority) {
        assert(before[priority] || !IrqRunnable(priority));
      }
#ifdef ACAR_LIDAR_C1
      assert(primask == mask && primask_writes == 0U);
      assert(basepri == (original != 0U && original < Encoded(6U) ? original : Encoded(6U)));
#else
      assert(basepri == original && basepri_writes == 0U && primask == 1U);
#endif
      ControlLock_Exit(inner);
      assert(!IrqRunnable(6U));
      ControlLock_Exit(outer);
      assert(basepri == original && primask == mask);
      for (unsigned priority = 0U; priority < 16U; ++priority) {
        assert(IrqRunnable(priority) == before[priority]);
      }
    }
  }
}

int main(void)
{
  assert(ACAR_LIDAR_UART_IRQ_PRIORITY < ACAR_CONTROL_IRQ_CEILING);
  LockPolicyAndRestoration();
  NestedLocksDoNotReenableProtectedInterrupts();
  ExistingMasksAreNeverWeakenedAndAreRestored();
#ifdef ACAR_LIDAR_C1
  puts("control_lock_test (LiDAR BASEPRI): PASS");
#else
  puts("control_lock_test (normal PRIMASK): PASS");
#endif
  return 0;
}
