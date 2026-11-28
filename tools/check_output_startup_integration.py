"""Compile real output application paths with the PCB fake HAL; never access hardware."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import time


ROOT = Path(__file__).resolve().parents[1]


def extract_function(source, name):
    """Return one definition, retaining the production body verbatim."""
    pattern = rf"(?m)^static\s+(?:bool|void)\s+{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{"
    matches = list(re.finditer(pattern, source))
    if len(matches) != 1:
        raise ValueError(f"Expected exactly one definition of {name}.")
    match = matches[0]
    index = match.end() - 1
    depth = 0
    state = "code"
    while index < len(source):
        char = source[index]
        following = source[index:index + 2]
        if state == "line":
            if char == "\n":
                state = "code"
        elif state == "block":
            if following == "*/":
                state = "code"
                index += 1
        elif state in ("string", "char"):
            if char == "\\":
                index += 1
            elif char == ('"' if state == "string" else "'"):
                state = "code"
        elif following in ("//", "/*"):
            state = "line" if following == "//" else "block"
            index += 1
        elif char in ('"', "'"):
            state = "string" if char == '"' else "char"
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[match.start():index + 1]
        index += 1
    raise ValueError(f"Unbalanced definition of {name}.")


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "motor_supervisor.h"
#include "motor_diagnostics.h"
#include "driver_startup_guard.h"

/* Retain the complete existing PCB regression, while interposing only spies
 * around its fake GPIO/PWM functions. The actual backend is linked below. */
#define HAL_GPIO_WritePin FixtureGpioWritePin
#define FakeTimSetCompare FixtureTimSetCompare
#define main pcb_regression_main
#include "@FIXTURE@"
#undef main
#undef FakeTimSetCompare
#undef HAL_GPIO_WritePin

_Static_assert(DRIVER_STARTUP_SETTLE_MS == 2U, "Review the bounded startup window");
static bool spy_enabled;
static uint32_t actual_wake_tick;
static unsigned nonzero_writes;
static MotorSupervisor supervisor;
static bool hardware_awake;
static unsigned diagnostic_finishes, output_errors, generic_stops;
static uint32_t recorded_faults;
static uint8_t recorded_driver_mask;

static uint8_t RawFaultMask(void)
{
  return ((GPIOD->input & GPIO_PIN_7) ? 0U : 1U) |
         ((GPIOD->input & GPIO_PIN_3) ? 0U : 2U) |
         ((GPIOE->input & GPIO_PIN_4) ? 0U : 4U) |
         ((GPIOE->input & GPIO_PIN_5) ? 0U : 8U);
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, uint32_t level)
{
  if (port == GPIOE && (pins & GPIO_PIN_0) && level == GPIO_PIN_SET) {
    actual_wake_tick = fake_tick;
  }
  FixtureGpioWritePin(port, pins, level);
}

void FakeTimSetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value)
{
  if (spy_enabled && value != 0U) {
    /* Check at every write, rather than only the final CCR after Sleep. */
    assert((uint32_t)(fake_tick - actual_wake_tick) >= 2U);
    assert(RawFaultMask() == 0U);
    ++nonzero_writes;
  }
  FixtureTimSetCompare(timer, channel, value);
}

static MotorDiagnosticEvent DiagnosticContext(uint8_t source, uint32_t now)
{
  MotorDiagnosticEvent event = {.source = source, .timestamp_ms = now};
  return event;
}
static void FinishDiagnostic(MotorDiagnosticEvent *event)
{
  (void)event;
  ++diagnostic_finishes;
  recorded_faults = supervisor.faults;
  recorded_driver_mask = supervisor.driver_fault_mask;
}
static void RecordDiagnostic(uint8_t source)
{
  (void)source;
  ++output_errors;
}

@PRESERVE_FUNCTION@

static void Stop(void)
{
  /* Only unrelated I/O-error paths use this stub. Driver-fault cases below
   * must use the actual supervisor latch, never this generic reset. */
  ++generic_stops;
  MotorOutput_Sleep();
  hardware_awake = false;
  StopSupervisorPreservingFault();
}

@FAULT_FUNCTION@

@APPLY_FUNCTION@

static void ResetCase(void)
{
  MotorOutput_Sleep();
  ClearFaultPins();
  fake_tick = 100U;
  wake_fault_mask = 0U;
  wake_calls = 0U;
  nonzero_writes = diagnostic_finishes = output_errors = generic_stops = 0U;
  recorded_faults = recorded_driver_mask = 0U;
  hardware_awake = false;
  MotorSupervisor_Init(&supervisor);
  supervisor.enabled = true;
  supervisor.status = MOTOR_WAKING;
  /* The ARM clock is deliberately old: only physical nSLEEP may start the
   * settling interval, not an existing supervisor deadline. */
  supervisor.armed_ms = 0U;
  for (unsigned wheel = 0; wheel < 4U; ++wheel) {
    supervisor.phase[wheel] = true;
    supervisor.targets[wheel] = MOTOR_MAX_TARGET_RPM;
    supervisor.duty[wheel] = 1.0f;
  }
  spy_enabled = true;
  AssertSleeping();
}
static void AssertDriverLatch(uint8_t expected_mask)
{
  assert(!supervisor.enabled && !hardware_awake);
  assert(supervisor.status == MOTOR_FAULT);
  assert(supervisor.faults == MOTOR_FAULT_DRIVER);
  assert(supervisor.driver_fault_mask == expected_mask);
  assert(recorded_faults == MOTOR_FAULT_DRIVER);
  assert(recorded_driver_mask == expected_mask && diagnostic_finishes != 0U);
  assert(output_errors == 0U && generic_stops == 0U);
  AssertSleeping();
}
static void TransientWakePulse(void)
{
  ResetCase();
  wake_fault_mask = 3U;
  ApplyOutputs();
  assert(wake_calls == 1U && hardware_awake && supervisor.enabled);
  assert(RawFaultMask() == 3U && supervisor.faults == 0U);
  AssertZeroCompares();
  for (unsigned repeated = 0; repeated < 8U; ++repeated) {
    ApplyOutputs();
    assert(!CheckOutputDriverFaults());
    assert(wake_calls == 1U && nonzero_writes == 0U);
  }
  fake_tick = 101U;
  ApplyOutputs();
  AssertZeroCompares();
  assert(!CheckOutputDriverFaults() && supervisor.faults == 0U);
  ClearFaultPins();
  fake_tick = 102U;
  ApplyOutputs();
  assert(wake_calls == 1U && nonzero_writes == 4U);
  assert(fake_tim1.CCR1 == 3200U && fake_tim1.CCR4 == 3200U);
  assert(supervisor.faults == 0U && output_errors == 0U);
  puts("PASS transient-wake-pulse-and-fixed-deadline");
}
static void PersistentFaultAtDeadline(void)
{
  ResetCase();
  wake_fault_mask = 3U;
  ApplyOutputs();
  fake_tick = 101U;
  assert(!CheckOutputDriverFaults());
  ApplyOutputs();
  fake_tick = 102U;
  /* Exercise the actual foreground path before any simulated SysTick. */
  ApplyOutputs();
  assert(wake_calls == 1U && nonzero_writes == 0U);
  AssertDriverLatch(3U);
  puts("PASS persistent-fault-at-deadline-before-pwm");
}
static void ActiveFault(bool foreground)
{
  ResetCase();
  ApplyOutputs();
  fake_tick = 102U;
  ApplyOutputs();
  assert(nonzero_writes == 4U);
  GPIOD->input &= (uint16_t)~GPIO_PIN_7;
  /* No additional time is allowed for an active fault. */
  if (foreground) { ApplyOutputs(); }
  else { assert(CheckOutputDriverFaults()); }
  assert(nonzero_writes == 4U);
  AssertDriverLatch(1U);
  puts(foreground ? "PASS active-fault-foreground-immediate" :
                    "PASS active-fault-fast-path-immediate");
}
static void CancelAndRewake(void)
{
  ResetCase();
  wake_fault_mask = 3U;
  ApplyOutputs();
  supervisor.enabled = false;
  ApplyOutputs();
  AssertSleeping();
  assert(!hardware_awake && nonzero_writes == 0U);
  ClearFaultPins();
  wake_fault_mask = 0U;
  fake_tick = 200U;
  supervisor.enabled = true;
  ApplyOutputs();
  assert(wake_calls == 2U);
  AssertZeroCompares();
  fake_tick = 201U;
  ApplyOutputs();
  AssertZeroCompares();
  fake_tick = 202U;
  ApplyOutputs();
  assert(nonzero_writes == 4U && supervisor.faults == 0U);
  puts("PASS cancel-pending-and-new-physical-wake");
}
static void FaultBeforeWake(void)
{
  ResetCase();
  GPIOD->input &= (uint16_t)~GPIO_PIN_7;
  ApplyOutputs();
  assert(wake_calls == 0U && nonzero_writes == 0U);
  AssertDriverLatch(1U);
  puts("PASS preexisting-fault-blocks-wake");
}
static void TickWrap(void)
{
  ResetCase();
  fake_tick = UINT32_MAX;
  wake_fault_mask = 3U;
  ApplyOutputs();
  fake_tick = 0U;
  ApplyOutputs();
  AssertZeroCompares();
  ClearFaultPins();
  fake_tick = 1U;
  ApplyOutputs();
  assert(wake_calls == 1U && nonzero_writes == 4U);
  puts("PASS tick-wrap-bounded-settling");
}
static void DisabledNeverWakes(void)
{
  ResetCase();
  supervisor.enabled = false;
  wake_fault_mask = 3U;
  ApplyOutputs();
  assert(wake_calls == 0U && nonzero_writes == 0U);
  AssertSleeping();
  puts("PASS disabled-output-never-wakes");
}
static void StopRetainsLatchedFault(void)
{
  ResetCase();
  wake_fault_mask = 3U;
  ApplyOutputs();
  fake_tick = 102U;
  ApplyOutputs();
  AssertDriverLatch(3U);
  StopSupervisorPreservingFault();
  AssertDriverLatch(3U);
  ResetCase();
  StopSupervisorPreservingFault();
  ApplyOutputs();
  assert(!supervisor.enabled && supervisor.status == MOTOR_DISARMED);
  assert(supervisor.faults == 0U && supervisor.driver_fault_mask == 0U);
  for (unsigned wheel = 0; wheel < 4U; ++wheel) {
    assert(supervisor.targets[wheel] == 0.0f && supervisor.duty[wheel] == 0.0f);
  }
  AssertSleeping();
  puts("PASS stop-retains-fault-and-normal-stop-disarms");
}
int main(void)
{
  spy_enabled = false;
  assert(pcb_regression_main() == 0);
  TransientWakePulse();
  PersistentFaultAtDeadline();
  ActiveFault(false);
  ActiveFault(true);
  CancelAndRewake();
  FaultBeforeWake();
  TickWrap();
  DisabledNeverWakes();
  StopRetainsLatchedFault();
  MotorOutput_Sleep();
  puts("Output startup integration: 9 safety cases passed");
  return 0;
}
'''


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default=str(ROOT / "build/host-toolchain/zig-x86_64-windows-0.17.1/zig.exe"))
    parser.add_argument("--output-dir", type=Path, default=ROOT / "build/output-startup-integration")
    args = parser.parse_args()
    compiler = Path(shutil.which(args.compiler) or args.compiler).resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    receipt_path = output / "results.json"
    receipt = {"checks_passed": False, "status": "preparing", "hardware_access": False,
               "compiler": str(compiler), "safety_cases": 9, "steps": []}

    def save():
        receipt_path.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")

    save()
    try:
        if not compiler.is_file():
            raise ValueError("Native C compiler not found.")
        paths = [ROOT / name for name in (
            "acar_control/main.c", "acar_control/tests/motor_output_pcb_test.c",
            "acar_control/tests/fake_hal/stm32h7xx_hal.h", "acar_control/motor_output_stm32.c",
            "acar_control/motor_output_stm32.h", "acar_control/driver_startup_guard.c",
            "acar_control/driver_startup_guard.h", "acar_control/motor_supervisor.c",
            "acar_control/motor_supervisor.h", "acar_control/motor_diagnostics.h",
            "acar_control/speed_controller.c", "acar_control/speed_controller.h",
            "tools/check_output_startup_integration.py")]
        before = {path.relative_to(ROOT).as_posix(): sha256(path) for path in paths}
        source = (ROOT / "acar_control/main.c").read_text(encoding="utf-8")
        functions = {name: extract_function(source, name) for name in (
            "CheckOutputDriverFaults", "ApplyOutputs", "StopSupervisorPreservingFault")}
        receipt["source_sha256"] = before
        receipt["extracted_function_sha256"] = {
            name: hashlib.sha256(body.encode("utf-8")).hexdigest() for name, body in functions.items()}
        harness = HARNESS.replace("@FIXTURE@", (ROOT / "acar_control/tests/motor_output_pcb_test.c").as_posix())
        harness = harness.replace("@FAULT_FUNCTION@", functions["CheckOutputDriverFaults"])
        harness = harness.replace("@APPLY_FUNCTION@", functions["ApplyOutputs"])
        harness = harness.replace("@PRESERVE_FUNCTION@", functions["StopSupervisorPreservingFault"])
        harness_path = output / "output_startup_integration.c"
        harness_path.write_text(harness, encoding="utf-8")
        executable = output / ("output_startup_integration.exe" if os.name == "nt" else "output_startup_integration")
        command = [str(compiler)]
        environment = os.environ.copy()
        if compiler.stem.lower() == "zig":
            command.append("cc")
            if os.name == "nt":
                command.extend(["-target", "x86_64-windows-gnu"])
            environment.setdefault("ZIG_GLOBAL_CACHE_DIR", str(output / "cache-global"))
            environment.setdefault("ZIG_LOCAL_CACHE_DIR", str(output / "cache-local"))
        command.extend(["-std=c11", "-Wall", "-Wextra", "-Werror", "-Iacar_control",
                        "-Iacar_control/tests/fake_hal", str(harness_path),
                        "acar_control/motor_output_stm32.c", "acar_control/driver_startup_guard.c",
                        "acar_control/motor_supervisor.c", "acar_control/speed_controller.c",
                        "-lm", "-o", str(executable)])
        for label, cmd in (("compile", command), ("run", [str(executable)])):
            started = time.monotonic()
            result = subprocess.run(cmd, cwd=ROOT, env=environment, capture_output=True,
                                    text=True, encoding="utf-8", errors="replace")
            log = output / f"{label}.log"
            log.write_text(result.stdout + result.stderr, encoding="utf-8")
            receipt["steps"].append({"name": label, "passed": result.returncode == 0,
                                     "returncode": result.returncode, "seconds": round(time.monotonic() - started, 3),
                                     "command": cmd, "log": log.name})
            save()
            if result.returncode:
                print(result.stdout + result.stderr, end="")
                raise ValueError(f"Integration {label} failed.")
            print(result.stdout, end="")
        changed = [name for name, expected in before.items() if sha256(ROOT / name) != expected]
        receipt["changed_during_run"] = changed
        if changed:
            raise ValueError("Production sources changed during integration test.")
        receipt.update(status="passed", checks_passed=True)
    except (ValueError, OSError) as error:
        receipt.update(status="failed", error=str(error))
    save()
    print(json.dumps({key: receipt.get(key) for key in ("status", "checks_passed", "hardware_access", "safety_cases", "error")}))
    return 0 if receipt["checks_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
