#include "../pcb_diagnostic_guard.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
  SpeedControllerConfig configs[4] = {0};
  const float ordinary_targets[4] = {100.0f, -100.0f, 50.0f, 25.0f};
  configs[0].kp = 0.003f;
  configs[0].output_limit = 0.5f;
  assert(PcbDiagnostic_TargetsAllowed(configs, ordinary_targets));
  assert(!PcbDiagnostic_StopDue(configs, 0U, 100000U));

  /* Every PCB wheel may be the sole selected diagnostic wheel. */
  for (unsigned selected = 0; selected < 4U; ++selected)
  {
    SpeedControllerConfig diagnostic[4] = {0};
    float targets[4] = {0};
    diagnostic[selected] = (SpeedControllerConfig){
      .feedforward_gain = 1.0f, .output_limit = 1.0f
    };
    targets[selected] = 60.0f;
    assert(PcbDiagnostic_ConfigAllowed(&diagnostic[selected]));
    assert(PcbDiagnostic_TargetsAllowed(diagnostic, targets));
    assert(!PcbDiagnostic_StopDue(diagnostic, 100U, 3099U));
    assert(PcbDiagnostic_StopDue(diagnostic, 100U, 3100U));

    /* Zeroing and resuming the same wheel cannot reset the ARM deadline. */
    targets[selected] = 0.0f;
    assert(PcbDiagnostic_TargetsAllowed(diagnostic, targets));
    targets[(selected + 1U) % 4U] = 60.0f;
    assert(!PcbDiagnostic_TargetsAllowed(diagnostic, targets));
    targets[(selected + 1U) % 4U] = 0.0f;
    targets[selected] = 60.0f;
    assert(PcbDiagnostic_TargetsAllowed(diagnostic, targets));
    assert(PcbDiagnostic_StopDue(diagnostic, 100U, 3100U));

    targets[(selected + 1U) % 4U] = 1.0f;
    assert(!PcbDiagnostic_TargetsAllowed(diagnostic, targets));
    targets[(selected + 1U) % 4U] = 0.0f;
    targets[selected] = -60.0f;
    assert(!PcbDiagnostic_TargetsAllowed(diagnostic, targets));
    targets[selected] = NAN;
    assert(!PcbDiagnostic_TargetsAllowed(diagnostic, targets));

    uint32_t armed = UINT32_MAX - 999U;
    assert(!PcbDiagnostic_StopDue(diagnostic, armed, 1999U));
    assert(PcbDiagnostic_StopDue(diagnostic, armed, 2000U));
  }

  SpeedControllerConfig high = {.feedforward_gain = 1.0f, .output_limit = 1.0f};
  high.static_feedforward=.14f;assert(!PcbDiagnostic_ConfigAllowed(&high));high.static_feedforward=0;
  high.kp = 0.001f;
  assert(!PcbDiagnostic_ConfigAllowed(&high));
  high.kp = 0.0f;
  high.ki = 0.001f;
  assert(!PcbDiagnostic_ConfigAllowed(&high));
  high.ki = 0.0f;
  high.kd = 0.001f;
  assert(!PcbDiagnostic_ConfigAllowed(&high));
  high.kd = 0.0f;
  high.feedforward_gain = 0.0f;
  assert(!PcbDiagnostic_ConfigAllowed(&high));
  high.feedforward_gain = NAN;
  assert(!PcbDiagnostic_ConfigAllowed(&high));
  high.feedforward_gain = 1.0f;
  high.output_limit = 1.01f;
  assert(!PcbDiagnostic_ConfigAllowed(&high));

  /* Xbox high mode is capped at 80%; its live owner retains the exemption. */
  configs[0] = (SpeedControllerConfig){.feedforward_gain = 1.0f, .output_limit = 0.8f};
  configs[2] = configs[0];
  const float zero_targets[4] = {0};
  assert(!PcbDiagnostic_TargetsAllowed(configs, zero_targets));
  assert(PcbDiagnostic_StopDue(configs, 100U, 101U));
  assert(PcbDiagnostic_StopDueForOwner(configs, 100U, 101U, false, true, false));
  assert(PcbDiagnostic_StopDueForOwner(configs, 100U, 101U, true, false, false));
  assert(PcbDiagnostic_StopDueForOwner(configs, 100U, 101U, true, true, true));
  assert(!PcbDiagnostic_StopDueForOwner(configs, 100U, 101U, true, true, false));
  puts("PCB single-wheel diagnostic guard checks passed");
  return 0;
}
