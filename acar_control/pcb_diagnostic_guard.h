#ifndef PCB_DIAGNOSTIC_GUARD_H
#define PCB_DIAGNOSTIC_GUARD_H

#include "speed_controller.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PCB_DIAGNOSTIC_WHEELS 4U
#define PCB_DIAGNOSTIC_MAX_MS 3000U

/* Additional PCB restrictions; normal controller validation still applies. */
static inline bool PcbDiagnostic_ConfigAllowed(const SpeedControllerConfig *config)
{
  return config != NULL && isfinite(config->output_limit) &&
         config->output_limit >= 0.0f && config->output_limit <= 1.0f &&
         (config->output_limit <= 0.5f ||
          (config->kp == 0.0f && config->ki == 0.0f && config->kd == 0.0f &&
           config->static_feedforward == 0.0f &&
           isfinite(config->feedforward_gain) && config->feedforward_gain > 0.0f));
}

/* A retained high-duty configuration reserves exactly one diagnostic wheel.
 * The armed supervisor copy is immutable, so SET zero cannot change this lock. */
static inline bool PcbDiagnostic_FindWheel(const SpeedControllerConfig configs[4],
                                           unsigned *selected)
{
  if (configs == NULL || selected == NULL) { return false; }
  unsigned wheel = PCB_DIAGNOSTIC_WHEELS;
  for (unsigned index = 0; index < PCB_DIAGNOSTIC_WHEELS; ++index)
  {
    if (!PcbDiagnostic_ConfigAllowed(&configs[index])) { return false; }
    if (configs[index].output_limit > 0.5f)
    {
      if (wheel != PCB_DIAGNOSTIC_WHEELS) { return false; }
      wheel = index;
    }
  }
  *selected = wheel;
  return true;
}

static inline bool PcbDiagnostic_TargetsAllowed(const SpeedControllerConfig configs[4],
                                                const float targets[4])
{
  unsigned selected;
  if (targets == NULL || !PcbDiagnostic_FindWheel(configs, &selected)) { return false; }
  if (selected == PCB_DIAGNOSTIC_WHEELS) { return true; }
  for (unsigned wheel = 0; wheel < PCB_DIAGNOSTIC_WHEELS; ++wheel)
  {
    if (!isfinite(targets[wheel]) ||
        (wheel != selected && targets[wheel] != 0.0f) ||
        (wheel == selected && (targets[wheel] < 0.0f || targets[wheel] > 330.0f)))
    {
      return false;
    }
  }
  return true;
}

/* Unsigned subtraction keeps the deadline anchored to ARM across tick wrap. */
static inline bool PcbDiagnostic_StopDue(const SpeedControllerConfig configs[4],
                                         uint32_t armed_ms, uint32_t now_ms)
{
  unsigned selected;
  if (!PcbDiagnostic_FindWheel(configs, &selected)) { return true; }
  return selected < PCB_DIAGNOSTIC_WHEELS &&
         now_ms - armed_ms >= PCB_DIAGNOSTIC_MAX_MS;
}

/* The USB diagnostic envelope is separate from live Xbox control. Full manual
 * operation still requires its authorization, BLE/UART leases and supervisor. */
static inline bool PcbDiagnostic_StopDueForOwner(const SpeedControllerConfig configs[4],
                                                 uint32_t armed_ms, uint32_t now_ms,
                                                 bool manual_authorized,
                                                 bool manual_full_power, bool usb_owner)
{
  if (manual_authorized && manual_full_power && !usb_owner) { return false; }
  return PcbDiagnostic_StopDue(configs, armed_ms, now_ms);
}

#endif
