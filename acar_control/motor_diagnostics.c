#include "motor_diagnostics.h"

#include <string.h>

void MotorDiagnostics_Init(MotorDiagnostics *diagnostics, uint32_t boot_id,
                            uint32_t reset_flags)
{
  if (diagnostics == NULL) { return; }
  memset(diagnostics, 0, sizeof(*diagnostics));
  diagnostics->record.boot_id = boot_id;
  diagnostics->record.reset_flags = reset_flags;
}

bool MotorDiagnostics_Identify(MotorDiagnostics *diagnostics, uint32_t boot_id)
{
  if (diagnostics == NULL || boot_id == 0U || diagnostics->record.boot_id != 0U) {
    return false;
  }
  diagnostics->record.boot_id = boot_id;
  return true;
}

bool MotorDiagnostics_Record(MotorDiagnostics *diagnostics,
                              const MotorDiagnosticEvent *event)
{
  if (diagnostics == NULL || event == NULL || diagnostics->episode_captured) {
    return false;
  }
  uint8_t source = event->source;
  if (source == AC_DIAG_SOURCE_NONE) {
    if (event->faults == 0U) { return false; }
    source = AC_DIAG_SOURCE_SUPERVISOR;
  }
  AcDiagnostic record = diagnostics->record;
  ++record.event_seq;
  record.present = 1;
  record.event_ms = event->timestamp_ms;
  record.source = source;
  record.manual_reason = event->manual_reason;
  record.faults = event->faults;
  record.drivers = event->drivers;
  record.bad_feedback = event->bad_feedback;
  record.no_response = event->no_response;
  for (unsigned wheel = 0; wheel < AC_DIAGNOSTIC_WHEELS; ++wheel) {
    record.ref_milli[wheel] = event->ref_milli[wheel];
    record.rpm_milli[wheel] = event->rpm_milli[wheel];
    record.duty_milli[wheel] = event->duty_milli[wheel];
  }
  if (!AcDiagnostic_Valid(&record)) { return false; }
  diagnostics->record = record;
  diagnostics->episode_captured = true;
  return true;
}

void MotorDiagnostics_EndEpisode(MotorDiagnostics *diagnostics)
{
  if (diagnostics != NULL) { diagnostics->episode_captured = false; }
}

void MotorDiagnostics_Clear(MotorDiagnostics *diagnostics)
{
  if (diagnostics == NULL) { return; }
  uint32_t boot_id = diagnostics->record.boot_id;
  uint32_t reset_flags = diagnostics->record.reset_flags;
  uint32_t sequence = diagnostics->record.event_seq + 1U;
  memset(&diagnostics->record, 0, sizeof(diagnostics->record));
  diagnostics->record.boot_id = boot_id;
  diagnostics->record.reset_flags = reset_flags;
  diagnostics->record.event_seq = sequence;
}

AcDiagnostic MotorDiagnostics_Snapshot(const MotorDiagnostics *diagnostics)
{
  AcDiagnostic record;
  memset(&record, 0, sizeof(record));
  if (diagnostics != NULL) { record = diagnostics->record; }
  return record;
}
