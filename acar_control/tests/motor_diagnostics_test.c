#include "../motor_diagnostics.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static MotorDiagnosticEvent Event(void)
{
  MotorDiagnosticEvent event;
  memset(&event, 0, sizeof(event));
  event.timestamp_ms = 818636;
  event.source = AC_DIAG_SOURCE_SUPERVISOR;
  event.manual_reason = 12;
  event.faults = 2;
  event.bad_feedback = 12;
  event.no_response = 4;
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    event.ref_milli[wheel] = 330000;
    event.duty_milli[wheel] = 1000;
  }
  event.rpm_milli[0] = 328607;
  event.rpm_milli[1] = 339208;
  event.rpm_milli[2] = -5300;
  return event;
}

static void StickyAndExplicitClear(void)
{
  MotorDiagnostics diagnostics;
  MotorDiagnostics_Init(&diagnostics, 123, UINT32_C(0x00fe0000));
  AcDiagnostic record = MotorDiagnostics_Snapshot(&diagnostics);
  assert(AcDiagnostic_Valid(&record) && record.present == 0 && record.event_seq == 0);
  assert(record.boot_id == 123 && record.reset_flags == UINT32_C(0x00fe0000));

  MotorDiagnosticEvent normal;
  memset(&normal, 0, sizeof(normal));
  normal.timestamp_ms = 42;
  normal.manual_reason = 3;
  assert(!MotorDiagnostics_Record(&diagnostics, &normal));
  assert(diagnostics.record.event_seq == 0 && diagnostics.record.present == 0);

  MotorDiagnosticEvent event = Event();
  assert(MotorDiagnostics_Record(&diagnostics, &event));
  record = MotorDiagnostics_Snapshot(&diagnostics);
  assert(record.present == 1 && record.event_seq == 1 && record.event_ms == 818636);
  assert(record.source == AC_DIAG_SOURCE_SUPERVISOR && record.faults == 2);
  assert(record.bad_feedback == 12 && record.no_response == 4);
  assert(record.ref_milli[3] == 330000 && record.rpm_milli[2] == -5300);
  assert(record.duty_milli[3] == 1000);
  AcDiagnostic published = record;
  published.live_drivers = 4;
  published.current_valid = 7;
  published.recovery_ready = 1;
  assert(AcDiagnostic_Valid(&published));
  record = MotorDiagnostics_Snapshot(&diagnostics);
  assert(record.live_drivers == 0 && record.current_valid == 0 && record.recovery_ready == 0);

  event.timestamp_ms++;
  event.source = AC_DIAG_SOURCE_OUTPUT;
  event.faults = 4; event.drivers = 8;
  event.ref_milli[0] = 0; event.rpm_milli[0] = 0; event.duty_milli[0] = 0;
  assert(!MotorDiagnostics_Record(&diagnostics, &event));
  assert(!MotorDiagnostics_Record(&diagnostics, &normal));
  record = MotorDiagnostics_Snapshot(&diagnostics);
  assert(record.event_ms == 818636 && record.event_seq == 1 && record.faults == 2);
  assert(record.drivers == 0 && record.ref_milli[0] == 330000);
  // HELLO, normal STOP, recovery and repeat faults cannot mutate this record.
  assert(!MotorDiagnostics_Identify(&diagnostics, 456));
  assert(record.boot_id == 123 && record.manual_reason == 12);

  MotorDiagnostics_Clear(&diagnostics);
  record = MotorDiagnostics_Snapshot(&diagnostics);
  assert(AcDiagnostic_Valid(&record) && record.present == 0 && record.event_seq == 2);
  assert(record.boot_id == 123 && record.reset_flags == UINT32_C(0x00fe0000));
  assert(record.source == AC_DIAG_SOURCE_NONE && record.event_ms == 0 && record.faults == 0);
  assert(record.live_drivers == 0 && record.current_valid == 0 && record.recovery_ready == 0);
  for (unsigned wheel = 0; wheel < 4; ++wheel) {
    assert(record.ref_milli[wheel] == 0 && record.rpm_milli[wheel] == 0);
    assert(record.duty_milli[wheel] == 0);
  }
  assert(!MotorDiagnostics_Record(&diagnostics, &event));
  MotorDiagnostics_EndEpisode(&diagnostics);
  assert(diagnostics.record.present == 0 && diagnostics.record.event_seq == 2);
  assert(MotorDiagnostics_Record(&diagnostics, &event));
  assert(diagnostics.record.event_seq == 3 && diagnostics.record.source == AC_DIAG_SOURCE_OUTPUT);
  MotorDiagnostics_Clear(&diagnostics);
  MotorDiagnostics_Clear(&diagnostics);
  assert(diagnostics.record.event_seq == 5 && diagnostics.record.present == 0);
}

static void NewEpisodePreservesThenReplaces(void)
{
  MotorDiagnostics diagnostics;
  MotorDiagnostics_Init(&diagnostics, 123, 42);
  MotorDiagnosticEvent first = Event(), second = Event();
  second.timestamp_ms += 1000;
  second.source = AC_DIAG_SOURCE_OUTPUT;
  second.faults = 4; second.drivers = 8;
  assert(MotorDiagnostics_Record(&diagnostics, &first));
  MotorDiagnostics_EndEpisode(&diagnostics);
  AcDiagnostic old = MotorDiagnostics_Snapshot(&diagnostics);
  assert(old.present == 1 && old.event_seq == 1 && old.source == first.source);
  assert(old.event_ms == first.timestamp_ms && old.faults == first.faults);

  MotorDiagnosticEvent normal;
  memset(&normal, 0, sizeof(normal));
  assert(!MotorDiagnostics_Record(&diagnostics, &normal));
  assert(diagnostics.record.present == 1 && diagnostics.record.event_seq == 1);
  assert(MotorDiagnostics_Record(&diagnostics, &second));
  assert(diagnostics.record.event_seq == 2 && diagnostics.record.event_ms == second.timestamp_ms);
  assert(diagnostics.record.source == second.source && diagnostics.record.drivers == 8);
  assert(!MotorDiagnostics_Record(&diagnostics, &first));

  MotorDiagnostics_EndEpisode(&diagnostics);
  assert(diagnostics.record.event_seq == 2 && diagnostics.record.present == 1);
  MotorDiagnostics_Clear(&diagnostics);
  assert(diagnostics.record.event_seq == 3 && diagnostics.record.present == 0);
  assert(MotorDiagnostics_Record(&diagnostics, &first));
  assert(diagnostics.record.event_seq == 4 && diagnostics.record.present == 1);
}

static void IdentifyPreservesEarlyEvent(void)
{
  MotorDiagnostics diagnostics;
  MotorDiagnostics_Init(&diagnostics, 0, UINT32_C(0x00400000));
  MotorDiagnosticEvent event = Event();
  assert(MotorDiagnostics_Record(&diagnostics, &event));
  assert(!MotorDiagnostics_Identify(&diagnostics, 0));
  assert(MotorDiagnostics_Identify(&diagnostics, UINT32_MAX));
  assert(!MotorDiagnostics_Identify(&diagnostics, 1));
  AcDiagnostic snapshot = MotorDiagnostics_Snapshot(&diagnostics);
  assert(snapshot.boot_id == UINT32_MAX && snapshot.event_seq == 1);
  assert(snapshot.present == 1 && snapshot.event_ms == event.timestamp_ms);
  assert(snapshot.reset_flags == UINT32_C(0x00400000));
  assert(snapshot.faults == event.faults && snapshot.no_response == event.no_response);
  assert(snapshot.duty_milli[0] == event.duty_milli[0]);
  char wire[AC_DIAGNOSTIC_FRAME_BYTES];
  size_t length = AcDiagnostic_Format(wire, sizeof(wire), &snapshot);
  AcDiagnostic parsed;
  assert(length > 0 && AcDiagnostic_Parse(wire, length, &parsed));
  assert(parsed.boot_id == UINT32_MAX && parsed.event_seq == 1 && parsed.present == 1);
}

static void InvalidAndSequenceWrap(void)
{
  MotorDiagnostics diagnostics;
  MotorDiagnostics_Init(&diagnostics, 7, 0);
  MotorDiagnosticEvent event = Event();
  event.duty_milli[3] = 1001;
  assert(!MotorDiagnostics_Record(&diagnostics, &event));
  assert(diagnostics.record.event_seq == 0 && diagnostics.record.present == 0);
  event = Event(); event.bad_feedback = 16;
  assert(!MotorDiagnostics_Record(&diagnostics, &event));
  event = Event(); event.source = UINT8_MAX;
  assert(!MotorDiagnostics_Record(&diagnostics, &event));
  event = Event(); event.source = AC_DIAG_SOURCE_NONE;
  assert(MotorDiagnostics_Record(&diagnostics, &event));
  assert(diagnostics.record.source == AC_DIAG_SOURCE_SUPERVISOR);
  diagnostics.record.event_seq = UINT32_MAX;
  MotorDiagnostics_Clear(&diagnostics);
  assert(diagnostics.record.event_seq == 0 && diagnostics.record.present == 0);
  assert(!MotorDiagnostics_Record(&diagnostics, &event));
  MotorDiagnostics_EndEpisode(&diagnostics);
  assert(MotorDiagnostics_Record(&diagnostics, &event));
  assert(diagnostics.record.event_seq == 1);

  assert(!MotorDiagnostics_Record(NULL, &event));
  assert(!MotorDiagnostics_Record(&diagnostics, NULL));
  assert(!MotorDiagnostics_Identify(NULL, 1));
  MotorDiagnostics_Init(NULL, 0, 0);
  MotorDiagnostics_Clear(NULL);
  MotorDiagnostics_EndEpisode(NULL);
  AcDiagnostic empty = MotorDiagnostics_Snapshot(NULL);
  assert(AcDiagnostic_Valid(&empty) && empty.present == 0);
}

int main(void)
{
  StickyAndExplicitClear();
  IdentifyPreservesEarlyEvent();
  NewEpisodePreservesThenReplaces();
  InvalidAndSequenceWrap();
  puts("Motor diagnostics passed: first cause per episode, preserved recovery history, next episode replacement, explicit clear, late identity and sequence wrap.");
  return 0;
}
