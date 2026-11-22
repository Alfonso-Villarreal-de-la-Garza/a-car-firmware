#ifndef MOTOR_DIAGNOSTICS_H
#define MOTOR_DIAGNOSTICS_H

#include "../shared/AcDiagnosticProtocol/src/AcDiagnosticProtocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t timestamp_ms;
  uint8_t source, manual_reason;
  uint32_t faults;
  uint8_t drivers, bad_feedback, no_response;
  int32_t ref_milli[AC_DIAGNOSTIC_WHEELS];
  int32_t rpm_milli[AC_DIAGNOSTIC_WHEELS];
  uint16_t duty_milli[AC_DIAGNOSTIC_WHEELS];
} MotorDiagnosticEvent;

typedef struct {
  AcDiagnostic record;
  bool episode_captured;
} MotorDiagnostics;

/* Lifecycle within one boot:
 * Init -> empty/unlatched; first Record -> event/latched.
 * HELLO, ordinary STOP and repeated faults must not call EndEpisode.
 * Successful explicit controller recovery -> EndEpisode keeps that event.
 * The next abnormal Record replaces it and increments event_seq.
 * Explicit Clear empties history and increments event_seq, keeping the latch.
 * No history operation reports a controller as recovered or authorizes motion. */

/* Caller synchronizes these short operations if used from ISR and foreground.
 * Storage lasts for the current boot only; no flash or retained RAM is used. */
void MotorDiagnostics_Init(MotorDiagnostics *diagnostics, uint32_t boot_id,
                            uint32_t reset_flags);

/* Adopt a nonzero observation-scoped boot tag once, after link identification.
 * An event captured before identification is preserved, including its sequence. */
bool MotorDiagnostics_Identify(MotorDiagnostics *diagnostics, uint32_t boot_id);

/* First abnormal event in an episode wins. NONE+no faults is a normal stop
 * and is ignored. NONE with faults is classified as SUPERVISOR. Capture the
 * supplied command/measurement/output snapshot before clearing control. */
bool MotorDiagnostics_Record(MotorDiagnostics *diagnostics,
                              const MotorDiagnosticEvent *event);

/* Call only after explicit successful controller recovery/reset. Leaves the
 * stored event untouched; the first abnormal event of the next episode may
 * replace it. HELLO, reconnect and an ordinary stop do not end an episode. */
void MotorDiagnostics_EndEpisode(MotorDiagnostics *diagnostics);

/* Clears history only, preserving boot metadata and incrementing its sequence.
 * It neither ends the current fault episode nor changes actuator state. */
void MotorDiagnostics_Clear(MotorDiagnostics *diagnostics);
AcDiagnostic MotorDiagnostics_Snapshot(const MotorDiagnostics *diagnostics);
/* The publisher fills live_drivers/current_valid/recovery_ready on its local
 * snapshot. Those observations are never stored as sticky event history. */

#ifdef __cplusplus
}
#endif

#endif
