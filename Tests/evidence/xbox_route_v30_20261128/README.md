# Appendix: Xbox checkpoints and first LB attempt — revision 30

After the [successful Menu calibration](../xbox_menu_v30_20261128/README.md), the first onboard X checkpoint was accepted and appeared in the read-only GUI. The team placed the car on the floor before pressing X. A second point was later observed in the GUI and confirmed in subsequent raw route snapshots. The first LB attempt began initial alignment, then stopped on a motor-response fault. **The autonomous return did not pass.**

The `first-x.json` capture spans **2026-11-28 08:52:32.683–08:52:36.781 UTC**. Its 19 complete receiver envelopes share car session `855425231`, receiver session `251032600`, STM32 boot ID `355043606` and navigation frame `3`.

The authoritative W1 event reports request **1918**, accepted = 1, reason = 0 and pose age **8 ms at capture**. The captured position is `(0, 0)` mm and heading is **179.544°**. The same event is repeated in receiver publications; it represents **one checkpoint**, not 19 button presses.

Every full route snapshot in this first-X raw capture reports revision `5`, count `1`, point `[0, 0]` mm, home heading `179544` millidegrees and FNV32 checksum `1417317188`. These values agree with the accepted W1 event. The home heading is the actual orientation saved by the first X; it must not be replaced with an assumed 0°. The intended automatic closure is from the last point to this first point, followed by alignment to **179.544°**.

The coordinating agent subsequently observed the GUI connected to COM10 with one point `(0, 0)` and a rounded return heading of **179.5°**, without changing the route. This UI observation is reported separately from the serial-log validation. The GUI obtains the route from the full STM32 snapshot rather than reconstructing it from repeated W1 events.

All 19 P1, N1, Q1 and I1 frames and all 19 observations of the one W1 event pass the production parsers' CRC16 checks. All 19 route snapshots pass FNV32 validation and are accepted by `RouteSnapshotTracker`. No incomplete tail is present. The receiver JSON does not expose original R1/V1 CRC fields, so no direct R1/V1 CRC claim is made.

During the first-X capture, IMU origin `4` remains calibrated with flags `31` and fault `0`. All control records report state `0`, fault mask `0`, zero duty and zero revolutions per minute on all four wheels. The host sent no command and requested no reset. These observations confirm recording and display of the first point; they do not establish physical positioning accuracy.

## Second checkpoint and failed first LB attempt

The coordinating agent observed **two points in the GUI**: home at `(0, 0)` m with heading **179.544°**, and a second point at approximately **(−0.749, −0.016) m**. The second coordinate is an encoder/IMU estimate; no independent physical distance was measured. The first-X capture does not cover the second button press. Later raw full-route snapshots independently confirm the stored second point, as detailed below.

LB began the initial alignment phase before the response supervisor stopped the attempt. The preserved [GUI diagnostic export](A-CAR-diagnostic-2026-11-28T09-03-59-343Z.json), exported at **09:03:59.342 UTC**, records incident `1` at STM32 time `4646106` ms, with the same STM32 boot ID and ESP32 car session as the first-X trace. Its fault mask is **128 (`0x80`, insufficient motor response)** and its no-response mask is **4**, identifying **LB, the rear-left wheel**. The driver-fault and invalid-feedback masks are both zero.

At the recorded incident, LB had a reference of **16.851 revolutions per minute**, a reported speed of **0**, and duty of **14.2%**. The later current-control record is state `3` with fault `0x80`, valid-feedback mask `15`, and **zero speed and zero output duty on all four wheels**. Historical incident fields and publication-time live fields are kept separate in the validation JSON.

The export's diagnostic records pass the production `parseDiagnostic` schema checks. This JSON export contains parsed fields, not an original D1 wire frame, so it does not support an independent D1 CRC claim. The evidence establishes a stopped, failed first attempt; it does not establish the underlying cause, a completed return, or physical distance/heading accuracy.

## Later raw route and stopped-state checks

Two later receiver captures provide **425 complete validated envelopes**:

| Source metadata | UTC interval, 2026-11-28 | Complete frames |
| --- | --- | ---: |
| `lifted-manual-check.json` | 09:12:01.341–09:12:31.497 | 141 |
| `lifted-manual-check-2.json` | 09:12:58.668–09:13:58.864 | 284 |

Every route snapshot in both captures reports revision **6**, count **2**, exact stored points **`[[0,0],[-749,-16]]` mm**, home heading **179544 millidegrees**, and valid FNV32 checksum **3501227549**. STM32 boot `355043606`, car session `855425231` and navigation frame `3` are unchanged. The receiver session is now `294269316`; the authoritative route remains intact.

All 425 embedded P1, N1, Q1 and I1 frames pass their production CRC parsers, and all 425 route snapshots pass FNV32 and tracker validation. An incomplete 1,760-byte trailing fragment in the first later log is excluded. No raw logs were copied into the evidence folder.

All sampled control records report **state 0, motor fault mask 0, driver fault mask 0, valid mask 15, zero speed and zero duty**. N1 nevertheless retains **state 4 (FAULT), reason 6 (motor supervision)** from the failed autonomous attempt. A cleared motor fault and a retained failed navigation result are separate states.

The user separately confirmed that, with the car lifted, all four wheels turned under manual control for about **three seconds** and then stopped. The session report also records a roughly two-second B hold for motor-fault reset. These physical/gesture reports are not reconstructed from the later logs: **no nonzero RPM or duty was sampled in either capture**. They support manual operation after recovery, while the autonomous return remains unverified and its first attempt failed. No physical travel distance was measured.

Source paths, SHA-256 hashes, the unique W1 event, route snapshots, parser counts, the separate LB incident and the user report are included in [validation.json](validation.json). The diagnostic export was copied unchanged. No raw serial log, NVS image or unrelated personal file was copied into this folder.
