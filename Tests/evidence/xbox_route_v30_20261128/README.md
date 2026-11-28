# Appendix: Xbox route trials — revision 30

After the [successful Menu calibration](../xbox_menu_v30_20261128/README.md), the first onboard X checkpoint was accepted and appeared in the read-only GUI. The team placed the car on the floor before pressing X. A second point was later observed in the GUI and confirmed in subsequent raw route snapshots. The first LB attempt began initial alignment, then stopped on a motor-response fault. **That earlier return did not pass.** Subsequent trials and the first completed physical closure are documented chronologically below.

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

## Recovery patch deployment: earlier boot

The later [deployment appendix](deployed-recovery.json) records a verified ST-LINK upload and passive startup of the STM32 recovery patch. Its source fingerprint is `15ea736efab262e58d53aafb0d7825df2c67265307eb4d5bf68fbef17951a754`; HEX SHA-256 is `edb0b721f5e8c6aaa494a6d312fc70396eae83d6a12dc89101ce1dcc9a6fe43a`.

The new boot is `3997337201`, with navigation frame 1, IMU origin 1/calibration 0 and route count 0 at startup. Passive startup records zero motor outputs and fault masks, with feedback mask 15. Flashing restarted the MCU and cleared its RAM route; the two points above belong to the prior session. A later Menu result confirms valid calibration at IMU origin 2, flags 31 and fault 0, but navigation frame remains 1. **Menu's navigation-zero operation is not demonstrated in this new boot**: XY already reported zero at startup, and the final N1 heading of −0.146° is not proof that the zero operation executed. Its cause is under investigation. A physical R recovery test and a successful autonomous return remain pending. The car ESP32 remains v30 and the USB receiver v4; the 25 November functional baseline remains unchanged.

## Calibration clock fix: earlier boot

The [clock-fix deployment appendix](clock-deployed.json) records the later ST-LINK upload with source SHA-256 `d0e4d0879e5f7c510acb58ed5d32800bec77df57fc07d9c5fe84d7bd8423f92f`, HEX SHA-256 `fb314b12fb3236641c62c5d4fa3b6ddb82d13d3277fee913ab5acf8210f052c6` and boot **98361520**. The previous deployment appendix remains unchanged as historical evidence.

After Menu, the navigation reference advances **frame 1→2** and the IMU **origin 1→3**, ending at calibration 2, flags 31 and fault 0. All **46 P1 and 23 I1 frames** in the COM8 raw log pass the production CRC parsers. Final X/Y are 0 mm and P1 heading is **−0.560°**. This confirms calibration and explicit reference application, without claiming exact zero heading or long-term accuracy. The raw log includes older buffered baseline reports before its final contiguous segment; the host read duration does not measure the full calibration transition. All 23 sampled control records have zero speed/duty, with no motor or driver fault and valid mask 15.

The coordinating agent initially observed the authoritative GUI route at **one point `(0,0)`**, with saved home heading approximately **−0.2°** after X. There are no W1/R1/V1 frames in this COM8 log, so that point is a GUI observation rather than a separately CRC/FNV-validated route trace. The user later saved a second X; the GUI displayed **`(−0.762,+0.033)` m estimated**. The user explicitly clarified that the advance was **not 30 cm**. A physical reference exists, but no measured distance value is documented.

The coordinating agent also applied **Ki = 0.006** through the GUI, receiving an accepted ACK and gain readback for each of the four wheels. **Kp = 0.002 and Kd = 0** remain unchanged. This is a temporary RAM setting, also used by manual speed control; it is not a permanent firmware default or validated final tuning. The later raw LB capture confirms those gains on all four wheels. A real post-fault R navigation recovery remains pending; the new return attempt below failed.

## LB after the clock fix: no progress

The [LB attempt appendix](clock-lb-return.json) references the passive 120-second capture `lb-return-attempt.json`, **09:34:51.434–09:36:51.680 UTC**. It retains 590 control records in the final contiguous segment; older buffered prefix records are excluded from the actuation statistics. Across the full raw file, **1,189 P1, 595 I1 and 238 D1 frames** pass the production CRC parsers.

The GUI reported **Falla / reason 10, Sin avance**, motor fault 0, heading error about 2.7°, progress 0 and approximately 0.763 m remaining. These mission fields are attributed to the coordinating agent's GUI observation; no N1/Q1 wire appears in the COM8 log. The user reported that the car **“se quedó prácticamente quieto”**. No successful return or distance-accuracy result is claimed.

The raw controls contain **19 active samples**, all with reported wheel speed zero. Their first-to-last observed span is **3.690 s**, not a directly measured exact actuation duration. References request opposite directions on the two sides for rotation, with magnitude **1.962–2.037 revolutions per minute**. Duty increases from 1.2% to at most 5.5% before stopping.

| STM32 time (s) | Left / right reference (revolutions per minute) | Published speed, all wheels | Duty LF / RF / LB / RB (%) |
| --- | --- | --- | --- |
| 417.785 | −2.022 / +2.022 | 0 | 1.2 / 1.2 / 1.2 / 1.2 |
| 419.625 | −2.010 / +2.010 | 0 | 3.1 / 3.3 / 3.3 / 3.3 |
| 421.475 | −1.975 / +1.975 | 0 | 5.2 / 5.4 / 5.2 / 5.5 |
| 421.675 | 0 / 0 | 0 | 0 / 0 / 0 / 0 |

Every control record in the final segment has motor fault mask 0, driver mask 0 and valid-feedback mask 15. All D1 records have `present=0` and fault 0. All later sampled outputs remain zero. This is a **no-progress mission failure**, distinct from the earlier motor-response fault `0x80`; it does not establish a failed motor or a future correction's effectiveness.

## Latest deployment: provisional static feedforward

The [static-feedforward deployment appendix](friction-deployed.json) records a verified ST-LINK upload and startup for source SHA-256 `e47654bf89daadab738c0cd2aa12b5019d08f76194389ccc41f79401f1cbaf27`, HEX SHA-256 `763a125bb5377e2087805f6a38ea8ce1a732abbb32d03eab3a33c7cc407c9289` and boot **2064243306**. Historical clock-fix receipts remain unchanged.

This provisional implementation adds **kS = min(0.14, output limit)** for nonzero targets **only in the Xbox closing mission**, before the PID sum and output saturation. It is **not a 14% minimum duty floor**; feedback may reduce or cancel it. Manual kS remains 0. The autonomous output cap remains 25%, with the one-second motor-response and four-second no-progress guards retained. The single physical completion below was obtained with this configuration; the isolated effect of kS has not been validated.

Current-boot startup contains **15 stopped control records, 30 valid P1 and 15 valid I1 frames**, with motor/driver fault 0, feedback mask 15 and outputs zero. Navigation starts at frame 1, IMU origin 1/calibration 0, with an empty RAM route. The raw file also contains buffered frames from the prior boot; those are excluded from the current startup state.

After startup, the coordinating agent reapplied **Kp = 0.002, Ki = 0.006 and Kd = 0** through the GUI, with an accepted ACK and readback on each wheel. These gains remain temporary RAM settings shared with manual speed control; manual static feedforward remains zero. The full **Menu → X → manual travel → X → LB** sequence subsequently produced the first completed physical closure below.

## First completed physical closure

The [completed-trial appendix](friction-first-return.json) preserves the distinction between **raw serial evidence**, **live GUI observations** and **the user's physical confirmation**. This is one completed trial, without additional repetitions or external distance measurement.

The passive capture spans **09:46:43.916–09:49:44.463 UTC**, with 885 control records in its final contiguous segment. Production parsers validate **1,782 P1, 891 I1, two W1 and 356 D1 frames** across the full raw file, including buffered prefix records. Both W1 events are unique and accepted in boot `2064243306`, frame 2:

| Event | Request | Captured position (m) | Captured heading | Pose age |
| --- | ---: | --- | --- | --- |
| First X / home | 19950 | `(0,0)` | +0.053° | 5 ms |
| Second X | 20457 | `(0.762,0.013)` | +1.700° | 0 ms |

The raw data show 45 active samples during the manual maneuver window, followed by 46 active samples during initial autonomous alignment. Motor/driver faults remain 0 and valid mask remains 15. The largest sampled autonomous duty is 21.5%, within the 25% limit. All D1 records have no incident. **The raw log ends while the controller is still active during initial alignment**, at pose `(0.760,0.021)` m / +140.382°. That pose is not the return endpoint; no raw final-arrival or stopped-state record exists.

After that capture ended, the coordinating agent observed the GUI sequence:

| GUI phase | Estimated robot position (m) | Heading |
| --- | --- | --- |
| Alineando hacia el inicio | `(0.759,0.020)` | +177.9° |
| Recuperando ángulo inicial | `(0.014,−0.002)` | −137.5° |
| Circuito completado | `(0.016,−0.001)` | −0.6° |

The initial-alignment pose is the robot's position during motion, not a replacement for the stored second checkpoint. The completion pose gives an **estimated position error of about 1.6 cm**. Relative to raw home +0.053° and the rounded final GUI angle, the heading difference is about **0.65°, or approximately 0.7°** using the rounded GUI home +0.1°. These are encoder/IMU estimates, not ruler measurements or statistical accuracy.

The GUI subsequently showed **Desarmado**, four valid readings, and reference, ramp, speed, error and duty all zero on every wheel. The user confirmed: **“Regresó al inicio y recuperó la orientación.”** This supports one physically completed closure and a reported final stop; the raw log does not cover that endpoint. A post-return serial capture was unavailable, and its cause is not assumed.

The later GUI pose `(−0.036,0.022)` m / −19.4° is excluded from terminal error because the user confirmed moving the car by hand after completion. The successful case also differs from the earlier failed geometry: the new X2 is in positive X and needs roughly 180° of initial alignment; the earlier negative-X route required about 2.7°. Therefore this is **one completion with the current configuration including kS**, not a controlled demonstration of kS alone or tuning valid for every route. A post-fault R navigation recovery is still untested. The route and Ki = 0.006 are volatile RAM settings; persistent default Ki remains 0.003. The 25 November functional baseline is unchanged.

Source paths, SHA-256 hashes, the unique W1 event, route snapshots, parser counts, the separate LB incident and the user report are included in [validation.json](validation.json). The diagnostic export was copied unchanged. No raw serial log, NVS image or unrelated personal file was copied into this folder.
