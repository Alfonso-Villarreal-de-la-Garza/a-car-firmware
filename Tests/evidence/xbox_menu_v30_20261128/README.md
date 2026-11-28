# Xbox Menu calibration — revision 30

The physical Menu-button test completed the IMU calibration and reset the navigation reference. This confirms the Menu gesture; checkpoint recording with X and the autonomous closing segment with LB remain pending.

The receiver captures used ESP32 car session `855425231`, receiver session `251032600` and STM32 boot ID `355043606` throughout. No host C1 command or host reset was requested during these captures. The unchanged boot ID also distinguishes the observed calibration from a concurrent STM32 restart.

| Capture | UTC interval, 2026-11-28 | Complete validated frames | Observed result |
| --- | --- | ---: | --- |
| `receiver-baseline.json` | 08:45:57.626–08:46:01.734 | 19 | Existing IMU origin 2, calibration 2; navigation frame 2; empty route. This was the previous calibration, not the Menu result. |
| `menu-connected.json` | 08:50:38.612–08:50:42.722 | 18 | Menu hold progresses from S/request 1417 to K/request 1428. IMU changes from origin 2/calibration 2 to origin 3/calibration 1. Route reference advances to frame 3. |
| `menu-result.json` | 08:50:55.019–08:51:00.127 | 23 | New IMU origin 4, calibration 2, flags 31, fault 0; valid P1 frame 3 and empty route revision 4. |

The final 23 frames report X = 0 mm and Y = 0 mm at the protocol's millimetre resolution. Their fused heading ranges from **+0.032° to +0.065°**, so the observed heading is near zero rather than exactly zero. I1 yaw ranges from −0.059° to −0.029°; I1 and P1 use opposite angular signs. IMU sample age is 3–16 ms. These values describe the reported estimate after reference reset, not an externally measured position or accuracy test.

Menu remains held in the final capture. Application HID-event age increases from 12,927 to 17,594 ms, while the gesture retains request 1428 and the calibrated result remains available. This supports the revision 30 distinction between Bluetooth connection liveness and time since the last changed HID report. It is not a measurement of radio silence or radio performance.

All 60 complete receiver envelopes pass the production GUI parsers. Every embedded P1, N1, Q1 and I1 frame passes its CRC16 validation, and every full route snapshot passes FNV32 validation. `RouteSnapshotTracker` accepts all 60 route observations in capture order. The transition log ends with an incomplete 416-byte JSON fragment; it is excluded from complete-packet counts. Receiver JSON does not expose the original R1/V1 transport CRC, so no direct R1/V1 CRC claim is made here.

Every captured motor-control record reports state 0, fault mask 0, valid mask 15, zero revolutions per minute and zero duty on all four outputs. This test did not command movement. A zero command in telemetry is not an independent electrical measurement.

Source metadata and raw-log paths, SHA-256 hashes, parser counts, identities and observed ranges are recorded in [validation.json](validation.json). The original logs remain in the workspace; no raw logs, NVS image or personal files were copied into this evidence folder.
