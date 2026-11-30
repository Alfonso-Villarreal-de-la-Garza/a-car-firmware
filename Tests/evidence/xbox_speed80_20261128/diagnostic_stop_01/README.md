# Speed80: initial diagnostic stop

Status: failure identified; corrected candidate pending reload and physical retest. User-facing test date: 28 November 2026.

Two Xbox LB requests reached `RUNNING` and initial alignment, then changed to `STOPPED` after approximately 0.82 s and 0.60 s of observed telemetry. Neither attempt completed the circuit. Available control records show zero wheel speed and duty, four valid encoder readings, and no motor or driver fault. Available IMU records show calibration complete without an IMU fault.

The decisive diagnostic is event 1 at STM32 time 810976 ms: source **5, `DIAGNOSTIC_LIMIT`**. The autonomous four-wheel PID configuration permits duty up to 0.85, but the SysTick dispatch applied the separate USB diagnostic policy. That policy rejects high-duty PID configurations; its existing exemption covers full-power manual control only. It therefore stopped the supervisor when the autonomous configuration armed. Subsequent ESP32 HELLO traffic follows the stop. This is a software policy conflict, not evidence of motor overcurrent or a second LB press.

The correction must recognize the authoritative autonomous owner while retaining the USB single-wheel diagnostic restrictions and deadline, manual authorization, fresh Xbox permission, encoder/IMU validity, driver checks, response monitoring, STOP, and mission limits. The earlier integration tests did not exercise this actual SysTick dispatch boundary; its regression and a new physical run are required.

The local source log is `captures/xbox_speed80_gui_20261128/lb_attempt_01.log`, SHA-256 `971c2bd548b31cf301f96d51115a0ae7f0fe752cc297bb6c0b9758d06149ae64`. It is a GUI export of decoded logical serial lines with normalized LF endings, not byte-exact UART data. Its leading partial fragment is ignored. No raw log or precise route coordinates are included here.

[Evidence and analyzer fingerprints](evidence.json) records the two requests, diagnostic, failed-candidate source locations, observations and limits. The source-5 event is latched, so the second attempt can retain the first event instead of incrementing its sequence. These attempts establish neither long-route precision nor physical operation at 80% speed. The previous accepted short-circuit backup remains the successful physical baseline.
