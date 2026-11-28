# Xbox-only route candidate — 28 November 2026

Software-verified candidate: STM32 `autonomous-imu`, car ESP32 v28, existing USB receiver v4, and the localhost GUI as a read-only route viewer. Hardware deployment and physical route acceptance are separate from these results.

- X asks the STM32 to save its current fused encoder/IMU pose. The first accepted point preserves the home position and heading. Up to 32 points remain in STM32 RAM across GUI and ESP32 reconnections; a STM32 reset clears them.
- From the last recorded point, wait one second after X, center the stick and press LB. The controller stops manual drive, checks standstill, then returns directly to the first point and restores its heading. The direct closing segment must be clear. It does not replay the taught outbound polyline.
- Autonomous operation requires fresh Xbox input but does not require holding RB. B, a second LB, stick movement, disconnection or a fault stop it. A fresh LB can recover only an expired navigation lease after the normal checks; there is no automatic restart.
- Manual control remains RB + A. View + X held for one second clears checkpoints while stopped. Menu held for two seconds calibrates and zeroes navigation only with an empty route and a stationary vehicle.
- The map has only view controls: zoom, pan and fit. It receives complete checksummed route snapshots; it cannot add, move, delete, import or start routes. The previous partial six-point library is retained separately.

## Verified software

`software_validation.json` records **58 portable C/C++ suites**, syntax checks, protocol fixtures, replay of recorded motor responses, **17 ESP32 preflight tests**, **18 bench-client tests** and **300 GUI tests**. All passed with unchanged source fingerprints. Portable suites compile with `-Wall -Wextra -Werror`.

Four ARM profiles compiled successfully without emitted warnings: `autonomous-imu`, `pure-pursuit-bench`, `manual-imu` and `lidar-diagnostic`. `candidate.json` identifies their source and HEX hashes. The ESP32 v28 application compiled and passed the hash/layout preflight in `esp_car_preflight.json`. Receiver v4 sources and binaries remain unchanged and compatible.

The 32-point snapshot test transports a 4095-byte synthetic JSON payload in 19 ESP-NOW fragments and reconstructs a 4215-byte USB envelope within the existing receiver limit. UART messages remain inside the 480-byte scheduling budget. CRC/FNV, atomic assembly, replay rejection, fresh pose, input sequence, calibration/clear gestures, lease recovery and stop conditions are covered by the tests.

The direct-return simulation completed in **27.77 s**, with **0.014 m** position error and **0.416°** heading error in its synthetic plant. These figures validate the simulated implementation and are **not measured vehicle accuracy**.

## Pending physical acceptance

Load the STM32 and car ESP32 candidate, calibrate with the IMU fixed to the chassis, teach a short route with X and execute LB from its last point. Measure the return position and angle externally and verify each stop action. Preserve the same run's telemetry and video. LiDAR obstacle avoidance and absolute localization are not part of this controller.

See [the operating procedure](../../../docs/PURE_PURSUIT_TEACH_REPEAT.md).
