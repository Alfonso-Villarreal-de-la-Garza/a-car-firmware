# Stable Xbox input and Bluetooth liveness — ESP32 v30 candidate

The v29 capture in [the Menu diagnostic evidence](../xbox_menu_v29_20261128/README.md) detected Menu held while the last HID event aged from 7065 to 10656 ms. Bluetooth remained valid and ACK age was 36–231 ms. The gesture remained at `needs_release`; no calibration request was sent. A stable input was being treated as an expired link.

V30 separates these observations. Menu/clear gestures and the Xbox-owned autonomous mission use the current connected controller, verified Bluetooth owner/generation, fresh ACK and the independently scheduled Bluetooth task. They require a real input report from the current connection, but do not require continuously changing buttons. The HID event age remains diagnostic.

Only M1 P/G use the Bluetooth task timestamp as their liveness token. Manual A/D and X/C/K retain the genuine HID sequence. The Bluetooth task updates every 50 ms, must be no older than 200 ms, and uses verified BLE supervision of 100–500 ms. The STM32 retains the 150 ms G-packet deadline and 300 ms frozen-token deadline. Any Bluetooth invalidation revokes autonomous permission, including recovery between reads; reconnecting requires a new valid LB press. Manual RB + A and existing actuator/sensor limits are unchanged.

`software_validation.json` records **59 portable suites**, protocol/GUI fixtures, recorded-response replay, Python checks and **300 GUI tests**, all passing with unchanged source fingerprints. The new policy test covers Menu held with unchanged HID state, the pending autonomous start and continuing P/G liveness, frozen Bluetooth, stale ACK, disconnect, release barriers and clock wrap. `candidate.json` and `esp_car_preflight.json` identify the candidate images and verified layout.

This is software verification. Physical confirmation of Menu calibration, X captures, the direct LB return and stop actions remains pending for v30. The current STM32 image is unchanged; the existing receiver v4 remains compatible.
