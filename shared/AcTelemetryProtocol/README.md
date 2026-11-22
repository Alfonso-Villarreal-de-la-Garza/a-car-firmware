# UART telemetry snapshots

`AcTelemetryProtocol.h` is a header-only C11/C++11 library. The manual-control
STM32 profile adds observational `@T1` frames to its existing USART2 link at
115200 baud. Existing `@M1` commands and `@S1` acknowledgements are unchanged.

Every 50 ms the STM32 sends one `@S1` acknowledgement first, followed by one
wheel telemetry frame in the same interrupt-driven transfer. Four wheel
frames share a sequence, acquisition timestamp and supervisor fields. The
ESP32 must receive all four matching wheel indices before publishing that
snapshot. A new set starts every 200 ms. Missing, duplicate, corrupt or mixed
sets must not produce a partial replacement of the last complete snapshot.

The field order is:

```
@T1,seq,time,wheel,counts,ab,errors,rpm_milli,duty_milli,cpr_milli,sign,ref_milli,ramp_milli,kp_bits,ki_bits,kd_bits,state,faults,drivers,valid,enabled*CCCC\n
```

- `seq` is a wrapping unsigned 32-bit snapshot sequence; `time` is the STM32
  acquisition timestamp in milliseconds. A processor restart resets both.
- `wheel` is 0=LF, 1=RF, 2=LB, 3=RB. `counts` is the raw signed 64-bit encoder
  position; `ab` is `(A << 1) | B`; `errors` is the encoder read-error counter.
- `rpm_milli`, `ref_milli` and `ramp_milli` are signed revolutions per minute
  multiplied by 1000. `ramp_milli` includes the selected direction.
- `duty_milli` is the unsigned output duty multiplied by 1000, in 0–1000.
  `cpr_milli` is counts per output revolution multiplied by 1000. `sign` is
  the configured encoder alignment, +1 or −1.
- The gain fields contain the IEEE-754 binary32 representation of the current
  proportional, integral and derivative gains. Nonfinite or negative gains
  are rejected. While disarmed the manual configuration is reported unless
  USB owns the supervisor.
- `state` is the motor supervisor state: 0=disarmed, 1=waking, 2=active,
  3=fault. `faults` is its fault mask; `drivers` and `valid` are four-bit masks.
  `enabled` reports both supervisor enable and the actual driver-awake state.
- `CCCC` is CRC16-CCITT-FALSE, polynomial 0x1021, initial 0xffff, over the
  bytes between `@` and `*` exclusively, written as four hexadecimal digits.

The maximum line buffer is 384 bytes. The tested maximum-value telemetry
frame plus maximum-value acknowledgement occupies 237 bytes, approximately
20.6 ms at 115200 baud with 8N1. A defensive 480-byte combined transfer limit
keeps a transfer below 42 ms. Encoding runs outside the control interrupt
lock; only the source-state copy briefly disables interrupts.

Telemetry is not a movement command or a heartbeat acknowledgement. It must
never renew the control link lease. A changed boot/session or decreasing
acknowledgement uptime clears any partially assembled observation. The GUI
must invalidate readings when snapshots stop arriving. Preserve `counts` as
a decimal string in JSON if a consumer needs the full signed 64-bit range.

The portable test at `acar_control/tests/telemetry_protocol_test.c` checks
CRC, numeric limits, signed 64-bit endpoints, malformed-but-CRC-valid values,
atomic rejection, short output buffers and the combined UART transfer bound.
