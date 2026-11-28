"""Bounded angular-control test over the NUCLEO ST-LINK virtual COM port.

Requires the isolated heading-bench firmware, not the Xbox/manual profile.
Examples:
  python tools/heading_bench.py --port COM8 --status --duration 3
  python tools/heading_bench.py --port COM8 --target 15 --duration 8
  python tools/heading_bench.py --port COM8 --target 0 --duration 8

The existing navigation zero is preserved unless --zero is explicitly passed.
No serial device is opened when this module is imported or --help is requested.
"""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time


PROFILE = "4DRV8874_HEADING_BENCH"
TARGET = "heading-bench"
BAUD = 230400
HEARTBEAT_SECONDS = .1
PREP_STOP_SECONDS = .65
FIELDS = ("t", "target_deg", "yaw_deg", "error_deg", "rate_dps", "turn_rad_s",
          "integral_rad_s", "kp", "ki", "kd", "state", "reason", "holding",
          "valid", "enabled", "faults")
INTEGER_FIELDS = {"t", "state", "reason", "holding", "valid", "enabled", "faults"}


class BenchError(RuntimeError):
    pass


@dataclass(frozen=True)
class Options:
    port: str
    target: float | None = None
    duration: float = 5.0
    status: bool = False
    zero: bool = False
    kp: float | None = None
    ki: float | None = None
    kd: float | None = None

    def validate(self):
        if not self.port or not self.port.strip():
            raise ValueError("Specify the ST-LINK virtual COM port with --port.")
        if not math.isfinite(self.duration) or not .5 <= self.duration <= 20:
            raise ValueError("Duration must be finite and between 0.5 and 20 seconds.")
        if self.status:
            if self.target is not None or self.zero or self.gains() is not None:
                raise ValueError("--status is read-only; do not combine it with a target, zero or gains.")
        elif self.target is None or not math.isfinite(self.target) or not -180 <= self.target <= 180:
            raise ValueError("Specify a finite --target between -180 and 180 degrees.")
        for name, value, lower, upper in (("Kp", self.kp, .001, 10),
                                           ("Ki", self.ki, 0, 3), ("Kd", self.kd, 0, 3)):
            if value is not None and (not math.isfinite(value) or not lower <= value <= upper):
                raise ValueError(f"{name} must be finite and between {lower} and {upper}.")
        return self

    def gains(self):
        if self.kp is None and self.ki is None and self.kd is None:
            return None
        return (1.5 if self.kp is None else self.kp,
                0.0 if self.ki is None else self.ki,
                .15 if self.kd is None else self.kd)


def parse_angle(line):
    if not line.startswith("angle "):
        return None
    try:
        raw = dict(part.split("=", 1) for part in line.split()[1:])
        if any(name not in raw for name in FIELDS):
            return None
        value = {name: int(raw[name]) if name in INTEGER_FIELDS else float(raw[name])
                 for name in FIELDS}
        if not all(math.isfinite(number) for number in value.values()):
            return None
        if value["t"] < 0 or value["faults"] < 0 or not 0 <= value["state"] <= 4 or not 0 <= value["reason"] <= 10:
            return None
        if any(value[name] not in (0, 1) for name in ("holding", "valid", "enabled")):
            return None
        return value
    except (ValueError, TypeError, OverflowError):
        return None


class HeadingBench:
    """One finite test; the supplied serial object is exclusively owned by the caller."""

    def __init__(self, serial_port, options, *, clock=time.monotonic, journal=None):
        self.options = options.validate()
        self.serial = serial_port
        self.clock = clock
        self.journal = journal or (lambda text: None)
        self.origin = clock()
        self.start_time = None
        self.next_heartbeat = None
        self.receiving = bytearray()
        self.rows = []
        self.summary = {"schema": 1, "profile_required": PROFILE, "port": options.port,
                        "baud": BAUD, "read_only": options.status,
                        "requested_target_deg": options.target,
                        "requested_duration_s": options.duration,
                        "zero_requested": options.zero, "gains_requested": options.gains(),
                        "identity_verified": False, "start_attempted": False,
                        "prep_stop_ack": False, "prep_wait_s": 0.0,
                        "start_acknowledged": False, "stop_sent": False,
                        "heartbeat_count": 0, "telemetry_records": 0, "status": "pending"}

    def _log(self, direction, value):
        self.journal(f"{self.clock() - self.origin:09.3f} {direction} {value}\n")

    def _write(self, command, *, safety_stop=False):
        if not safety_stop:
            self._log("TX", command)
        payload = (command + "\n").encode("ascii")
        written = self.serial.write(payload)
        if written != len(payload):
            raise BenchError("Incomplete serial write; the test will be stopped.")
        if safety_stop:
            # A full disk or broken journal must not prevent the STOP write.
            try:
                self._log("TX", command)
            except Exception as error:
                self.summary["journal_error"] = str(error)

    def _read(self):
        if b"\n" not in self.receiving:
            self.receiving.extend(self.serial.readline())
        if len(self.receiving) > 8192:
            raise BenchError("Serial line exceeded the bounded receive buffer.")
        if b"\n" not in self.receiving:
            return ""
        raw, _, remainder = self.receiving.partition(b"\n")
        self.receiving = bytearray(remainder)
        line = raw.decode("ascii", errors="replace").strip()
        self._log("RX", line)
        value = parse_angle(line)
        if value is not None:
            value["host_elapsed_s"] = round(self.clock() - self.origin, 6)
            self.rows.append(value)
            self.summary["telemetry_records"] += 1
            # Duration is bounded and the firmware reports at a fixed rate.
            # Keep a bounded in-memory history even if the source misbehaves.
            if len(self.rows) > 10000:
                self.rows.pop(0)
            if self.summary["start_attempted"] and (value["faults"] or value["state"] == 4):
                raise BenchError(f"Firmware fault during angular test: state={value['state']}, reason={value['reason']}, faults={value['faults']}.")
        return line

    def _heartbeat(self):
        if self.next_heartbeat is not None and self.clock() >= self.next_heartbeat:
            self._write("ANGLE HB")
            self.summary["heartbeat_count"] += 1
            self.next_heartbeat = self.clock() + HEARTBEAT_SECONDS

    def _ack(self, timeout=1.5, *, keepalive=False):
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            if keepalive:
                self._heartbeat()
            line = self._read()
            if line == "ack OK":
                return
            if line == "ack ERROR":
                raise BenchError("Firmware rejected the command; check calibration, standstill and driver status.")
        raise BenchError("No command acknowledgement within the allowed time.")

    def _command(self, command):
        self._write(command)
        self._ack()

    def _identity(self):
        deadline = self.clock() + 3.0
        while self.clock() < deadline:
            line = self._read()
            if not line.startswith("identity "):
                continue
            fields = dict(item.split("=", 1) for item in line.split()[1:] if "=" in item)
            if fields.get("profile") != PROFILE or fields.get("target") != TARGET:
                raise BenchError("Wrong firmware profile. Load heading-bench on the NUCLEO; this tool does not control Xbox/manual firmware or an ESP32.")
            self.summary["identity_verified"] = True
            self.summary["identity"] = fields
            return
        raise BenchError("No heading-bench identity received within 3 seconds; no motion command was sent.")

    def _prepare_run(self):
        # The legacy STOP clears a VCP receive-error latch without recovering
        # a latched motor fault. It also restarts the standstill observation.
        self._command("STOP")
        self.summary["prep_stop_ack"] = True
        began = self.clock()
        prior_rows = self.summary["telemetry_records"]
        while self.clock() - began < PREP_STOP_SECONDS:
            self._read()
        self.summary["prep_wait_s"] = round(self.clock() - began, 6)
        if self.summary["telemetry_records"] == prior_rows:
            raise BenchError("No angular telemetry after preparation STOP; no START was sent.")
        latest = self.rows[-1]
        self.summary["prep_last_telemetry"] = latest
        if latest["faults"] or latest["state"] == 4:
            raise BenchError("Persistent firmware/motor fault after preparation STOP; no recovery or START was requested.")
        if latest["enabled"] or latest["state"] == 1:
            raise BenchError("Actuation did not become inactive after preparation STOP; no START was sent.")

    def run(self):
        try:
            self._identity()
            self._command("ANGLE STATUS")
            if self.options.status:
                deadline = self.clock() + self.options.duration
                while self.clock() < deadline:
                    self._read()
            else:
                self._prepare_run()
                gains = self.options.gains()
                if gains is not None:
                    self._command("ANGLE PID " + " ".join(format(v, ".9g") for v in gains))
                if self.options.zero:
                    self._command("ANGLE ZERO")
                # Mark before writing: even a partial START or missing ACK must
                # result in a STOP attempt, without any automatic rearming.
                self.summary["start_attempted"] = True
                self.start_time = self.clock()
                self.next_heartbeat = self.start_time + HEARTBEAT_SECONDS
                self._write(f"ANGLE START {self.options.target:.9g}")
                self._ack(timeout=min(1.5, self.options.duration), keepalive=True)
                self.summary["start_acknowledged"] = True
                while self.clock() - self.start_time < self.options.duration:
                    self._heartbeat()
                    self._read()
            self.summary["status"] = "completed"
            return self.summary
        except BaseException as error:
            self.summary["status"] = "interrupted" if isinstance(error, KeyboardInterrupt) else "failed"
            self.summary["error"] = str(error) or type(error).__name__
            raise
        finally:
            self.next_heartbeat = None
            if self.summary["start_attempted"]:
                try:
                    self._write("ANGLE STOP", safety_stop=True)
                    self.summary["stop_sent"] = True
                except BaseException as error:
                    self.summary["stop_error"] = str(error) or type(error).__name__
                    self.summary["status"] = "failed"
            self.summary["elapsed_s"] = round(self.clock() - self.origin, 6)
            if self.rows:
                self.summary["last_telemetry"] = self.rows[-1]
            # Sending STOP is recorded; it does not claim a verified mechanical
            # stop when the USB connection has been lost.


def parser():
    result = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    result.add_argument("--port", required=True, help="NUCLEO ST-LINK virtual COM port, e.g. COM8")
    result.add_argument("--target", type=float, help="Target angle in the existing local frame; -180..180 degrees")
    result.add_argument("--duration", type=float, default=5.0, help="Finite run/capture duration, 0.5..20 seconds (default: 5)")
    result.add_argument("--status", action="store_true", help="Read-only identity/status capture; never sends gains, ZERO, START, HB or STOP")
    result.add_argument("--zero", action="store_true", help="Explicitly redefine navigation zero while stationary before START")
    for name in ("kp", "ki", "kd"):
        result.add_argument(f"--{name}", type=float, help="Provisional angular gain; omitted gains use firmware defaults unless another gain is supplied")
    result.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parents[1] / "captures/heading_bench")
    return result


def main(argv=None):
    arguments = parser().parse_args(argv)
    options = Options(**{name: getattr(arguments, name) for name in Options.__dataclass_fields__})
    try:
        options.validate()
    except ValueError as error:
        parser().error(str(error))
    try:
        import serial  # Optional runtime dependency; importing/testing this tool opens nothing.
    except ImportError as error:
        raise SystemExit("PySerial is required: install it in the Python environment before using this USB tool.") from error
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%fZ")
    destination = arguments.output_dir / stamp
    destination.mkdir(parents=True, exist_ok=False)
    session = None
    failure = None
    result = 0
    try:
        with (destination / "serial.log").open("w", encoding="utf-8") as journal:
            with serial.Serial(options.port, BAUD, timeout=.02, write_timeout=.1,
                               bytesize=8, parity="N", stopbits=1) as port:
                port.reset_input_buffer()
                session = HeadingBench(port, options, journal=journal.write)
                session.run()
    except KeyboardInterrupt:
        failure = "Interrupted; STOP attempted if a START had been sent."
        result = 130
    except (Exception,) as error:
        failure = str(error)
        result = 1
    finally:
        summary = session.summary if session else {"status": "failed", "error": failure, "start_attempted": False}
        if summary.get("stop_error"):
            result = 1
        (destination / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        if session and session.rows:
            with (destination / "telemetry.csv").open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=("host_elapsed_s", *FIELDS))
                writer.writeheader()
                writer.writerows(session.rows)
    print(f"Isolated heading-bench test: {summary['status']}. Saved to {destination}")
    if failure:
        print(failure)
    if summary.get("stop_error"):
        print("STOP could not be delivered. The firmware lease should expire; verify the vehicle is stopped.")
    return result


if __name__ == "__main__":
    raise SystemExit(main())
