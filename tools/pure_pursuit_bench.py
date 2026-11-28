"""Bounded Pure Pursuit test through the NUCLEO ST-LINK virtual COM port.

Load pure-pursuit-bench first. This isolated client follows the outbound route,
returns along it, and recovers the saved initial heading. It never controls Xbox.
Examples (COM8 is only an example):
  python tools/pure_pursuit_bench.py --port COM8 --status --duration 3
  python tools/pure_pursuit_bench.py --port COM8 --route Tests/fixtures/pure_pursuit_straight.json --upload-only
  python tools/pure_pursuit_bench.py --port COM8 --route Tests/fixtures/pure_pursuit_straight.json --duration 60

ZERO and rebinding an archived route require explicit --zero and --rebind.
Importing this module or requesting --help never opens a serial device.
"""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time

PROFILE = "4DRV8874_PURE_PURSUIT_BENCH"
TARGET = "pure-pursuit-bench"
BAUD = 230400
PREP_SECONDS = .65
HEARTBEAT_SECONDS = .1
TELEMETRY_TIMEOUT = .6
FIELDS = ("t", "seq", "boot_id", "frame_seq", "route_revision", "state", "reason", "valid", "enabled", "faults",
          "point_count", "segment_index", "x_m", "y_m", "yaw_deg", "speed_mps", "turn_rad_s", "lookahead_x_m", "lookahead_y_m",
          "curvature_inv_m", "cross_track_m", "progress_m", "remaining_m", "goal_distance_m", "left_rpm", "right_rpm",
          "speed_set_mps", "lookahead_m", "phase", "home_heading_deg")
INTEGER_FIELDS = set(FIELDS[:12]) | {"phase"}


class BenchError(RuntimeError):
    pass


def newer(value, previous):
    return 0 < ((value - previous) & 0xffffffff) < 0x80000000


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_route(value):
    """Normalize GUI JSON, applying the smaller physical bench limits."""
    if not isinstance(value, dict) or value.get("schema") != "acar-route" or type(value.get("version")) is not int or value["version"] != 1:
        raise ValueError("Route must use acar-route version 1.")
    name = value.get("name")
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80 or any(ord(c) < 32 or ord(c) == 127 for c in name):
        raise ValueError("Route name must contain 1..80 printable characters.")
    frame = value.get("frame")
    if not isinstance(frame, dict) or any(frame.get(key) != expected for key, expected in (("id", "local-map"), ("units", "m"), ("origin", "start"))):
        raise ValueError("Route frame must be local-map, metres, start origin.")
    normalized_frame = {"id": "local-map", "units": "m", "origin": "start"}
    if "pose_origin" in frame:
        origin = frame["pose_origin"]
        if not isinstance(origin, dict) or any(type(origin.get(k)) is not int or not 0 < origin[k] <= 0xffffffff for k in ("boot_id", "frame_seq")):
            raise ValueError("Recorded route origin needs nonzero uint32 boot_id/frame_seq.")
        normalized_frame["pose_origin"] = {k: origin[k] for k in ("boot_id", "frame_seq")}
    if "home_heading_deg" in frame:
        if not number(frame["home_heading_deg"]) or abs(frame["home_heading_deg"]) > 180:
            raise ValueError("Return heading must be finite and within +/-180 degrees.")
        normalized_frame["home_heading_deg"] = float(frame["home_heading_deg"]) or 0.0
    raw = value.get("points")
    if not isinstance(raw, list) or not 2 <= len(raw) <= 32:
        raise ValueError("The bench accepts 2..32 waypoints.")
    points = []
    for point in raw:
        if not isinstance(point, dict) or any(not number(point.get(k)) or abs(point[k]) > 3 for k in ("x", "y")):
            raise ValueError("Waypoint coordinates must be finite numbers within +/-3 metres.")
        points.append({k: float(point[k]) if point[k] else 0.0 for k in ("x", "y")})
    lengths = [math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(points, points[1:])]
    if any(length < .000999 for length in lengths):
        raise ValueError("Consecutive waypoints must be separated by at least 1 mm.")
    if not .06 <= sum(lengths) <= 5:
        raise ValueError("Bench path length must be 0.06..5 metres.")
    return {"schema": "acar-route", "version": 1, "name": name.strip(), "frame": normalized_frame, "points": points}


def load_route(path):
    path = Path(path)
    if path.stat().st_size > 256 * 1024:
        raise ValueError("Route JSON cannot exceed 256 KiB.")
    def unique(pairs):
        value = {}
        for key, item in pairs:
            if key in value:
                raise ValueError("Duplicate JSON fields are not allowed.")
            value[key] = item
        return value
    return validate_route(json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique))


@dataclass(frozen=True)
class Options:
    port: str
    route: dict | None = None
    duration: float = 60
    speed: float = .08
    lookahead: float = .2
    status: bool = False
    upload_only: bool = False
    zero: bool = False
    rebind: bool = False
    home_heading: float | None = None

    def validate(self):
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError("Specify the ST-LINK virtual COM port.")
        if not number(self.duration) or not (.5 if self.status else 5) <= self.duration <= 180:
            raise ValueError("Duration must be 5..180 s for motion or 0.5..180 s for status.")
        if not number(self.speed) or not .02 <= self.speed <= .12 or not number(self.lookahead) or not .1 <= self.lookahead <= .5:
            raise ValueError("Speed must be 0.02..0.12 m/s; lookahead 0.10..0.50 m.")
        if self.status:
            if self.route is not None or self.upload_only or self.zero or self.rebind or self.home_heading is not None:
                raise ValueError("--status is read-only and cannot load, zero, rebind or run a route.")
        elif self.route is None:
            raise ValueError("Specify a route JSON for upload or motion.")
        else:
            route = validate_route(self.route)
            home = route["frame"].get("home_heading_deg") if self.home_heading is None else self.home_heading
            if not number(home) or abs(home) > 180:
                raise ValueError("Supply frame.home_heading_deg or an explicit --home-heading in +/-180 degrees; no heading is inferred.")
            length = sum(math.hypot(b["x"]-a["x"], b["y"]-a["y"]) for a, b in zip(route["points"], route["points"][1:]))
            points = route["points"]
            return_required = math.hypot(points[-1]["x"]-points[0]["x"], points[-1]["y"]-points[0]["y"]) > .03
            if length*(2 if return_required else 1)/self.speed+20 > 180:
                raise ValueError("Estimated round trip plus 20 seconds exceeds the 180 second mission limit.")
        return self


def parse_path(line):
    if not line.startswith("path "):
        return None
    try:
        parts = [part.split("=", 1) for part in line.split()[1:]]
        raw = dict(parts)
        if len(raw) != len(parts) or any(k not in raw for k in FIELDS):
            return None
        value = {k: int(raw[k]) if k in INTEGER_FIELDS else float(raw[k]) for k in FIELDS}
        if any(not math.isfinite(v) for v in value.values()) or any(not 0 <= value[k] <= 0xffffffff for k in INTEGER_FIELDS):
            return None
        if not value["boot_id"] or not value["frame_seq"] or value["state"] > 4 or value["reason"] > 10:
            return None
        if value["valid"] > 1 or value["enabled"] > 1 or value["point_count"] > 32 or value["segment_index"] > 31 or value["phase"] > 7 or abs(value["home_heading_deg"]) > 180:
            return None
        if min(value[k] for k in ("progress_m", "remaining_m", "goal_distance_m", "speed_set_mps", "lookahead_m")) < 0:
            return None
        return value
    except (ValueError, TypeError, OverflowError):
        return None


class PurePursuitBench:
    def __init__(self, serial_port, options, *, clock=time.monotonic, journal=None):
        self.options = options.validate()
        self.route = validate_route(options.route) if options.route is not None else None
        self.home_heading = options.home_heading if options.home_heading is not None else self.route["frame"].get("home_heading_deg") if self.route else None
        self.serial, self.clock = serial_port, clock
        self.journal = journal or (lambda text: None)
        self.origin = clock()
        self.buffer = bytearray()
        self.rows = []
        self.latest = None
        self.last_unique_at = None
        self.binding = None
        self.allow_zero_frame = False
        self.expected_revision = None
        self.start_sequence = None
        self.seen_running = False
        self.goal_complete = False
        self.start_time = self.next_heartbeat = None
        self.source_anchor = self.host_anchor = None
        self.summary = {"schema": 1, "profile_required": PROFILE, "port": options.port, "baud": BAUD,
                        "read_only": options.status, "upload_only": options.upload_only, "zero_requested": options.zero,
                        "rebind_requested": options.rebind, "duration_s": options.duration, "speed_mps": options.speed,
                        "lookahead_m": options.lookahead, "home_heading_deg": self.home_heading, "mission": "outbound_return_home_heading", "route": self.route, "identity_verified": False,
                        "prep_stop_ack": False, "start_attempted": False, "start_acknowledged": False,
                        "running_confirmed": False, "goal_complete": False, "stop_sent": False,
                        "heartbeat_count": 0, "telemetry_records": 0, "dropped_telemetry": 0, "status": "pending"}

    def _log(self, direction, text):
        self.journal(f"{self.clock()-self.origin:09.3f} {direction} {text}\n")

    def _write(self, command, safety=False):
        if not safety:
            self._log("TX", command)
        payload = (command + "\n").encode("ascii")
        if self.serial.write(payload) != len(payload):
            raise BenchError("Incomplete serial write.")
        if safety:
            try:
                self._log("TX", command)
            except Exception as error:
                self.summary["journal_error"] = str(error)

    def _identity_fields(self, line):
        fields = dict(p.split("=", 1) for p in line.split()[1:] if "=" in p)
        if fields.get("profile") != PROFILE or fields.get("target") != TARGET:
            raise BenchError("Wrong firmware: load the isolated pure-pursuit-bench image; no START was sent.")
        previous = self.summary.get("identity")
        if previous and previous.get("source_sha256") != fields.get("source_sha256"):
            raise BenchError("Firmware identity changed during the session.")
        return fields

    def _read(self):
        if b"\n" not in self.buffer:
            self.buffer.extend(self.serial.readline())
        if len(self.buffer) > 8192:
            raise BenchError("Serial receive buffer exceeded 8192 bytes.")
        if b"\n" not in self.buffer:
            return ""
        raw, _, rest = self.buffer.partition(b"\n")
        self.buffer = bytearray(rest)
        line = raw.decode("ascii", errors="replace").strip()
        self._log("RX", line)
        if line.startswith("identity ") and self.summary["identity_verified"]:
            self._identity_fields(line)
        record = parse_path(line)
        if record is None:
            return line
        binding = (record["boot_id"], record["frame_seq"])
        if self.binding is None:
            self.binding = binding
        elif binding != self.binding:
            if self.allow_zero_frame and binding[0] == self.binding[0] and newer(binding[1], self.binding[1]):
                self.binding, self.latest = binding, None
                self.source_anchor = self.host_anchor = None
                self.allow_zero_frame = False
                self.summary["zero_frame_confirmed"] = list(binding)
            else:
                raise BenchError("Navigation boot/frame changed; no automatic rebind or restart.")
        if self.latest and (not newer(record["seq"], self.latest["seq"]) or not newer(record["t"], self.latest["t"])):
            self.summary["dropped_telemetry"] += 1
            return line
        now = self.clock()
        if self.source_anchor is None:
            self.source_anchor, self.host_anchor = record["t"], now
        lag = max(0.0, now-self.host_anchor - ((record["t"]-self.source_anchor) & 0xffffffff)*.001)
        record.update(host_elapsed_s=round(now-self.origin, 6), source_lag_ms=round(lag*1000, 3))
        self.latest, self.last_unique_at = record, now
        self.rows.append(record)
        self.rows = self.rows[-10000:]
        self.summary["telemetry_records"] += 1
        if self.summary["start_attempted"]:
            if record["route_revision"] != self.expected_revision:
                raise BenchError("Route revision changed while running.")
            if not record["valid"] or record["faults"] or record["state"] == 4:
                raise BenchError(f"Navigation/sensor fault: state={record['state']}, reason={record['reason']}, faults={record['faults']}.")
            if record["state"] == 1:
                self.seen_running = self.summary["running_confirmed"] = True
            if record["state"] == 2 and newer(record["seq"], self.start_sequence):
                if record["phase"] != 5:
                    raise BenchError("COMPLETE arrived without the final return/alignment phase; goal not confirmed.")
                self.goal_complete = self.summary["goal_complete"] = True
            if self.seen_running and record["state"] in (0, 3):
                raise BenchError("Firmware stopped before completing the route.")
        return line

    def _fresh(self):
        if self.latest is None or self.last_unique_at is None or self.clock()-self.last_unique_at >= TELEMETRY_TIMEOUT or self.latest["source_lag_ms"] >= TELEMETRY_TIMEOUT*1000:
            raise BenchError("No fresh path telemetry within 600 ms.")

    def _heartbeat(self):
        self._fresh()
        if self.next_heartbeat is not None and not self.goal_complete and self.clock() >= self.next_heartbeat:
            self._write("PATH HB")
            self.summary["heartbeat_count"] += 1
            self.next_heartbeat = self.clock()+HEARTBEAT_SECONDS

    def _ack(self, keepalive=False, timeout=1.5):
        deadline = self.clock()+timeout
        while self.clock() < deadline:
            if keepalive:
                self._heartbeat()
            line = self._read()
            if line == "ack OK":
                return
            if line == "ack ERROR":
                raise BenchError("Firmware rejected the command; check calibration, standstill and route.")
        raise BenchError("No command acknowledgement within 1.5 s.")

    def _command(self, command):
        self._write(command)
        self._ack()

    def _identity(self):
        deadline = self.clock()+3
        while self.clock() < deadline:
            line = self._read()
            if line.startswith("identity "):
                self.summary["identity"] = self._identity_fields(line)
                self.summary["identity_verified"] = True
                return
        raise BenchError("No Pure Pursuit identity received within 3 s; no command was sent.")

    def _wait(self, predicate, message, timeout=1.5):
        deadline = self.clock()+timeout
        while self.clock() < deadline:
            self._read()
            if self.latest is not None and predicate(self.latest):
                self._fresh()
                return
        raise BenchError(message)

    def _prepare(self):
        self._command("STOP")
        self.summary["prep_stop_ack"] = True
        began = self.clock()
        before = self.summary["telemetry_records"]
        while self.clock()-began < PREP_SECONDS:
            self._read()
        self._fresh()
        if self.summary["telemetry_records"] == before or self.latest["enabled"] or self.latest["state"] in (1, 4) or self.latest["faults"]:
            raise BenchError("No fresh, unfaulted, disabled state after STOP; no recovery or START was requested.")
        self.summary["prep_wait_s"] = round(self.clock()-began, 6)
        if self.options.zero:
            self.allow_zero_frame = True
            self._command("PATH ZERO")
            self._wait(lambda r: not self.allow_zero_frame and r["valid"] and math.hypot(r["x_m"], r["y_m"]) < .01 and abs(r["yaw_deg"]) < 1,
                       "Explicit ZERO did not establish a fresh navigation frame.")
        origin = self.route["frame"].get("pose_origin")
        if origin and (origin["boot_id"], origin["frame_seq"]) != self.binding:
            if not self.options.rebind:
                raise BenchError("Route belongs to another boot/frame; use --rebind explicitly after aligning the physical origin.")
            self.summary["route_rebound"] = {"from": origin, "to": {"boot_id": self.binding[0], "frame_seq": self.binding[1]},
                                             "coordinate_transform": "none; coordinates interpreted in current frame"}
        if not self.options.upload_only:
            if not self.latest["valid"]:
                raise BenchError("Calibrated encoders/IMU pose is not valid; no START was sent.")
            first = self.route["points"][0]
            if math.hypot(first["x"]-self.latest["x_m"], first["y"]-self.latest["y_m"]) > .15:
                raise BenchError("First waypoint is more than 0.15 m from the current pose; align the route origin.")
            second = self.route["points"][1]
            tangent = math.atan2(second["y"]-first["y"], second["x"]-first["x"])
            heading_error = math.remainder(tangent-math.radians(self.latest["yaw_deg"]), 2*math.pi)
            if abs(heading_error) > math.pi/3:
                raise BenchError("Initial heading differs by more than 60 degrees; align before this forward-only route.")

    def _upload(self):
        previous_revision = self.latest["route_revision"]
        self._command("PATH CLEAR")
        for point in self.route["points"]:
            self._command(f"PATH ADD {point['x']:.9g} {point['y']:.9g}")
        self._command(f"PATH CFG {self.options.speed:.9g} {self.options.lookahead:.9g}")
        self._command(f"PATH HOME {self.home_heading:.9g}")
        self._command("PATH STATUS")
        self._wait(lambda r: r["point_count"] == len(self.route["points"]) and newer(r["route_revision"], previous_revision) and
                   abs(r["speed_set_mps"]-self.options.speed) < 1e-6 and abs(r["lookahead_m"]-self.options.lookahead) < 1e-6 and
                   abs(r["home_heading_deg"]-self.home_heading) < 1e-4,
                   "Route/configuration readback was not confirmed.")
        self.expected_revision = self.latest["route_revision"]
        self.summary["uploaded_revision"] = self.expected_revision
        self.summary["uploaded_binding"] = list(self.binding)

    def run(self):
        try:
            self._identity()
            self._command("PATH STATUS")
            self._wait(lambda r: True, "No initial PATH telemetry received.")
            if self.options.status:
                deadline = self.clock()+self.options.duration
                while self.clock() < deadline:
                    self._read()
                self.summary["status"] = "status_captured"
            else:
                self._prepare()
                self._upload()
                if self.options.upload_only:
                    self.summary["status"] = "uploaded_not_started"
                else:
                    self._fresh()
                    if not self.latest["valid"] or self.latest["enabled"] or self.latest["faults"] or self.latest["state"] in (1, 4):
                        raise BenchError("Navigation was not ready after upload; no START was sent.")
                    self.start_time = self.clock()
                    self.start_sequence = self.latest["seq"]
                    self.summary["start_attempted"] = True
                    self.next_heartbeat = self.start_time+HEARTBEAT_SECONDS
                    self._write("PATH START")
                    self._ack(keepalive=True)
                    self.summary["start_acknowledged"] = True
                    deadline = self.start_time+self.options.duration
                    startup_deadline = self.start_time+1.5
                    while self.clock() < deadline and not self.goal_complete:
                        self._heartbeat()
                        self._read()
                        if not self.seen_running and not self.goal_complete and self.clock() >= startup_deadline:
                            raise BenchError("START was not confirmed by fresh running telemetry.")
                    if not self.goal_complete:
                        self.summary["status"] = "timed_out"
                        raise BenchError("Run duration expired without a completed route; STOP requested.")
                    self.summary["status"] = "completed"
            return self.summary
        except BaseException as error:
            if self.summary["status"] != "timed_out":
                self.summary["status"] = "interrupted" if isinstance(error, KeyboardInterrupt) else "failed"
            self.summary["error"] = str(error) or type(error).__name__
            raise
        finally:
            self.next_heartbeat = None
            if self.summary["start_attempted"]:
                try:
                    self._write("PATH STOP", safety=True)
                    self.summary["stop_sent"] = True
                except BaseException as error:
                    self.summary["stop_error"] = str(error) or type(error).__name__
                    self.summary["status"] = "failed"
            self.summary["elapsed_s"] = round(self.clock()-self.origin, 6)
            if self.latest is not None:
                self.summary["last_telemetry"] = self.latest


def parser():
    result = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    result.add_argument("--port", required=True)
    result.add_argument("--route", type=Path, help="acar-route version1 JSON in metres")
    result.add_argument("--duration", type=float, help="RUN5..180 s, default60; status0.5..180 s, default3")
    result.add_argument("--speed", type=float, default=.08, help="0.02..0.12 m/s")
    result.add_argument("--lookahead", type=float, default=.2, help="0.10..0.50 m")
    result.add_argument("--home-heading", type=float, help="Explicit final return heading in degrees; otherwise use frame.home_heading_deg from the route")
    mode = result.add_mutually_exclusive_group()
    mode.add_argument("--status", action="store_true")
    mode.add_argument("--upload-only", action="store_true")
    result.add_argument("--zero", action="store_true", help="Explicitly redefine navigation zero while stationary")
    result.add_argument("--rebind", action="store_true", help="Explicitly interpret archived coordinates in the current aligned frame; no coordinate transform")
    result.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parents[1]/"captures/pure_pursuit")
    return result


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        route = load_route(args.route) if args.route else None
        options = Options(args.port, route, args.duration if args.duration is not None else (3 if args.status else 60),
                          args.speed, args.lookahead, args.status, args.upload_only, args.zero, args.rebind, args.home_heading).validate()
    except (ValueError, OSError, json.JSONDecodeError) as error:
        parser().error(str(error))
    try:
        import serial
    except ImportError as error:
        raise SystemExit("PySerial is required in the selected Python environment.") from error
    destination = args.output_dir/datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%fZ")
    destination.mkdir(parents=True, exist_ok=False)
    session, failure, result = None, None, 0
    try:
        with (destination/"serial.log").open("w", encoding="utf-8") as journal, serial.Serial(options.port, BAUD, timeout=.02, write_timeout=.1, bytesize=8, parity="N", stopbits=1) as port:
            port.reset_input_buffer()
            session = PurePursuitBench(port, options, journal=journal.write)
            session.run()
    except KeyboardInterrupt:
        failure, result = "Interrupted; STOP attempted after any START.", 130
    except Exception as error:
        failure, result = str(error), 1
    finally:
        summary = session.summary if session else {"status": "failed", "error": failure, "start_attempted": False}
        if summary.get("stop_error"):
            result = 1
        (destination/"summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")
        if session and session.route:
            (destination/"route.json").write_text(json.dumps(session.route, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")
        if session and session.rows:
            with (destination/"telemetry.csv").open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=("host_elapsed_s", "source_lag_ms", *FIELDS))
                writer.writeheader()
                writer.writerows(session.rows)
    print(f"Pure Pursuit bench: {summary['status']}. Saved to {destination}")
    if failure:
        print(failure)
    if summary.get("stop_error"):
        print("STOP delivery failed. Verify the vehicle is stopped; the firmware lease must expire.")
    return result


if __name__ == "__main__":
    raise SystemExit(main())
