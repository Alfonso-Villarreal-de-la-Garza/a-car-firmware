import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1]/"tools/pure_pursuit_bench.py"
spec = importlib.util.spec_from_file_location("pure_pursuit_bench", MODULE)
bench = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = bench
spec.loader.exec_module(bench)


def route(origin=None):
    frame = {"id": "local-map", "units": "m", "origin": "start", "home_heading_deg": 0}
    if origin:
        frame["pose_origin"] = origin
    return {"schema": "acar-route", "version": 1, "name": "Bench straight", "frame": frame,
            "points": [{"x": 0, "y": 0}, {"x": 1, "y": 0}]}


class Clock:
    def __init__(self): self.now = 0.0
    def __call__(self): return self.now


class FakeSerial:
    def __init__(self, clock, *, identity=True, missing_ack=None, complete_after=.4,
                 active_fault=None, epoch_change=False, revision_change=False,
                 no_active_telemetry=False, replay=False, interrupt=False, read_failure=False,
                 imu_valid=True, persistent_fault=0):
        self.clock = clock
        self.commands, self.responses, self.command_times = [], [], []
        self.missing_ack, self.complete_after = missing_ack, complete_after
        self.active_fault, self.epoch_change, self.revision_change = active_fault, epoch_change, revision_change
        self.no_active_telemetry, self.replay = no_active_telemetry, replay
        self.interrupt, self.read_failure = interrupt, read_failure
        self.imu_valid, self.persistent_fault = imu_valid, persistent_fault
        self.started = self.running = False
        self.start_time = None
        self.seq = 0
        self.boot, self.frame, self.revision = 7, 1, 3
        self.points = []
        self.speed, self.lookahead, self.home_heading = .08, .2, 0.0
        self.frozen = None
        self.completed = False
        if identity is True:
            self.responses.append(b"identity profile=4DRV8874_PURE_PURSUIT_BENCH target=pure-pursuit-bench source_sha256=test\r\n")
        elif identity:
            self.responses.append(b"identity profile=4DRV8874_HEADING_BENCH target=heading-bench\r\n")

    def write(self, data):
        command = data.decode().strip()
        self.commands.append(command)
        self.command_times.append(self.clock())
        if command == "PATH CLEAR":
            self.points = []
            self.revision += 1
            self.completed = False
        elif command.startswith("PATH ADD "):
            self.points.append(tuple(float(x) for x in command.split()[2:]))
            self.revision += 1
        elif command.startswith("PATH CFG "):
            self.speed, self.lookahead = [float(x) for x in command.split()[2:]]
            self.revision += 1
        elif command.startswith("PATH HOME "):
            self.home_heading = float(command.split()[2])
            self.revision += 1
        elif command == "PATH ZERO":
            self.frame += 1
            self.revision += 1
            self.points = []
        elif command == "PATH START":
            self.started = self.running = True
            self.start_time = self.clock()
        elif command in ("STOP", "PATH STOP"):
            self.running = False
        if not (self.missing_ack and command.startswith(self.missing_ack)):
            self.responses.append(b"ack OK\r\n")
        return len(data)

    def telemetry(self):
        self.seq += 1
        state = 1 if self.running else 3
        if self.running and self.complete_after is not None and self.clock()-self.start_time >= self.complete_after:
            state = 2
            self.completed = True
        if self.running and self.active_fault:
            state = 4
        return {"t": int(self.clock()*1000), "seq": self.seq, "boot_id": self.boot+(1 if self.started and self.epoch_change else 0),
                "frame_seq": self.frame, "route_revision": self.revision+(1 if self.started and self.revision_change else 0),
                "state": state, "reason": 5 if state == 4 else 0, "valid": int(self.imu_valid), "enabled": int(self.running),
                "faults": self.persistent_fault or (4 if state == 4 else 0), "point_count": len(self.points), "segment_index": 0,
                "x_m": .97 if state == 2 else 0, "y_m": 0, "yaw_deg": 0, "speed_mps": self.speed if state == 1 else 0,
                "turn_rad_s": 0, "lookahead_x_m": .2, "lookahead_y_m": 0, "curvature_inv_m": 0, "cross_track_m": 0,
                "progress_m": .97 if state == 2 else 0, "remaining_m": .03 if state == 2 else 1, "goal_distance_m": .03 if state == 2 else 1,
                "left_rpm": 0, "right_rpm": 0, "speed_set_mps": self.speed, "lookahead_m": self.lookahead,
                "phase": 5 if state == 2 else 1 if state == 1 else 0, "home_heading_deg": self.home_heading}

    def readline(self):
        self.clock.now += .02
        if self.started and self.interrupt:
            self.interrupt = False
            raise KeyboardInterrupt()
        if self.started and self.read_failure:
            self.read_failure = False
            raise OSError("USB disconnected")
        if self.responses:
            return self.responses.pop(0)
        if self.started and self.no_active_telemetry:
            return b""
        value = self.telemetry()
        if self.started and self.replay:
            if self.frozen is None:
                self.frozen = value
            value = self.frozen
        return ("path "+" ".join(f"{key}={value[key]}" for key in bench.FIELDS)+"\r\n").encode()


class PurePursuitTests(unittest.TestCase):
    def session(self, serial_options=None, **options):
        clock = Clock()
        serial = FakeSerial(clock, **(serial_options or {}))
        config = {"port": "FAKE", "route": route(), "duration": 5, **options}
        return bench.PurePursuitBench(serial, bench.Options(**config), clock=clock), serial

    def test_route_geometry_bounds_before_any_port_access(self):
        valid = route()
        bench.validate_route(valid)
        changed = copy.deepcopy(valid)
        changes = []
        for coordinates in ((True, 0), (float("nan"), 0), (0, float("inf")), (3.01, 0)):
            item = copy.deepcopy(valid);item["points"][1] = dict(zip(("x", "y"), coordinates));changes.append(item)
        for points in ([], [{"x": 0, "y": 0}], [{"x": 0, "y": 0}, {"x": 0, "y": 0}],
                       [{"x": 0, "y": 0}, {"x": .05, "y": 0}], [{"x": -3, "y": 0}, {"x": 3, "y": 0}]):
            item = copy.deepcopy(valid);item["points"] = points;changes.append(item)
        changed["points"] = [{"x": i*.03, "y": 0} for i in range(33)];changes.append(changed)
        for item in changes:
            with self.subTest(item=item), self.assertRaises(ValueError): bench.validate_route(item)
        for key, value in (("schema", "wrong"), ("version", True), ("name", "")):
            item = copy.deepcopy(valid);item[key] = value
            with self.assertRaises(ValueError): bench.validate_route(item)
        for config in ({"speed": .121}, {"lookahead": .09}, {"duration": 4.9}, {"duration": 180.1}, {"speed": float("nan")}):
            with self.subTest(config=config), self.assertRaises(ValueError): bench.Options("FAKE", route(), **config).validate()

    def test_route_file_rejects_duplicate_fields_and_oversized_json(self):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder)/"route.json"
            file.write_text('{"schema":"acar-route","schema":"other"}')
            with self.assertRaisesRegex(ValueError, "Duplicate"): bench.load_route(file)
            file.write_text(" "*(256*1024+1))
            with self.assertRaisesRegex(ValueError, "256 KiB"): bench.load_route(file)
            file.write_text(json.dumps(route()))
            self.assertEqual(len(bench.load_route(file)["points"]), 2)

    def test_wrong_or_missing_identity_never_sends_commands(self):
        for identity in (False, "wrong"):
            session, serial = self.session({"identity": identity})
            with self.subTest(identity=identity), self.assertRaises(bench.BenchError): session.run()
            self.assertEqual(serial.commands, [])

    def test_status_is_strictly_read_only(self):
        session, serial = self.session(route=None, status=True, duration=.5)
        self.assertEqual(session.run()["status"], "status_captured")
        self.assertEqual(serial.commands, ["PATH STATUS"])
        for options in ({"route": route()}, {"zero": True}, {"rebind": True}, {"upload_only": True}):
            with self.subTest(options=options), self.assertRaises(ValueError): bench.Options("FAKE", status=True, **options).validate()

    def test_upload_only_never_starts_or_heartbeats(self):
        session, serial = self.session(upload_only=True)
        self.assertEqual(session.run()["status"], "uploaded_not_started")
        self.assertEqual(serial.commands[:2], ["PATH STATUS", "STOP"])
        self.assertIn("PATH ADD 1 0", serial.commands)
        self.assertNotIn("PATH START", serial.commands)
        self.assertNotIn("PATH HB", serial.commands)
        self.assertGreaterEqual(serial.command_times[2]-serial.command_times[1], .65)

    def test_misaligned_start_or_wrong_start_position_never_uploads(self):
        session, serial = self.session()
        original = serial.telemetry
        def telemetry():
            value = original();value["yaw_deg"] = 90
            return value
        serial.telemetry = telemetry
        with self.assertRaisesRegex(bench.BenchError, "Initial heading"): session.run()
        self.assertNotIn("PATH CLEAR", serial.commands)
        session, serial = self.session()
        original = serial.telemetry
        def telemetry():
            value = original();value["x_m"] = .2
            return value
        serial.telemetry = telemetry
        with self.assertRaisesRegex(bench.BenchError, "First waypoint"): session.run()
        self.assertNotIn("PATH START", serial.commands)

    def test_run_uploads_then_confirms_goal_and_stops(self):
        session, serial = self.session()
        summary = session.run()
        self.assertEqual(summary["status"], "completed")
        self.assertTrue(summary["running_confirmed"] and summary["goal_complete"])
        self.assertGreater(summary["heartbeat_count"], 0)
        self.assertTrue(summary["stop_sent"])
        self.assertEqual(serial.commands[-1], "PATH STOP")
        self.assertNotIn("PATH ZERO", serial.commands)
        self.assertLess(serial.commands.index("PATH CFG 0.08 0.2"), serial.commands.index("PATH START"))
        self.assertLess(serial.commands.index("PATH HOME 0"), serial.commands.index("PATH START"))

    def test_return_heading_is_explicit_and_complete_requires_final_alignment(self):
        missing = route(); del missing["frame"]["home_heading_deg"]
        with self.assertRaisesRegex(ValueError, "--home-heading"):
            bench.Options("FAKE", missing).validate()
        session, serial = self.session(route=missing, home_heading=-45)
        self.assertEqual(session.run()["status"], "completed")
        self.assertIn("PATH HOME -45", serial.commands)
        session, serial = self.session()
        original = serial.telemetry
        def telemetry():
            value = original()
            if value["state"] == 2: value["phase"] = 1
            return value
        serial.telemetry = telemetry
        with self.assertRaisesRegex(bench.BenchError, "final return/alignment"):
            session.run()
        self.assertFalse(session.summary["goal_complete"])
        self.assertEqual(serial.commands[-1], "PATH STOP")

    def test_round_trip_runtime_guard_uses_both_legs_and_margin(self):
        long = route(); long["points"] = [{"x": -2, "y": 0}, {"x": 2, "y": 0}]
        with self.assertRaisesRegex(ValueError, "round trip"):
            bench.Options("FAKE", long, speed=.02).validate()
        self.assertEqual(bench.Options("FAKE", long, speed=.08, duration=180).validate().duration, 180)

    def test_archived_origin_requires_explicit_rebind_before_upload(self):
        old = route({"boot_id": 6, "frame_seq": 1})
        session, serial = self.session(route=old)
        with self.assertRaisesRegex(bench.BenchError, "--rebind"): session.run()
        self.assertNotIn("PATH CLEAR", serial.commands)
        self.assertNotIn("PATH START", serial.commands)
        session, serial = self.session(route=old, rebind=True)
        self.assertEqual(session.run()["status"], "completed")
        self.assertEqual(session.summary["route_rebound"]["to"], {"boot_id": 7, "frame_seq": 1})

    def test_zero_only_when_explicit_and_new_epoch_confirmed(self):
        session, serial = self.session(zero=True)
        session.run()
        self.assertEqual(session.summary["uploaded_binding"], [7, 2])
        self.assertLess(serial.commands.index("PATH ZERO"), serial.commands.index("PATH CLEAR"))
        self.assertEqual(serial.commands.count("PATH ZERO"), 1)
        session, serial = self.session(zero=True, route=route({"boot_id": 7, "frame_seq": 1}))
        with self.assertRaisesRegex(bench.BenchError, "--rebind"): session.run()
        self.assertNotIn("PATH START", serial.commands)

    def test_upload_ack_loss_never_starts(self):
        session, serial = self.session({"missing_ack": "PATH ADD"})
        with self.assertRaisesRegex(bench.BenchError, "acknowledgement"): session.run()
        self.assertNotIn("PATH START", serial.commands)
        self.assertFalse(session.summary["start_attempted"])

    def test_timeout_is_not_a_completed_route(self):
        session, serial = self.session({"complete_after": None})
        with self.assertRaisesRegex(bench.BenchError, "expired"): session.run()
        self.assertEqual(session.summary["status"], "timed_out")
        self.assertFalse(session.summary["goal_complete"])
        self.assertEqual(serial.commands[-1], "PATH STOP")

    def test_fault_epoch_revision_and_missing_data_stop_without_restart(self):
        for change, pattern in (({"active_fault": True}, "fault"), ({"epoch_change": True}, "boot/frame"),
                                ({"revision_change": True}, "revision"), ({"no_active_telemetry": True}, "600 ms"),
                                ({"replay": True, "complete_after": None}, "600 ms")):
            session, serial = self.session(change)
            with self.subTest(change=change), self.assertRaisesRegex(bench.BenchError, pattern): session.run()
            self.assertEqual(serial.commands[-1], "PATH STOP")
            self.assertEqual(serial.commands.count("PATH START"), 1)

    def test_interrupt_disconnect_and_journal_failure_attempt_stop(self):
        for change, error in (({"interrupt": True}, KeyboardInterrupt), ({"read_failure": True}, OSError)):
            session, serial = self.session(change)
            with self.subTest(change=change), self.assertRaises(error): session.run()
            self.assertEqual(serial.commands[-1], "PATH STOP")
        session, serial = self.session()
        def journal(_):
            if serial.started: raise OSError("Disk full")
        session.journal = journal
        with self.assertRaisesRegex(OSError, "Disk full"): session.run()
        self.assertTrue(session.summary["stop_sent"])
        self.assertEqual(serial.commands[-1], "PATH STOP")

    def test_persistent_fault_or_invalid_pose_does_not_start(self):
        for change in ({"persistent_fault": 4}, {"imu_valid": False}):
            session, serial = self.session(change)
            with self.subTest(change=change), self.assertRaises(bench.BenchError): session.run()
            self.assertNotIn("PATH START", serial.commands)
            self.assertFalse(any("RECOVER" in command for command in serial.commands))

    def test_missing_start_ack_cannot_be_replaced_by_heartbeat_success(self):
        session, serial = self.session({"missing_ack": "PATH START", "complete_after": None})
        original = serial.write
        def write(data):
            count = original(data)
            if serial.started: serial.responses.clear()
            return count
        serial.write = write
        with self.assertRaisesRegex(bench.BenchError, "acknowledgement"): session.run()
        self.assertEqual(serial.commands[-1], "PATH STOP")
        self.assertFalse(session.summary["start_acknowledged"])

    def test_parser_and_time_wrap_replay_rules(self):
        clock = Clock();serial = FakeSerial(clock)
        wire = "path "+" ".join(f"{k}={v}" for k, v in serial.telemetry().items())
        self.assertIsNotNone(bench.parse_path(wire))
        self.assertIsNone(bench.parse_path(wire.replace("x_m=0", "x_m=nan")))
        self.assertIsNone(bench.parse_path(wire.replace("valid=1", "valid=2")))
        self.assertIsNone(bench.parse_path(wire+" valid=1"))
        self.assertTrue(bench.newer(0, 0xffffffff))
        self.assertFalse(bench.newer(2, 2))
        self.assertFalse(bench.newer(1, 2))


if __name__ == "__main__":
    unittest.main()
