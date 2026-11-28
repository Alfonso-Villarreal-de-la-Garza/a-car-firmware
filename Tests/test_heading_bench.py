import importlib.util
from pathlib import Path
import sys
import unittest

MODULE = Path(__file__).resolve().parents[1] / "tools/heading_bench.py"
spec = importlib.util.spec_from_file_location("heading_bench", MODULE)
bench = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = bench
spec.loader.exec_module(bench)


class Clock:
    def __init__(self): self.now = 0.0
    def __call__(self): return self.now


class FakeSerial:
    def __init__(self, clock, identity=True, missing_ack=None, interrupt=False, read_failure=False,
                 auto_telemetry=True, faults=0, idle_state=3):
        self.clock = clock
        self.commands = []
        self.responses = []
        self.missing_ack = missing_ack
        self.interrupt = interrupt
        self.read_failure = read_failure
        self.started = False
        self.running = False
        self.auto_telemetry = auto_telemetry
        self.faults = faults
        self.idle_state = idle_state
        self.command_times = []
        if identity is True:
            self.responses.append(b"identity t=1 profile=4DRV8874_HEADING_BENCH target=heading-bench\r\n")
        elif identity:
            self.responses.append(b"identity profile=4DRV8874_AUTONOMOUS_IMU target=autonomous-imu\r\n")

    def write(self, data):
        command = data.decode().strip()
        self.commands.append(command)
        self.command_times.append(self.clock())
        if command.startswith("ANGLE START"):
            self.started = True
            self.running = True
        if command in ("STOP", "ANGLE STOP"):
            self.running = False
        if not (self.missing_ack and command.startswith(self.missing_ack)):
            self.responses.append(b"ack OK\r\n")
        return len(data)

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
        if self.auto_telemetry:
            return (f"angle t={int(self.clock()*1000)} target_deg=15 yaw_deg=1 error_deg=14 rate_dps=0 "
                    f"turn_rad_s=0 integral_rad_s=0 kp=1.5 ki=0 kd=.15 "
                    f"state={1 if self.running else self.idle_state} reason=0 holding=0 valid=1 "
                    f"enabled={int(self.running)} faults={self.faults}\r\n").encode()
        return b""


class HeadingBenchTests(unittest.TestCase):
    def session(self, **changes):
        clock = Clock()
        serial = FakeSerial(clock)
        options = bench.Options(port="FAKE", target=15, duration=.5, **changes)
        return bench.HeadingBench(serial, options, clock=clock), serial

    def test_bounds_before_port_use(self):
        for target in (None, float("nan"), float("inf"), -180.1, 180.1):
            with self.subTest(target=target), self.assertRaises(ValueError):
                bench.Options("FAKE", target=target).validate()
        for duration in (.49, 20.01, float("nan")):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                bench.Options("FAKE", target=0, duration=duration).validate()
        for changes in ({"kp": 0}, {"kp": 10.1}, {"ki": -1}, {"kd": 3.1}, {"ki": float("inf")}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                bench.Options("FAKE", target=0, **changes).validate()
        bench.Options("FAKE", target=-180, kp=.001, ki=3, kd=3).validate()

    def test_wrong_identity_never_sends_motion_or_config(self):
        clock = Clock()
        serial = FakeSerial(clock, identity="wrong")
        session = bench.HeadingBench(serial, bench.Options("FAKE", target=15, zero=True, kp=1), clock=clock)
        with self.assertRaisesRegex(bench.BenchError, "Wrong firmware"):
            session.run()
        self.assertEqual(serial.commands, [])
        self.assertFalse(session.summary["start_attempted"])

    def test_missing_identity_times_out_without_commands(self):
        clock = Clock()
        serial = FakeSerial(clock, identity=False)
        session = bench.HeadingBench(serial, bench.Options("FAKE", target=15), clock=clock)
        with self.assertRaisesRegex(bench.BenchError, "No heading-bench identity"):
            session.run()
        self.assertGreaterEqual(clock.now, 3)
        self.assertEqual(serial.commands, [])

    def test_run_keeps_existing_zero_heartbeats_then_stops(self):
        session, serial = self.session()
        summary = session.run()
        self.assertEqual(summary["status"], "completed")
        self.assertEqual(serial.commands[0:3], ["ANGLE STATUS", "STOP", "ANGLE START 15"])
        self.assertGreaterEqual(serial.command_times[2] - serial.command_times[1], .65)
        self.assertTrue(summary["prep_stop_ack"])
        self.assertGreaterEqual(summary["prep_wait_s"], .65)
        self.assertNotIn("ANGLE ZERO", serial.commands)
        self.assertTrue(all(not c.startswith("ANGLE PID") for c in serial.commands))
        self.assertGreaterEqual(summary["heartbeat_count"], 3)
        self.assertEqual(serial.commands[-1], "ANGLE STOP")
        self.assertTrue(summary["stop_sent"])

    def test_zero_and_gains_are_explicit_and_precede_start(self):
        session, serial = self.session(zero=True, kp=2, ki=.1, kd=.2)
        session.run()
        self.assertEqual(serial.commands[:5], ["ANGLE STATUS", "STOP", "ANGLE PID 2 0.1 0.2", "ANGLE ZERO", "ANGLE START 15"])
        self.assertGreaterEqual(serial.command_times[2] - serial.command_times[1], .65)
        self.assertEqual(serial.commands[-1], "ANGLE STOP")

    def test_status_never_sends_motion_or_stop(self):
        clock = Clock()
        serial = FakeSerial(clock)
        session = bench.HeadingBench(serial, bench.Options("FAKE", status=True, duration=.5), clock=clock)
        self.assertEqual(session.run()["status"], "completed")
        self.assertEqual(serial.commands, ["ANGLE STATUS"])
        self.assertFalse(session.summary["prep_stop_ack"])
        for change in ({"target": 0}, {"zero": True}, {"kp": 1}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                bench.Options("FAKE", status=True, **change).validate()

    def test_timeout_after_start_attempt_still_sends_stop(self):
        clock = Clock()
        serial = FakeSerial(clock, missing_ack="ANGLE START")
        # Disable every ACK while running so a heartbeat cannot masquerade as
        # START's acknowledgement in this deliberately missing-response case.
        original_write = serial.write
        def write(data):
            result = original_write(data)
            if serial.started: serial.responses.clear()
            return result
        serial.write = write
        session = bench.HeadingBench(serial, bench.Options("FAKE", target=15, duration=.5), clock=clock)
        with self.assertRaisesRegex(bench.BenchError, "acknowledgement"):
            session.run()
        self.assertEqual(serial.commands[-1], "ANGLE STOP")
        self.assertTrue(session.summary["stop_sent"])

    def test_interrupt_and_usb_error_attempt_stop(self):
        for key, error in (("interrupt", KeyboardInterrupt), ("read_failure", OSError)):
            clock = Clock()
            serial = FakeSerial(clock, **{key: True})
            session = bench.HeadingBench(serial, bench.Options("FAKE", target=15), clock=clock)
            with self.subTest(key=key), self.assertRaises(error):
                session.run()
            self.assertEqual(serial.commands[-1], "ANGLE STOP")
            self.assertTrue(session.summary["stop_sent"])

    def test_telemetry_accepts_finite_schema_only(self):
        line = "angle t=10 target_deg=15 yaw_deg=1 error_deg=14 rate_dps=2 turn_rad_s=.4 integral_rad_s=0 kp=1.5 ki=0 kd=.15 state=1 reason=0 holding=0 valid=1 enabled=1 faults=0"
        self.assertEqual(bench.parse_angle(line)["error_deg"], 14)
        self.assertIsNone(bench.parse_angle(line.replace("yaw_deg=1", "yaw_deg=nan")))
        self.assertIsNone(bench.parse_angle(line.replace("valid=1", "valid=2")))
        self.assertIsNone(bench.parse_angle(line.replace("t=10", "t=1.1")))
        self.assertIsNone(bench.parse_angle("angle t=10"))

    def test_identity_is_reassembled_across_serial_timeouts(self):
        clock = Clock()
        serial = FakeSerial(clock, identity=False)
        serial.responses = [b"identity profile=4DRV8874_", b"HEADING_BENCH target=head", b"ing-bench\r\n"]
        session = bench.HeadingBench(serial, bench.Options("FAKE", status=True, duration=.5), clock=clock)
        self.assertEqual(session.run()["status"], "completed")
        self.assertEqual(serial.commands, ["ANGLE STATUS"])

    def test_journal_failure_does_not_prevent_stop(self):
        clock = Clock()
        serial = FakeSerial(clock)
        def journal(_):
            if serial.started:
                raise OSError("Disk full")
        session = bench.HeadingBench(serial, bench.Options("FAKE", target=15, duration=.5), clock=clock, journal=journal)
        with self.assertRaisesRegex(OSError, "Disk full"):
            session.run()
        self.assertEqual(serial.commands[-1], "ANGLE STOP")
        self.assertTrue(session.summary["stop_sent"])

    def test_persistent_fault_after_preparation_never_starts_or_recovers(self):
        for faults, state in ((4, 3), (0, 4)):
            clock = Clock()
            serial = FakeSerial(clock, faults=faults, idle_state=state)
            session = bench.HeadingBench(serial, bench.Options("FAKE", target=15, zero=True, kp=2), clock=clock)
            with self.subTest(faults=faults, state=state), self.assertRaisesRegex(bench.BenchError, "Persistent"):
                session.run()
            self.assertEqual(serial.commands, ["ANGLE STATUS", "STOP"])
            self.assertTrue(session.summary["prep_stop_ack"])
            self.assertGreaterEqual(session.summary["prep_wait_s"], .65)
            self.assertFalse(session.summary["start_attempted"])

    def test_preparation_requires_stop_ack_and_new_telemetry(self):
        for options, pattern in (({"missing_ack": "STOP"}, "acknowledgement"),
                                 ({"auto_telemetry": False}, "No angular telemetry")):
            clock = Clock()
            serial = FakeSerial(clock, **options)
            session = bench.HeadingBench(serial, bench.Options("FAKE", target=15), clock=clock)
            with self.subTest(options=options), self.assertRaisesRegex(bench.BenchError, pattern):
                session.run()
            self.assertEqual(serial.commands, ["ANGLE STATUS", "STOP"])
            self.assertFalse(session.summary["start_attempted"])


if __name__ == "__main__":
    unittest.main()
