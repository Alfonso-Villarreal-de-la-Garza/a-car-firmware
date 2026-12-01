"""Offline tests: no serial device or radio is opened."""
import importlib.util
import json
from pathlib import Path
import unittest


SOURCE = Path(__file__).resolve().parents[1] / "tools/capture_espnow_receiver.py"
SPEC = importlib.util.spec_from_file_location("capture_espnow_receiver", SOURCE)
CAPTURE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CAPTURE)


def envelope(sequence=1):
    return {"bridge": "espnow", "receiver_session": 123, "publication_sequence": sequence,
            "transport_age_ms": 231, "snapshot": {"schema": 1, "session": 456,
            "sequence": sequence, "age_ms": 37, "label": "señal"}}


def wire(sequence=1):
    return json.dumps(envelope(sequence), ensure_ascii=False).encode() + b"\r\n"


class ReaderTests(unittest.TestCase):
    def test_split_utf8_and_crlf_preserve_raw_offsets_and_completion_times(self):
        raw = b"gateway test\n" + wire(1) + wire(2) + b'{"partial":'
        split = raw.index("ñ".encode()) + 1
        end_first = raw.index(b"\n", 14)
        cuts = [split, end_first, end_first + 1, len(raw)]
        chunks = []
        start = 0
        for index, end in enumerate(cuts):
            chunks.append((raw[start:end], 20.0 * (index + 1)))
            start = end
        captured, report = CAPTURE.build_report(chunks, {"capture_elapsed_ms": 81}, "fake.log")
        self.assertEqual(captured, raw)
        self.assertEqual(report["complete_line_count"], 3)
        self.assertEqual(report["partial_tail_bytes"], len(b'{"partial":'))
        self.assertEqual(report["frames"], 2)
        first, second = report["host_arrivals"]
        self.assertEqual(first["host_read_complete_ms"], 60)
        self.assertEqual(first["read_bucket"], 3)
        self.assertEqual(first["byte_start"], len(b"gateway test\n"))
        self.assertEqual(first["line_bytes"], len(wire(1)))
        self.assertEqual(second["byte_start"], first["newline_byte_offset"] + 1)
        for arrival in report["host_arrivals"]:
            self.assertEqual(raw[arrival["newline_byte_offset"]], 10)
            parsed = json.loads(raw[arrival["byte_start"]:arrival["newline_byte_offset"]])
            self.assertEqual(arrival["source_age_ms"], parsed["snapshot"]["age_ms"])
            self.assertEqual(arrival["snapshot_sequence"], parsed["snapshot"]["sequence"])
        self.assertEqual(second["gap_ms"], 20)

    def test_multiple_lines_one_read_share_bucket_not_invented_timing(self):
        _, report = CAPTURE.build_report([(wire(1) + wire(2), 42.5)], {}, "fake.log")
        self.assertEqual([a["host_read_complete_ms"] for a in report["host_arrivals"]], [42.5, 42.5])
        self.assertEqual([a["read_bucket"] for a in report["host_arrivals"]], [1, 1])
        self.assertEqual(report["host_arrivals"][1]["gap_ms"], 0)

    def test_persisted_read_buckets_cover_all_raw_bytes_including_lidar(self):
        lidar = json.dumps({"bridge": "espnow-lidar", "receiver_session": 123,
                            "lidar": {"kind": "scan"}}).encode() + b"\n"
        first = wire(1) + lidar[:20]
        second = lidar[20:] + wire(2) + b"partial"
        raw, report = CAPTURE.build_report([(first, 20), (second, 40)], {}, "fake.log")
        self.assertEqual(raw, first + second)
        self.assertEqual(report["frames"], 2)
        self.assertEqual(report["lidar_json_lines"], 1)
        self.assertEqual(report["invalid_json_lines"], 0)
        self.assertEqual(report["read_buckets"], [
            {"bucket": 1, "byte_start": 0, "end_exclusive": len(first), "host_read_complete_ms": 20},
            {"bucket": 2, "byte_start": len(first), "end_exclusive": len(raw), "host_read_complete_ms": 40},
        ])
        # The legacy core-only arrival metrics are deliberately unchanged.
        self.assertEqual(len(report["host_arrivals"]), 2)
        self.assertEqual(report["host_arrivals"][1]["gap_ms"], 20)

    def test_invalid_and_partial_lines_do_not_gain_arrivals(self):
        data = b'{bad}\n{"bridge":"other"}\nplain\n' + wire(3)[:-1]
        _, report = CAPTURE.build_report([(data, 10)], {}, "fake.log")
        self.assertEqual(report["invalid_json_lines"], 2)
        self.assertEqual(report["frames"], 0)
        self.assertEqual(report["host_arrivals"], [])
        self.assertEqual(report["partial_tail_bytes"], len(wire(3)) - 1)

    def test_fake_serial_uses_only_open_read_close_and_freezes_window(self):
        state = {"time": 0.0}
        class FakeSerial:
            def __init__(self, **options):
                self.options = options
                self.opened = self.closed = False
                self.calls = 0
            def open(self):
                self.opened = True
                self.assert_settings = (self.port, self.dtr, self.rts)
            def read(self, size):
                self.calls += 1
                state["time"] += .020
                return wire(self.calls) if self.calls <= 2 else b""
            def close(self):
                self.closed = True
                state["time"] += 10  # Closing time must not inflate capture duration.
        created = []
        def factory(**options):
            stream = FakeSerial(**options)
            created.append(stream)
            return stream
        chunks, metadata = CAPTURE.capture("COM99", 1, serial_factory=factory,
                                           clock=lambda: state["time"], utc_clock=lambda: "testUTC")
        stream = created[0]
        self.assertTrue(stream.opened and stream.closed)
        self.assertEqual(stream.assert_settings, ("COM99", False, False))
        self.assertEqual(stream.options["baudrate"], 230400)
        self.assertEqual(stream.options["timeout"], .020)
        self.assertFalse(stream.options["xonxoff"] or stream.options["rtscts"] or stream.options["dsrdtr"])
        self.assertGreaterEqual(metadata["capture_elapsed_ms"], 1000)
        self.assertLess(metadata["capture_elapsed_ms"], 1021)
        self.assertEqual(metadata["commands_sent"], [])
        self.assertFalse(metadata["reset_requested"])
        self.assertEqual(len(chunks), 2)
        self.assertIsNone(metadata["failure"])

    def test_read_error_retains_partial_capture_and_closes(self):
        state = {"time": 0.0, "closed": False}
        class FailingSerial:
            def __init__(self, **options):
                self.calls = 0
            def open(self):
                pass
            def read(self, size):
                self.calls += 1
                state["time"] += .020
                if self.calls == 2:
                    raise OSError("disconnected")
                return wire(1)
            def close(self):
                state["closed"] = True
        chunks, metadata = CAPTURE.capture("COM99", 1, serial_factory=FailingSerial,
                                           clock=lambda: state["time"], utc_clock=lambda: "testUTC")
        self.assertTrue(state["closed"])
        self.assertEqual(len(chunks), 1)
        self.assertEqual(metadata["failure"], "OSError: disconnected")
        self.assertEqual(metadata["capture_elapsed_ms"], 40)

    def test_duration_bounds_fail_before_serial_creation(self):
        for seconds in (0, 181, float("nan")):
            with self.assertRaises(ValueError):
                CAPTURE.capture("COM99", seconds, serial_factory=lambda **_: self.fail("opened"))


if __name__ == "__main__":
    unittest.main()
