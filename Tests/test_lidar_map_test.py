"""Geometry, data separation, and corruption checks for the offline rehearsal."""

import importlib.util
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("lidar_map", ROOT / "tools/build_lidar_map_test.py")
MAP = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MAP)


def cloud(q2=0, index=0):
    ranges = [0] * 180
    ranges[index] = q2
    return {"ranges_q2": ranges}


class OfflineMapTests(unittest.TestCase):
    def test_zero_returns_do_not_clear_space(self):
        grid = MAP.build_grid([cloud()] * 10, half_extent=2)
        self.assertEqual(set(grid["data"]), {-1})

    def test_valid_hit_marks_endpoint_and_traversed_free_space_only(self):
        scan = cloud(4000)
        grid = MAP.build_grid([scan] * 10, half_extent=2)
        x, y = MAP.points_from_cloud(scan)[0]
        end = MAP.cell_for(grid, x, y)
        self.assertEqual(grid["data"][end[1] * grid["width"] + end[0]], 100)
        mid = MAP.cell_for(grid, x / 2, y / 2)
        self.assertEqual(grid["data"][mid[1] * grid["width"] + mid[0]], 0)
        unseen = MAP.cell_for(grid, -0.5, 0.5)
        self.assertEqual(grid["data"][unseen[1] * grid["width"] + unseen[0]], -1)

    def test_units_and_clockwise_sensor_convention(self):
        x, y = MAP.points_from_cloud(cloud(4000))[0]
        self.assertAlmostEqual((x * x + y * y) ** 0.5, 1)
        self.assertGreater(x, 0)
        self.assertGreater(y, .99)
        x90, y90 = MAP.points_from_cloud(cloud(4000, 45))[0]
        self.assertGreater(x90, .99)
        self.assertLess(y90, 0)

    def test_unknown_points_are_not_reported_as_disagreements(self):
        grid = MAP.build_grid([cloud(4000)] * 10, half_extent=2)
        result = MAP.compare_points(grid, [(-1.5, -1.5)])
        self.assertEqual(result["unknown_points"], 1)
        self.assertIsNone(result["within_tolerance_percent_of_known"])
        self.assertEqual(result["overlap_status"], "insufficient_overlap")

    def test_pgm_image_rows_flip_map_y_once(self):
        grid = {"width": 2, "height": 2, "data": [0, 100, -1, 0]}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "map.pgm"
            MAP.save_pgm(grid, path)
            self.assertEqual(path.read_bytes()[-4:], bytes([205, 254, 254, 0]))

    def test_capture_is_temporally_disjoint_and_shift_reduces_support(self):
        raw = (ROOT / "Tests/evidence/lidar_gui_20261126/rx_drain_30s.log").read_bytes()
        scans, checked = MAP.read_clouds(raw)
        self.assertEqual(checked["complete_clouds"], 128)
        reference, holdout = scans[:64], scans[64:]
        self.assertLess(reference[-1]["seq"], holdout[0]["seq"])
        self.assertLess(reference[-1]["time_ms"], holdout[0]["time_ms"])
        grid = MAP.build_grid(reference)
        frozen = grid["data"].copy()
        points = [p for scan in holdout for p in MAP.points_from_cloud(scan)]
        baseline = MAP.compare_points(grid, points)
        shifted = MAP.compare_points(grid, points, dx=.5)
        self.assertGreater(baseline["known_coverage_percent"], 90)
        self.assertLess(shifted["map_support_percent_of_all"], baseline["map_support_percent_of_all"] / 2)
        self.assertEqual(shifted["overlap_status"], "insufficient_overlap")
        self.assertEqual(grid["data"], frozen)

    def test_bad_crc_and_missing_part_are_rejected(self):
        raw = (ROOT / "Tests/evidence/lidar_gui_20261126/rx_drain_30s.log").read_bytes()
        lines = [line for line in raw.splitlines() if line.startswith(b"@L1,")][:3]
        corrupt = lines[0][:-4] + b"0000"
        with self.assertRaises(ValueError):
            MAP.read_clouds(b"\n".join([corrupt] + lines[1:]))
        with self.assertRaises(ValueError):
            MAP.read_clouds(b"\n".join([lines[0], lines[2]]))


if __name__ == "__main__":
    unittest.main()
