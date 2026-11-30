"""Check candidate feature selection without a compiler, MCU or filesystem build."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("lidar_build_options", ROOT / "tools/build_firmware.py")
BUILD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BUILD)


class LidarBuildOptionsTests(unittest.TestCase):
    def test_candidate_has_sensing_and_fusion_without_diagnostic_or_bench_policy(self):
        self.assertEqual(BUILD.target_defines("autonomous-lidar"), [
            "-DACAR_MANUAL_DRIVE", "-DACAR_BMI088", "-DACAR_AUTONOMY",
            "-DACAR_LIDAR_C1", "-DACAR_LIDAR_TIMED_STREAM"])

    def test_diagnostic_explicitly_keeps_motor_lock_and_legacy_stream(self):
        self.assertEqual(BUILD.target_defines("lidar-diagnostic"), [
            "-DACAR_MANUAL_DRIVE", "-DACAR_BMI088", "-DACAR_LIDAR_C1",
            "-DACAR_LIDAR_DIAGNOSTIC"])

    def test_existing_profiles_keep_their_exact_defines(self):
        expected = {
            "encoder-bench": [], "motor-control": [],
            "manual-control": ["-DACAR_MANUAL_DRIVE"],
            "manual-imu": ["-DACAR_MANUAL_DRIVE", "-DACAR_BMI088"],
            "autonomous-imu": ["-DACAR_MANUAL_DRIVE", "-DACAR_BMI088", "-DACAR_AUTONOMY"],
            "heading-bench": ["-DACAR_MANUAL_DRIVE", "-DACAR_BMI088", "-DACAR_AUTONOMY", "-DACAR_HEADING_BENCH", "-u", "_printf_float"],
            "pure-pursuit-bench": ["-DACAR_MANUAL_DRIVE", "-DACAR_BMI088", "-DACAR_AUTONOMY", "-DACAR_HEADING_BENCH", "-u", "_printf_float", "-DACAR_PATH_BENCH"],
            "drv8871-bench": ["-DACAR_DRV8871_BENCH"],
            "drv8871-three": ["-DACAR_DRV8871_THREE"],
            "drv8871-rear-pair": ["-DACAR_DRV8871_REAR_PAIR"],
        }
        for target, flags in expected.items():
            with self.subTest(target=target):
                self.assertEqual(BUILD.target_defines(target), flags)

    def test_unknown_target_is_rejected(self):
        with self.assertRaises(ValueError):
            BUILD.target_defines("autonomous-lidar-typo")


if __name__ == "__main__":
    unittest.main()
