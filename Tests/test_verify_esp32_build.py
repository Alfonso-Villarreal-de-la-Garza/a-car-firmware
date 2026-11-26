"""Synthetic local fixtures only: no devices, ports or flashing tools."""

import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest import mock


SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "verify_esp32_build.py"
SPEC = importlib.util.spec_from_file_location("verify_esp32_build", SCRIPT)
VERIFY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(VERIFY)


def image(size=2000, **changes):
    data = bytearray(size)
    data[0] = changes.get("magic", 0xE9)
    data[3] = changes.get("size_byte", 0x3F)
    struct.pack_into("<H", data, 12, changes.get("chip", 0))
    return bytes(data)


def partitions(entries=None, *, checksum=True):
    entries = entries or [("nvs", 1, 2, 0x9000, 0x5000),
                          ("otadata", 1, 0, 0xE000, 0x2000),
                          ("app0", 0, 0x10, 0x10000, 0x300000),
                          ("spiffs", 1, 0x82, 0x310000, 0xE0000)]
    data = b"".join(struct.pack("<HBBII16sI", 0x50AA, kind, subtype, offset, size,
                               name.encode("ascii"), 0) for name, kind, subtype, offset, size in entries)
    if checksum:
        data += b"\xeb\xeb" + b"\xff" * 14 + hashlib.md5(data).digest()
    return data.ljust(3072, b"\xff")


class Esp32PreflightTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.build = self.root / "build"
        self.build.mkdir()
        self.source = self.root / "esp32/manual_drive/source.cpp"
        self.source.parent.mkdir(parents=True)
        self.source.write_bytes(b"int main() { return 0; }\n")
        self.sdk = self.root / "boot_app0.bin"
        self.sdk.write_bytes(b"\xff" * 8192)
        self.metadata = {"source_pre_post_verified": True, "flash_size": "8MB", "build_partitions": "huge_app",
                         "fqbn": "esp32-bluepad32:esp32:esp32:FlashSize=8M,PartitionScheme=huge_app",
                         "source_files_sha256": {"esp32/manual_drive/source.cpp": VERIFY.sha256_file(self.source)},
                         "sdk_boot_app0_sha256": VERIFY.sha256_file(self.sdk), "sdk_boot_app0_bytes": 8192,
                         "binaries_sha256": {}}
        self.binary("manual_drive.ino.bootloader.bin", image())
        self.binary("manual_drive.ino.partitions.bin", partitions())
        self.binary("manual_drive.ino.bin", image(6000))

    def binary(self, name, data):
        (self.build / name).write_bytes(data)
        self.metadata["binaries_sha256"][name] = hashlib.sha256(data).hexdigest()

    def test_radio_build_ignores_uncompiled_gui_but_wifi_still_requires_it(self):
        self.metadata["telemetry_transport"] = "espnow"
        (self.source.parent / "GuiAssets.h").write_text("old GUI", encoding="utf-8")
        (self.source.parent / "gui_assets.json").write_text("{}", encoding="utf-8")
        public = self.root / "telemetry_hub/public"
        public.mkdir(parents=True)
        (public / "app.js").write_text("offline dashboard", encoding="utf-8")
        self.assertTrue(self.verify()["verified"])
        (public / "app.js").write_text("edited independently", encoding="utf-8")
        self.assertTrue(self.verify()["verified"])
        self.metadata["telemetry_transport"] = "wifi"
        with self.assertRaisesRegex(VERIFY.PreflightError, "source inventory changed"):
            self.verify()

    def verify(self):
        (self.build / "build_info.json").write_text(json.dumps(self.metadata), encoding="utf-8-sig")
        return VERIFY.verify_build(self.build, self.sdk, self.root)

    def test_valid_four_region_plan_is_aligned_and_preserves_exact_nvs(self):
        result = self.verify()
        self.assertTrue(result["verified"])
        self.assertEqual([item["address"] for item in result["regions"]], ["0x1000", "0x8000", "0xe000", "0x10000"])
        self.assertEqual(result["source_file_count"], 1)
        self.assertTrue(result["nvs_preserved"])
        self.assertFalse(result["ports_opened"] or result["hardware_access"] or result["upload_attempted"])
        for region in result["regions"]:
            start, end = int(region["erase_start"], 16), int(region["erase_end_exclusive"], 16)
            self.assertEqual(start % 4096, 0)
            self.assertEqual(end % 4096, 0)
            self.assertTrue(end <= 0x9000 or start >= 0xE000)
        self.assertNotIn("source.cpp", json.dumps(result))

    def test_source_and_binary_tampering_are_rejected(self):
        self.source.write_bytes(b"changed")
        with self.assertRaisesRegex(VERIFY.PreflightError, "Source hash mismatch"):
            self.verify()
        self.metadata["source_files_sha256"]["esp32/manual_drive/source.cpp"] = VERIFY.sha256_file(self.source)
        (self.build / "manual_drive.ino.bin").write_bytes(image(7000))
        with self.assertRaisesRegex(VERIFY.PreflightError, "Binary hash mismatch"):
            self.verify()

    def test_missing_or_malformed_required_metadata_fails_closed(self):
        original = dict(self.metadata)
        for key, bad in [("source_pre_post_verified", False), ("source_pre_post_verified", 1),
                         ("flash_size", "4MB"), ("fqbn", "esp32:esp32:esp32s3:FlashSize=8M"),
                         ("source_files_sha256", {}), ("sdk_boot_app0_bytes", True),
                         ("sdk_boot_app0_sha256", None), ("binaries_sha256", {})]:
            with self.subTest(key=key, bad=bad):
                self.metadata = {**original, key: bad}
                with self.assertRaises(VERIFY.PreflightError):
                    self.verify()
        for key in original:
            with self.subTest(missing=key):
                self.metadata = dict(original)
                del self.metadata[key]
                with self.assertRaises(VERIFY.PreflightError):
                    self.verify()

    def test_absolute_parent_drive_and_ambiguous_source_keys_are_rejected(self):
        for key in ["../source.cpp", "/source.cpp", "C:/source.cpp", "C:source.cpp", "a/../source.cpp",
                    "./source.cpp", "a//source.cpp", "a\\source.cpp", "\\\\server\\source.cpp", "source.cpp\0"]:
            with self.subTest(key=key):
                self.metadata["source_files_sha256"] = {key: VERIFY.sha256_file(self.source)}
                with self.assertRaises(VERIFY.PreflightError):
                    self.verify()

    def test_resolved_source_cannot_escape_workspace(self):
        outside = self.root.parent / (self.root.name + "-outside.txt")
        outside.write_bytes(b"outside")
        self.addCleanup(lambda: outside.unlink(missing_ok=True))
        link = self.root / "escape.cpp"
        try:
            link.symlink_to(outside)
        except OSError:
            # Windows may deny symlink creation; still exercise the resolved
            # path boundary without needing privileges or changing the host.
            original_resolve = Path.resolve
            with mock.patch.object(Path, "resolve", autospec=True,
                                   side_effect=lambda path, *args, **kwargs:
                                   outside if path == link else original_resolve(path, *args, **kwargs)):
                with self.assertRaisesRegex(VERIFY.PreflightError, "outside workspace"):
                    VERIFY.source_path(self.root, "escape.cpp")
            return
        self.metadata["source_files_sha256"] = {"escape.cpp": VERIFY.sha256_file(outside)}
        with self.assertRaisesRegex(VERIFY.PreflightError, "outside workspace"):
            self.verify()

    def test_headers_reject_wrong_magic_chip_and_flash_size(self):
        for name in ["manual_drive.ino.bootloader.bin", "manual_drive.ino.bin"]:
            for change in [{"magic": 0}, {"chip": 9}, {"size_byte": 0x2F}]:
                with self.subTest(name=name, change=change):
                    self.binary(name, image(**change))
                    with self.assertRaises(VERIFY.PreflightError):
                        self.verify()
            self.binary(name, image())

    def test_overlapping_partitions_and_wrong_reserved_ranges_are_rejected(self):
        original = [("nvs", 1, 2, 0x9000, 0x5000), ("otadata", 1, 0, 0xE000, 0x2000),
                    ("app0", 0, 0x10, 0x10000, 0x300000)]
        for entries in [original + [("overlap", 1, 0x82, 0x20000, 0x1000)],
                        [original[0], ("otadata", 1, 0, 0xF000, 0x1000), original[2]],
                        [original[0], original[1], ("app0", 0, 0x10, 0x20000, 0x300000)],
                        original + [("oversized", 1, 0x82, 0x800000, 0x1000)]]:
            with self.subTest(entries=entries):
                self.binary("manual_drive.ino.partitions.bin", partitions(entries))
                with self.assertRaises(VERIFY.PreflightError):
                    self.verify()

    def test_partition_checksum_and_erase_boundaries_and_application_fit(self):
        bad = bytearray(partitions()); bad[150] ^= 1
        self.binary("manual_drive.ino.partitions.bin", bytes(bad))
        with self.assertRaisesRegex(VERIFY.PreflightError, "MD5"):
            self.verify()
        self.binary("manual_drive.ino.partitions.bin", partitions())
        self.binary("manual_drive.ino.bootloader.bin", image(0x8001))
        with self.assertRaisesRegex(VERIFY.PreflightError, "NVS|overlap"):
            self.verify()
        self.binary("manual_drive.ino.bootloader.bin", image())
        self.binary("manual_drive.ino.bin", image(0x300001))
        with self.assertRaisesRegex(VERIFY.PreflightError, "fit app0"):
            self.verify()

    def test_sdk_image_is_pinned_by_both_size_and_hash(self):
        self.sdk.write_bytes(b"\0" * 8192)
        with self.assertRaisesRegex(VERIFY.PreflightError, "SDK boot_app0 hash"):
            self.verify()
        self.sdk.write_bytes(b"\xff" * 4096)
        with self.assertRaisesRegex(VERIFY.PreflightError, "SDK boot_app0 size"):
            self.verify()

    def test_new_top_level_production_header_invalidates_old_build(self):
        (self.source.parent / "new_header.hpp").write_text("#pragma once\n", encoding="utf-8")
        with self.assertRaisesRegex(VERIFY.PreflightError, "inventory changed"):
            self.verify()

    def test_new_nested_sketch_source_invalidates_old_build(self):
        path = self.source.parent / "src/nested/new_source.cpp"
        path.parent.mkdir(parents=True)
        path.write_text("int added = 1;\n", encoding="utf-8")
        with self.assertRaisesRegex(VERIFY.PreflightError, "inventory changed"):
            self.verify()

    def test_new_shared_helper_invalidates_old_build(self):
        path = self.root / "shared/AcNavigationProtocol/src/nested/helper.cpp"
        path.parent.mkdir(parents=True)
        path.write_text("int helper = 1;\n", encoding="utf-8")
        with self.assertRaisesRegex(VERIFY.PreflightError, "inventory changed"):
            self.verify()

    def test_imu_library_inputs_are_pinned_and_nested_sources_are_inventoried(self):
        for name in ["shared/AcImuProtocol/src/AcImuProtocol.h",
                     "shared/AcImuProtocol/library.properties",
                     "shared/AcImuProtocol/src/nested/helper.cpp"]:
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("synthetic IMU production input\n", encoding="utf-8")
            with self.subTest(name=name), self.assertRaisesRegex(VERIFY.PreflightError, "inventory changed"):
                self.verify()
            self.metadata["source_files_sha256"][name] = VERIFY.sha256_file(path)
            self.assertTrue(self.verify()["verified"])
            path.write_text("changed IMU production input\n", encoding="utf-8")
            with self.subTest(changed=name), self.assertRaisesRegex(VERIFY.PreflightError, "Source hash mismatch"):
                self.verify()
            self.metadata["source_files_sha256"][name] = VERIFY.sha256_file(path)
        self.assertTrue(self.verify()["verified"])

    def test_test_files_outside_production_source_directories_are_ignored(self):
        for name in ["esp32/manual_drive/tests/probe.cpp", "shared/AcNavigationProtocol/tests/probe.cpp",
                     "shared/AcImuProtocol/tests/probe.cpp", "Tests/probe.c"]:
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("int test_only = 1;\n", encoding="utf-8")
        self.assertTrue(self.verify()["verified"])

    def test_optional_manifest_and_gui_asset_inputs_must_be_in_inventory(self):
        for name in ["esp32/manual_drive/gui_assets.json", "telemetry_hub/public/navigation.js",
                     "telemetry_hub/public/imu.js"]:
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("{}\n", encoding="utf-8")
            with self.subTest(name=name), self.assertRaisesRegex(VERIFY.PreflightError, "inventory changed"):
                self.verify()
            self.metadata["source_files_sha256"][name] = VERIFY.sha256_file(path)
        self.assertTrue(self.verify()["verified"])

    def test_cli_writes_only_readonly_plan_and_returns_nonzero_on_bad_metadata(self):
        script = self.root / "tools/verify_esp32_build.py"
        script.parent.mkdir()
        script.write_bytes(SCRIPT.read_bytes())
        (self.build / "build_info.json").write_text(json.dumps(self.metadata), encoding="utf-8")
        receipt = self.root / "receipt.json"
        command = [sys.executable, str(script), "--build-dir", str(self.build), "--boot-app0", str(self.sdk), "--receipt", str(receipt)]
        run = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(json.loads(run.stdout), json.loads(receipt.read_text(encoding="utf-8")))
        self.assertNotIn("tools/verify_esp32_build.py", run.stdout)
        self.metadata["source_pre_post_verified"] = False
        (self.build / "build_info.json").write_text(json.dumps(self.metadata), encoding="utf-8")
        run = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(run.returncode, 1)
        self.assertFalse(json.loads(run.stdout)["verified"])
        self.assertFalse(json.loads(receipt.read_text(encoding="utf-8"))["upload_attempted"])


if __name__ == "__main__":
    unittest.main()
