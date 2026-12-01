"""Read-only ESP32 artifact preflight. This module never opens a device or uploads."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import struct


FLASH_BYTES = 8 * 1024 * 1024
SECTOR = 0x1000
BINS = {"manual_drive.ino.bootloader.bin": 0x1000,
        "manual_drive.ino.partitions.bin": 0x8000,
        "manual_drive.ino.bin": 0x10000}
SOURCE_EXTENSIONS = {".ino", ".h", ".hpp", ".c", ".cpp", ".cc", ".cxx", ".s", ".ps1"}
GUI_ASSETS = ("index.html", "app.js", "telemetry.js", "pid.js", "wireless.js",
              "diagnostics.js", "routes.js", "navigation.js", "waypoints.js", "imu.js", "espnow.js", "lidar.js", "lidar-map.js", "mapping-ui.js", "map-viewport.js")


class PreflightError(ValueError):
    """A local artifact failed a required consistency check."""


def require(condition, message):
    if not condition:
        raise PreflightError(message)


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def hash_matches(path, expected, data=None):
    require(isinstance(expected, str) and re.fullmatch(r"[0-9a-fA-F]{64}", expected),
            "Missing or malformed SHA-256 metadata.")
    return (sha256_file(path) if data is None else hashlib.sha256(data).hexdigest()) == expected.lower()


def source_path(root, key):
    require(isinstance(key, str) and key and not any(c in key for c in "\\:\0"),
            "Unsafe source path in build metadata.")
    parts = key.split("/")
    require(all(part not in ("", ".", "..") for part in parts), "Unsafe source path in build metadata.")
    candidate = root.joinpath(*parts).resolve()
    require(candidate.is_relative_to(root) and candidate.is_file(), "Source file missing or outside workspace.")
    return candidate


def source_inventory(root, transport="wifi"):
    """Match the build generator's production inputs; omit unrelated tests."""
    sketch = root / "esp32/manual_drive"
    files = {path for path in sketch.glob("*") if path.is_file() and path.suffix.lower() in SOURCE_EXTENSIONS}
    if transport == "espnow":
        files.discard(sketch / "GuiAssets.h")
    files.update(path for path in (sketch / "src").rglob("*")
                 if path.is_file() and path.suffix.lower() in SOURCE_EXTENSIONS)
    for name in ("AcManualProtocol", "AcTelemetryProtocol", "AcDiagnosticProtocol", "AcNavigationProtocol", "AcImuProtocol", "AcEspNowProtocol", "AcControlProtocol", "AcRouteProtocol", "AcLidarProtocol"):
        library = root / "shared" / name
        files.update(path for path in (library / "src").rglob("*")
                     if path.is_file() and path.suffix.lower() in SOURCE_EXTENSIONS)
        if (library / "library.properties").is_file():
            files.add(library / "library.properties")
    if transport != "espnow":
        files.update(path for path in [sketch / "gui_assets.json", *(root / "telemetry_hub/public" / name for name in GUI_ASSETS)]
                     if path.is_file())
    return {path.relative_to(root).as_posix() for path in files}


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, "Duplicate key in build metadata.")
        result[key] = value
    return result


def read_metadata(build_dir):
    path = build_dir / "build_info.json"
    require(path.is_file() and path.stat().st_size <= 2 * 1024 * 1024, "Build metadata missing or oversized.")
    try:
        value = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_object)
    except (json.JSONDecodeError, UnicodeError) as error:
        raise PreflightError("Build metadata is not valid UTF-8 JSON.") from error
    require(isinstance(value, dict), "Build metadata must be an object.")
    require(value.get("source_pre_post_verified") is True, "Build lacks successful source pre/post verification.")
    require(value.get("flash_size") == "8MB" and value.get("build_partitions") == "huge_app",
            "Expected the 8MB huge_app build profile.")
    fqbn = value.get("fqbn", "")
    require(isinstance(fqbn, str) and fqbn.startswith("esp32-bluepad32:esp32:esp32:"), "Expected a classic ESP32 FQBN.")
    options = fqbn.split(":", 3)[3].split(",")
    require(all(option.count("=") == 1 for option in options), "Malformed FQBN options.")
    settings = dict(option.split("=", 1) for option in options)
    require(len(settings) == len(options) and settings.get("FlashSize") == "8M" and
            settings.get("PartitionScheme") == "huge_app", "Expected unambiguous ESP32 8MB FQBN options.")
    return value


def image_header(data, name):
    require(len(data) >= 24 and data[0] == 0xE9, f"Invalid ESP image header: {name}.")
    require(struct.unpack_from("<H", data, 12)[0] == 0, f"Image does not target classic ESP32: {name}.")
    require(data[3] >> 4 == 3, f"Image header does not declare 8MB flash: {name}.")


def parse_partitions(data):
    require(data and len(data) <= SECTOR and len(data) % 32 == 0, "Invalid partition-table length.")
    entries = []
    terminated = False
    for offset in range(0, len(data), 32):
        row = data[offset:offset + 32]
        magic = struct.unpack_from("<H", row)[0]
        if row == b"\xff" * 32:
            require(data[offset:] == b"\xff" * (len(data) - offset), "Data follows partition terminator.")
            terminated = True
            break
        if magic == 0xEBEB:
            require(row[2:16] == b"\xff" * 14 and row[16:] == hashlib.md5(data[:offset]).digest(),
                    "Partition-table MD5 mismatch.")
            require(data[offset + 32:] == b"\xff" * (len(data) - offset - 32), "Data follows partition checksum.")
            terminated = True
            break
        require(magic == 0x50AA, "Invalid partition-entry magic.")
        _, kind, subtype, start, size, raw_name, _ = struct.unpack("<HBBII16sI", row)
        try:
            name = raw_name.split(b"\0", 1)[0].decode("ascii")
        except UnicodeError as error:
            raise PreflightError("Partition name is not ASCII.") from error
        require(name and all(entry[0] != name for entry in entries), "Empty or duplicate partition name.")
        require(size > 0 and start >= 0x9000 and start % SECTOR == 0 and size % SECTOR == 0 and
                start + size <= FLASH_BYTES and (kind != 0 or start % 0x10000 == 0),
                "Partition is unaligned or outside 8MB flash.")
        require(all(start + size <= entry[3] or start >= entry[3] + entry[4] for entry in entries),
                "Partition ranges overlap.")
        entries.append((name, kind, subtype, start, size))
    require(terminated, "Partition table lacks a terminator or checksum.")
    by_name = {entry[0]: entry for entry in entries}
    require(by_name.get("nvs") == ("nvs", 1, 2, 0x9000, 0x5000), "Expected NVS at 0x9000..0xdfff.")
    require(by_name.get("otadata") == ("otadata", 1, 0, 0xE000, 0x2000), "Expected otadata at 0xe000..0xffff.")
    app = by_name.get("app0")
    require(app and app[1:4] == (0, 0x10, 0x10000), "Expected app0 at 0x10000.")
    return by_name


def verify_build(build_dir, boot_app0, workspace_root=None):
    root = Path(workspace_root or Path(__file__).resolve().parents[1]).resolve()
    build_dir, boot_app0 = Path(build_dir).resolve(), Path(boot_app0).resolve()
    metadata = read_metadata(build_dir)
    sources = metadata.get("source_files_sha256")
    require(isinstance(sources, dict) and 0 < len(sources) <= 1024, "Source hash inventory missing or invalid.")
    paths = set()
    for index, (key, expected) in enumerate(sources.items(), 1):
        candidate = source_path(root, key)
        normalized = str(candidate).casefold()
        require(normalized not in paths, "Duplicate resolved source path.")
        paths.add(normalized)
        require(hash_matches(candidate, expected), f"Source hash mismatch at entry {index}; rebuild first.")
    transport = metadata.get("telemetry_transport", "wifi")
    require(transport in {"wifi", "espnow"}, "Unsupported telemetry transport in build metadata.")
    require(set(sources) == source_inventory(root, transport), "Production source inventory changed; rebuild first.")
    hashes = metadata.get("binaries_sha256")
    require(isinstance(hashes, dict) and set(hashes) == set(BINS), "Expected hashes for exactly three ESP32 binaries.")
    binaries = {}
    for name in BINS:
        path = build_dir / name
        require(path.is_file() and 0 < path.stat().st_size <= FLASH_BYTES, f"Binary missing or oversized: {name}.")
        binaries[name] = path.read_bytes()
        require(0 < len(binaries[name]) <= FLASH_BYTES and hash_matches(path, hashes[name], binaries[name]),
                f"Binary hash mismatch or invalid size: {name}.")
    image_header(binaries["manual_drive.ino.bootloader.bin"], "bootloader")
    image_header(binaries["manual_drive.ino.bin"], "application")
    partitions = parse_partitions(binaries["manual_drive.ino.partitions.bin"])
    require(len(binaries["manual_drive.ino.bin"]) <= partitions["app0"][4], "Application does not fit app0.")
    sdk_size = metadata.get("sdk_boot_app0_bytes")
    require(type(sdk_size) is int and 0 < sdk_size <= partitions["otadata"][4], "SDK boot_app0 byte metadata missing or invalid.")
    require(boot_app0.is_file() and boot_app0.stat().st_size == sdk_size, "SDK boot_app0 size mismatch.")
    sdk_data = boot_app0.read_bytes()
    require(len(sdk_data) == sdk_size and hash_matches(boot_app0, metadata.get("sdk_boot_app0_sha256"), sdk_data),
            "SDK boot_app0 hash mismatch.")
    regions = []
    for name, start, data, expected in [
        *[(name, start, binaries[name], hashes[name]) for name, start in BINS.items()],
        ("boot_app0.bin", 0xE000, sdk_data, metadata["sdk_boot_app0_sha256"]),
    ]:
        end = ((start + len(data) + SECTOR - 1) // SECTOR) * SECTOR
        require(end <= FLASH_BYTES and (end <= 0x9000 or start >= 0xE000), "Planned erase would overlap NVS or exceed flash.")
        require(all(end <= int(item["address"], 16) or start >= int(item["erase_end_exclusive"], 16) for item in regions),
                "Planned sector erase ranges overlap.")
        regions.append({"file": name, "address": hex(start), "bytes": len(data), "sha256": expected.lower(),
                        "erase_start": hex(start), "erase_end_exclusive": hex(end)})
    regions.sort(key=lambda item: int(item["address"], 16))
    return {"verified": True, "hardware_access": False, "ports_opened": False, "upload_attempted": False,
            "chip": "esp32", "flash_size_bytes": FLASH_BYTES, "source_pre_post_verified": True,
            "source_file_count": len(sources), "nvs_preserved": True,
            "nvs_range": {"start": "0x9000", "end_exclusive": "0xe000"}, "regions": regions,
            "scope": "Local manifest, SHA-256, image headers and layout only; device identity, power, flash encryption and post-write verification are not checked."}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", required=True, type=Path)
    parser.add_argument("--boot-app0", required=True, type=Path)
    parser.add_argument("--receipt", type=Path)
    args = parser.parse_args(argv)
    try:
        result = verify_build(args.build_dir, args.boot_app0)
    except (PreflightError, OSError) as error:
        message = str(error) if isinstance(error, PreflightError) else "Required local file could not be read."
        result = {"verified": False, "hardware_access": False, "ports_opened": False,
                  "upload_attempted": False, "error": message}
    rendered = json.dumps(result, indent=2) + "\n"
    if args.receipt:
        args.receipt.parent.mkdir(parents=True, exist_ok=True)
        args.receipt.write_text(rendered, encoding="utf-8")
    print(rendered, end="")
    return 0 if result["verified"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
