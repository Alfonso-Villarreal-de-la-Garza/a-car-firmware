"""Package tagged sources and hash-verified deployed images; never accesses hardware."""

import argparse
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import subprocess
import zipfile


def digest(data):
    return hashlib.sha256(data).hexdigest()


def git(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args])


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=root / "docs/baselines/functional-2026-11-25.json")
    parser.add_argument("--ref", default="backup-functional-2026-11-25")
    parser.add_argument("--gui-ref", default="backup-functional-2026-11-25")
    parser.add_argument("--boot-app0", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    spec = json.loads(args.manifest.read_text(encoding="utf-8"))
    output = args.output.resolve()
    if output.exists():
        parser.error("The output already exists; select a new filename to preserve the backup.")

    # Check every input before creating the output. A stale build cannot silently
    # replace the deployed image identified by the reviewed checkpoint manifest.
    images = []
    for item in spec["assets"]:
        source = args.boot_app0 if item.get("external_input") == "boot_app0" else root / item["source"]
        data = source.read_bytes()
        if len(data) != item["bytes"] or digest(data) != item["sha256"]:
            raise ValueError(f"Checkpoint input does not match expected bytes: {item['archive_path']}")
        images.append((item["archive_path"], data))

    sources = [("firmware", root, args.ref, "source/"),
               ("gui", root / "telemetry_hub", args.gui_ref, "source/telemetry_hub/")]
    commits = {}
    archives = []
    for name, repo, ref, prefix in sources:
        commit = git(repo, "rev-parse", f"{ref}^{{commit}}").decode().strip()
        commits[name] = {"ref": ref, "commit": commit}
        archives.append((prefix, git(repo, "archive", "--format=zip", commit)))

    hashes = {}
    prefix = "A-CAR-functional-2026-11-25/"
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("xb") as stream, zipfile.ZipFile(stream, "w", compression=zipfile.ZIP_DEFLATED) as bundle:
        def add(name, data):
            path = PurePosixPath(name)
            if path.is_absolute() or ".." in path.parts or name in hashes:
                raise ValueError(f"Unsafe or duplicate archive path: {name}")
            if path.name == "NetworkCredentials.h" or path.name.startswith(".env") or ".git" in path.parts:
                raise ValueError(f"Private state cannot be exported: {name}")
            if "nvs" in path.name.lower() and path.suffix.lower() == ".bin":
                raise ValueError(f"NVS image cannot be exported: {name}")
            bundle.writestr(prefix + name, data)
            hashes[name] = {"bytes": len(data), "sha256": digest(data)}

        for destination, archive in archives:
            with zipfile.ZipFile(io.BytesIO(archive)) as source_zip:
                for entry in source_zip.infolist():
                    if not entry.is_dir():
                        add(destination + entry.filename, source_zip.read(entry))
        for name, data in images:
            add(name, data)
        readme = """# A-CAR functional backup · 2026-11-25

Open source/docs/RESPALDO_FUNCIONAL_2026-11-25.md for hardware, operation,
evidence, limits and restoration. This package does not flash devices.

Offline GUI: with Node installed, run
    node source/telemetry_hub/tools/offline-server.mjs
then open http://127.0.0.1:8766 in Chrome/Edge and select the receiver USB.

images/stm32 contains the deployed manual-imu HEX.
images/sender and images/receiver must remain paired with their own
bootloader/partitions. ESP32 offsets: 0x1000 bootloader, 0x8000 partitions,
0xe000 images/common/boot_app0.bin, 0x10000 application. Preserve NVS;
do not erase the whole flash or use a merged image. Verify chip identity
and image hashes before a future upload. Pair replacements separately.

No NVS dump, pairing keys, private NetworkCredentials.h or browser routes
are included. Export routes separately as JSON; recalibrate IMU after power loss.
The verified binary images are authoritative; a fresh source build may differ.

backup_manifest.json records source commits and SHA-256 for every other file.
"""
        add("README_RECOVERY.md", readme.encode("utf-8"))
        manifest = {"schema": 1, "baseline": spec["tag"], "source_references": commits,
                    "hardware_access": False, "files": hashes}
        bundle.writestr(prefix + "backup_manifest.json", json.dumps(manifest, indent=2) + "\n")

    # Read the completed ZIP back, including compressed data CRC and every SHA.
    with zipfile.ZipFile(output) as bundle:
        if bundle.testzip() is not None:
            raise ValueError("Archive CRC verification failed")
        stored = json.loads(bundle.read(prefix + "backup_manifest.json"))
        for name, expected in stored["files"].items():
            data = bundle.read(prefix + name)
            if len(data) != expected["bytes"] or digest(data) != expected["sha256"]:
                raise ValueError(f"Archive SHA-256 verification failed: {name}")
    checksum = digest(output.read_bytes())
    output.with_suffix(output.suffix + ".sha256").write_text(f"{checksum}  {output.name}\n", encoding="utf-8", newline="\n")
    receipt = {"verified": True, "file_count": len(hashes), "bytes": output.stat().st_size,
               "sha256": checksum, "source_references": commits, "hardware_access": False}
    output.with_suffix(output.suffix + ".receipt.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(receipt, indent=2))


if __name__ == "__main__":
    main()
