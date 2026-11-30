"""Build the STM32 targets with an installed GNU Arm toolchain."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


TARGETS = ["encoder-bench", "motor-control", "manual-control", "manual-imu",
           "autonomous-imu", "autonomous-lidar", "heading-bench", "pure-pursuit-bench",
           "lidar-diagnostic", "drv8871-bench", "drv8871-three", "drv8871-rear-pair"]


def target_defines(target):
    """Explicit feature/policy selection; old driving targets do not gain LiDAR."""
    if target not in TARGETS:
        raise ValueError(f"Unknown firmware target: {target}")
    flags = []
    if target in {"manual-control", "manual-imu", "autonomous-imu", "autonomous-lidar",
                  "heading-bench", "pure-pursuit-bench", "lidar-diagnostic"}:
        flags.append("-DACAR_MANUAL_DRIVE")
        if target != "manual-control":
            flags.append("-DACAR_BMI088")
        if target in {"autonomous-imu", "autonomous-lidar", "heading-bench", "pure-pursuit-bench"}:
            flags.append("-DACAR_AUTONOMY")
        if target in {"heading-bench", "pure-pursuit-bench"}:
            flags.extend(["-DACAR_HEADING_BENCH", "-u", "_printf_float"])
        if target == "pure-pursuit-bench":
            flags.append("-DACAR_PATH_BENCH")
        if target == "lidar-diagnostic":
            flags.extend(["-DACAR_LIDAR_C1", "-DACAR_LIDAR_DIAGNOSTIC"])
        if target == "autonomous-lidar":
            flags.extend(["-DACAR_LIDAR_C1", "-DACAR_LIDAR_TIMED_STREAM"])
    elif target == "drv8871-bench":
        flags.append("-DACAR_DRV8871_BENCH")
    elif target == "drv8871-three":
        flags.append("-DACAR_DRV8871_THREE")
    elif target == "drv8871-rear-pair":
        flags.append("-DACAR_DRV8871_REAR_PAIR")
    return flags


def git_metadata(root):
    try:
        revision = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=root, check=True,
            capture_output=True, text=True, timeout=10,
        ).stdout.strip()
        status = subprocess.run(
            ["git", "status", "--porcelain", "--untracked-files=normal"],
            cwd=root, check=True, capture_output=True, text=True, timeout=10,
        ).stdout
    except (OSError, subprocess.SubprocessError):
        return "unknown", None
    return revision, bool(status)


def source_fingerprint(root, target, paths):
    digest = hashlib.sha256(target.encode("ascii") + b"\0")
    for path in sorted(set(paths), key=lambda item: item.relative_to(root).as_posix()):
        name = path.relative_to(root).as_posix().encode("utf-8")
        contents = path.read_bytes()
        digest.update(len(name).to_bytes(8, "big"))
        digest.update(name)
        digest.update(len(contents).to_bytes(8, "big"))
        digest.update(contents)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", choices=TARGETS,
                        default="encoder-bench")
    parser.add_argument("--toolchain-bin", type=Path)
    parser.add_argument("--output-dir", type=Path, help="Separate build directory, useful for regression profiles")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    executable = "arm-none-eabi-gcc"
    compiler = args.toolchain_bin / executable if args.toolchain_bin else shutil.which(executable)
    if args.toolchain_bin and not compiler.exists():
        compiler = compiler.with_suffix(".exe")
    if not compiler or not Path(compiler).is_file():
        parser.error("GNU Arm compiler not found. Set --toolchain-bin.")
    output = args.output_dir.resolve() if args.output_dir else root / "build" / args.target
    output.mkdir(parents=True, exist_ok=True)
    hal = root / "Drivers/STM32H7xx_HAL_Driver"
    hal_sources = sorted((hal / "Src").glob("*.c"))
    if "-DACAR_BMI088" not in target_defines(args.target):
        hal_sources = [path for path in hal_sources
                       if path.name not in {"stm32h7xx_hal_i2c.c", "stm32h7xx_hal_i2c_ex.c"}]
    sources = [
        root / "Core/Startup/startup_stm32h753zitx.s",
        root / "Core/Src/system_stm32h7xx.c",
        root / "Core/Src/syscalls.c",
        root / "Core/Src/sysmem.c",
        *hal_sources,
    ]
    if args.target == "encoder-bench":
        sources.append(root / "acar_encoder_bench/main.c")
    else:
        sources.extend(sorted((root / "acar_control").glob("*.c")))
        backend = {
            "motor-control": "motor_output_stm32.c",
            "manual-control": "motor_output_stm32.c",
            "manual-imu": "motor_output_stm32.c",
            "autonomous-imu": "motor_output_stm32.c",
            "autonomous-lidar": "motor_output_stm32.c",
            "heading-bench": "motor_output_stm32.c",
            "pure-pursuit-bench": "motor_output_stm32.c",
            "lidar-diagnostic": "motor_output_stm32.c",
            "drv8871-bench": "motor_output_drv8871.c",
            "drv8871-three": "motor_output_drv8871_three.c",
            "drv8871-rear-pair": "motor_output_drv8871_three.c",
        }[args.target]
        sources = [path for path in sources
                   if not path.name.startswith("motor_output_") or path.name == backend]
    flags = [
        "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
        "-DSTM32H753xx", "-DUSE_HAL_DRIVER", "-DUSE_PWR_LDO_SUPPLY",
        "-Og", "-g3", "-Wall", "-Wextra", "-ffunction-sections", "-fdata-sections",
        "--specs=nano.specs", "--specs=nosys.specs",
        f"-T{root / 'STM32H753ZITX_FLASH.ld'}", "-Wl,--gc-sections", "-static",
    ]
    flags.extend(target_defines(args.target))
    includes = [
        root / "Core/Inc", hal / "Inc", hal / "Inc/Legacy",
        root / "Drivers/CMSIS/Device/ST/STM32H7xx/Include",
        root / "Drivers/CMSIS/Include",
        root / "shared/AcImuProtocol/src",
    ]
    headers = [path for directory in [*includes, root / "acar_control", root / "shared"]
               for path in directory.rglob("*.h")]
    fingerprint_inputs = [*sources, *headers, root / "STM32H753ZITX_FLASH.ld",
                          Path(__file__).resolve()]
    source_hash = source_fingerprint(root, args.target, fingerprint_inputs)
    revision, dirty = git_metadata(root)
    flags.extend([
        f'-DACAR_BUILD_GIT_REVISION="{revision}"',
        f'-DACAR_BUILD_GIT_DIRTY="{"unknown" if dirty is None else int(dirty)}"',
        f'-DACAR_BUILD_SOURCE_SHA256="{source_hash}"',
    ])
    build_info = output / "build_info.json"
    build_info.unlink(missing_ok=True)
    elf = output / f"{args.target}.elf"
    subprocess.run([str(compiler), *flags, *(f"-I{path}" for path in includes),
                    *(str(path) for path in sources), "-o", str(elf), "-lm"],
                   cwd=root, check=True)
    objcopy = Path(compiler).with_name(Path(compiler).name.replace("gcc", "objcopy"))
    subprocess.run([str(objcopy), "-O", "ihex", str(elf), str(elf.with_suffix(".hex"))],
                   check=True)
    if source_fingerprint(root, args.target, fingerprint_inputs) != source_hash:
        raise RuntimeError("Source files changed during the build. Run the build again.")
    metadata = {
        "target": args.target,
        "git_revision": revision,
        "git_dirty": dirty,
        "source_sha256": source_hash,
        "hex_sha256": hashlib.sha256(elf.with_suffix(".hex").read_bytes()).hexdigest(),
    }
    build_info.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(f"Built {elf}")


if __name__ == "__main__":
    main()
