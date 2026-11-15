"""Build the STM32 targets with an installed GNU Arm toolchain."""

import argparse
from pathlib import Path
import shutil
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", choices=["encoder-bench", "motor-control", "drv8871-bench", "drv8871-three", "drv8871-rear-pair"],
                        default="encoder-bench")
    parser.add_argument("--toolchain-bin", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    executable = "arm-none-eabi-gcc"
    compiler = args.toolchain_bin / executable if args.toolchain_bin else shutil.which(executable)
    if args.toolchain_bin and not compiler.exists():
        compiler = compiler.with_suffix(".exe")
    if not compiler or not Path(compiler).is_file():
        parser.error("GNU Arm compiler not found. Set --toolchain-bin.")
    output = root / "build" / args.target
    output.mkdir(parents=True, exist_ok=True)
    hal = root / "Drivers/STM32H7xx_HAL_Driver"
    sources = [
        root / "Core/Startup/startup_stm32h753zitx.s",
        root / "Core/Src/system_stm32h7xx.c",
        root / "Core/Src/syscalls.c",
        root / "Core/Src/sysmem.c",
        *sorted((hal / "Src").glob("*.c")),
    ]
    if args.target == "encoder-bench":
        sources.append(root / "acar_encoder_bench/main.c")
    else:
        sources.extend(sorted((root / "acar_control").glob("*.c")))
        backend = {
            "motor-control": "motor_output_stm32.c",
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
    if args.target == "drv8871-bench":
        flags.append("-DACAR_DRV8871_BENCH")
    elif args.target == "drv8871-three":
        flags.append("-DACAR_DRV8871_THREE")
    elif args.target == "drv8871-rear-pair":
        flags.append("-DACAR_DRV8871_REAR_PAIR")
    includes = [
        root / "Core/Inc", hal / "Inc", hal / "Inc/Legacy",
        root / "Drivers/CMSIS/Device/ST/STM32H7xx/Include",
        root / "Drivers/CMSIS/Include",
    ]
    elf = output / f"{args.target}.elf"
    subprocess.run([str(compiler), *flags, *(f"-I{path}" for path in includes),
                    *(str(path) for path in sources), "-o", str(elf), "-lm"],
                   cwd=root, check=True)
    objcopy = Path(compiler).with_name(Path(compiler).name.replace("gcc", "objcopy"))
    subprocess.run([str(objcopy), "-O", "ihex", str(elf), str(elf.with_suffix(".hex"))],
                   check=True)
    print(f"Built {elf}")


if __name__ == "__main__":
    main()
