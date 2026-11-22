"""Replay recorded encoder evidence through the actual MotorSupervisor C code.

Run from any directory:
    python tools/replay_motor_response.py --compiler /path/to/gcc
    python tools/replay_motor_response.py --compiler /path/to/zig.exe

No device, serial, debugger, network or firmware upload is used. The compiler is
native C11 gcc/clang, or Zig cc. The default evidence is tracked in Tests/evidence.

Method: parse matching t/control/pid/link groups; select the contiguous ACTIVE
330 RPM reference interval. These are approximately 5 Hz snapshots, separated by
200 or 210 ms, not original 10 ms acquisition records. Hold the latest observed
signed RPM, validity, driver flags and reference to reconstruct 10 ms inputs.
Run the production supervisor/controller twice, with only the response-guard
enable differing. Synthetic 100 ms command refresh prevents an unrelated timeout.
A synthetic 500 ms quiet prelude exercises the public Arm API, then the observed
first ramp value seeds the in-progress ramp. Snapshot PID gains are decoded from
their IEEE float bits; feedforward and ramp rate come from manual_config.h.
The observed Ki/Kd are zero, so no unknown integral/derivative state is inferred.

This is a counterfactual input replay, not a physical closed-loop simulation.
Holding instantaneous low-rate RPM snapshots cannot reconstruct the actual
intermediate count sequence. In particular, held LB chatter is not the exact
net-count trajectory. Recorded inputs continue even after virtual shutdown;
that continuation is deliberately not a prediction of post-stop wheel motion.
It validates protection against these reconstructed near-zero rear responses.
Held speed can create duty differences, especially on the front wheels; replay
maxima are not observed hardware maxima or a validation of the duty waveform.
It does not establish the physical cause of the original unrecorded first stop.
"""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", type=Path)
    parser.add_argument("--input", type=Path, default=root / "Tests/evidence/encoder_feedback_20261122/power_trace_excerpt.log")
    parser.add_argument("--output-dir", type=Path, default=root / "build/stop-root-validation/replay")
    args = parser.parse_args()
    compiler = args.compiler
    if compiler is None:
        found = next((shutil.which(name) for name in ("cc", "gcc", "clang", "zig") if shutil.which(name)), None)
        if found:
            compiler = Path(found)
        else:
            local = sorted((root / "build/host-toolchain").glob("zig*/zig.exe"))
            compiler = local[-1] if local else None
    if compiler is None or not compiler.is_file():
        parser.error("Native C compiler not found; set --compiler to gcc, clang or Zig.")
    compiler = compiler.resolve()
    args.input = args.input.resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    results_path = output / "results.json"
    # A failed or interrupted rerun must not leave a previous passing receipt.
    results_path.write_text('{"checks_passed": false, "status": "running"}\n', encoding="utf-8")
    executable = output / ("motor_response_replay.exe" if os.name == "nt" else "motor_response_replay")
    sources = [root / name for name in (
        "acar_control/speed_controller.c", "acar_control/motor_supervisor.c",
        "acar_control/tests/motor_response_replay.c",
    )]
    command = [str(compiler)]
    environment = os.environ.copy()
    if compiler.stem.lower() == "zig":
        command.append("cc")
        if os.name == "nt":
            command.extend(["-target", "x86_64-windows-gnu"])
        environment["ZIG_GLOBAL_CACHE_DIR"] = str(output / "cache-global")
        environment["ZIG_LOCAL_CACHE_DIR"] = str(output / "cache-local")
    command.extend(["-std=c11", "-Wall", "-Wextra", "-Werror", *map(str, sources), "-lm", "-o", str(executable)])
    compilation = subprocess.run(command, cwd=root, env=environment, capture_output=True, text=True)
    (output / "compile.log").write_text(compilation.stdout + compilation.stderr, encoding="utf-8")
    if compilation.returncode:
        results_path.write_text(json.dumps({"checks_passed": False, "status": "compile_failed", "returncode": compilation.returncode}) + "\n", encoding="utf-8")
        sys.stderr.write(compilation.stdout + compilation.stderr)
        return compilation.returncode
    runner = subprocess.run(
        [str(executable), str(args.input), str(output / "coherent_observations.csv"), str(output / "reconstructed_10ms.csv")],
        cwd=root, capture_output=True, text=True,
    )
    (output / "runner.log").write_text(runner.stdout + runner.stderr, encoding="utf-8")
    if runner.returncode:
        results_path.write_text(json.dumps({"checks_passed": False, "status": "replay_failed", "returncode": runner.returncode}) + "\n", encoding="utf-8")
        sys.stderr.write(runner.stdout + runner.stderr)
        return runner.returncode
    result = json.loads(runner.stdout)
    with (output / "coherent_observations.csv").open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    selected = [row for row in rows if row["state"] == "2" and
                all(row[f"ref_milli_{wheel}"] == "330000" for wheel in ("LF", "RF", "LB", "RB"))]
    if len(selected) != result["selected_full_demand_observations"]:
        raise ValueError("C replay and extracted source row selection differ")
    recorded = {}
    for wheel in ("LF", "RF", "LB", "RB"):
        values = {kind: [int(row[f"{kind}_{wheel}"]) for row in selected]
                  for kind in ("count", "rpm_milli", "duty_milli")}
        recorded[wheel] = {
            "counter_range": [min(values["count"]), max(values["count"])],
            "rpm_range": [min(values["rpm_milli"]) / 1000, max(values["rpm_milli"]) / 1000],
            "duty_range": [min(values["duty_milli"]) / 1000, max(values["duty_milli"]) / 1000],
            "snapshots_at_100_percent_duty": values["duty_milli"].count(1000),
        }
    dependencies = sources + [root / name for name in (
        "acar_control/motor_supervisor.h", "acar_control/speed_controller.h",
        "acar_control/manual_config.h", "tools/replay_motor_response.py",
    )]
    result.update({
        "status": "passed",
        "input_file": str(args.input),
        "input_sha256": hashlib.sha256(args.input.read_bytes()).hexdigest(),
        "source_sha256": {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest() for path in dependencies},
        "compile_command": command,
        "selected_original_line_span": [int(selected[0]["original_line"]), int(selected[-1]["original_line"])],
        "recorded_selected_observations": recorded,
        "method": {
            "observation_type": "Coherent approximately 5 Hz snapshots; not raw 10 ms samples",
            "reconstruction": "Latest RPM/validity/driver/reference observation held at 10 ms; synthetic 100 ms command refresh",
            "initialization": "Synthetic 500 ms standstill/Arm; first recorded ramp seeds in-progress state; observed Ki=Kd=0",
            "output_limit": 1.0,
            "guard": {"minimum_target_rpm": 40, "minimum_ramped_rpm": 30, "minimum_duty": 0.2, "minimum_signed_revolutions": 0.1, "window_ms": 1000},
            "limitations": "This is a counterfactual " + __doc__.split("This is a counterfactual ", 1)[1].strip(),
            "hardware_access": False,
        },
    })
    results_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"checks_passed": result["checks_passed"], "results": str(results_path),
                      "guard_disabled": result["guard_disabled"], "guard_enabled": result["guard_enabled"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
