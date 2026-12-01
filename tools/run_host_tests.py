"""Build and run the portable firmware regressions without accessing hardware.

Examples:
    python tools/run_host_tests.py --compiler gcc --cxx g++
    python tools/run_host_tests.py --compiler /path/to/zig.exe --gui-dir telemetry_hub

Only native executables and recorded input files are used. No serial port,
debugger, network connection, firmware build, or firmware upload is started.
Each run replaces its receipt before work begins, so an interrupted/failed run
cannot leave a previous passing receipt. Build products stay under build/.
"""

import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
CORE = ["acar_control/speed_controller.c", "acar_control/motor_supervisor.c"]
TESTS = [
    ("encoder-math", "c", ["Tests/encoder_math_test.c"], []),
    ("encoder-health", "c", ["acar_control/tests/encoder_peripheral_health_test.c"], []),
    ("speed-controller", "c", [CORE[0], "acar_control/tests/speed_controller_test.c"], []),
    ("motor-supervisor", "c", CORE + ["acar_control/tests/motor_supervisor_test.c"], []),
    ("driver-startup-guard", "c", ["acar_control/driver_startup_guard.c", "acar_control/tests/driver_startup_guard_test.c"], []),
    ("heading-controller", "c", ["acar_control/heading_controller.c", "acar_control/tests/heading_controller_test.c"], []),
    ("heading-bench", "c", ["acar_control/heading_bench.c", "acar_control/tests/heading_bench_test.c"], []),
    ("pure-pursuit", "c", ["acar_control/pure_pursuit.c", "acar_control/tests/pure_pursuit_test.c"], []),
    ("path-mission", "c", ["acar_control/pure_pursuit.c", "acar_control/heading_controller.c", "acar_control/path_mission.c", "acar_control/tests/path_mission_test.c"], []),
    ("path-bench", "c", ["acar_control/path_bench.c", "acar_control/tests/path_bench_test.c"], []),
    ("route-store", "c", ["acar_control/route_store.c", "acar_control/tests/route_store_test.c"], []),
    ("xbox-route", "c", ["acar_control/xbox_route.c", "acar_control/tests/xbox_route_test.c"], []),
    ("fused-navigation", "c", ["acar_control/pure_pursuit.c", "acar_control/path_mission.c", "acar_control/heading_controller.c", "acar_control/fused_navigation.c", "acar_control/tests/fused_navigation_test.c"], []),
    ("fused-path", "c", ["acar_control/pure_pursuit.c", "acar_control/path_mission.c", "acar_control/heading_controller.c", "acar_control/fused_navigation.c", "acar_control/tests/fused_path_test.c"], []),
    ("fine-turn-integration", "c", CORE + ["acar_control/fused_navigation.c", "acar_control/path_mission.c", "acar_control/pure_pursuit.c", "acar_control/heading_controller.c", "acar_control/autonomy_motor.c", "acar_control/tests/fine_turn_integration_test.c"], []),
    ("speed80-integration", "c", CORE + ["acar_control/fused_navigation.c", "acar_control/path_mission.c", "acar_control/pure_pursuit.c", "acar_control/heading_controller.c", "acar_control/autonomy_motor.c", "acar_control/tests/speed80_integration_test.c"], []),
    ("autonomy-motor", "c", CORE + ["acar_control/autonomy_motor.c", "acar_control/tests/autonomy_motor_test.c"], []),
    ("remote-control", "c", ["acar_control/remote_control.c", "acar_control/tests/remote_control_test.c"], []),
    ("control-protocol-c", "c", ["shared/AcControlProtocol/tests/control_protocol_test.c"], ["-Ishared/AcControlProtocol/src"]),
    ("manual-uart-autonomy", "c", ["acar_control/tests/manual_uart_autonomy_test.c"], ["-Iacar_control/tests/fake_hal"]),
    ("remote-autonomy-gate", "cpp", ["esp32/manual_drive/tests/remote_autonomy_gate_test.cpp"], ["-Ishared/AcControlProtocol/src"]),
    ("control-echo-policy", "cpp", ["esp32/manual_drive/tests/control_echo_policy_test.cpp"], ["-Ishared/AcControlProtocol/src"]),
    ("controller-guard-policy", "cpp", ["esp32/manual_drive/tests/controller_guard_policy_test.cpp"], ["-Ishared/AcManualProtocol/src", "-Ishared/AcControlProtocol/src"]),
    ("pcb-diagnostic-guard", "c", ["acar_control/tests/pcb_diagnostic_guard_test.c"], []),
    ("pcb-autonomy-guard", "c", CORE + ["acar_control/pure_pursuit.c", "acar_control/xbox_route.c", "acar_control/tests/pcb_autonomy_guard_test.c"], []),
    ("profile-pcb", "c", ["acar_control/tests/control_profile_test.c"], []),
    ("profile-single", "c", ["acar_control/tests/control_profile_test.c"], ["-DACAR_DRV8871_BENCH"]),
    ("profile-three", "c", ["acar_control/tests/control_profile_test.c"], ["-DACAR_DRV8871_THREE"]),
    ("profile-rear-pair", "c", ["acar_control/tests/control_profile_test.c"], ["-DACAR_DRV8871_REAR_PAIR"]),
    ("rear-pair", "c", CORE + ["acar_control/rear_pair.c", "acar_control/tests/rear_pair_test.c"], []),
    ("output-three", "c", ["acar_control/motor_output_drv8871_three.c", "acar_control/tests/motor_output_drv8871_three_test.c"], ["-Iacar_control/tests/fake_hal"]),
    ("output-single", "c", ["acar_control/motor_output_drv8871.c", "acar_control/tests/motor_output_drv8871_three_test.c"], ["-DTEST_SINGLE_DRIVER", "-Iacar_control/tests/fake_hal"]),
    ("output-pcb", "c", ["acar_control/motor_output_stm32.c", "acar_control/driver_startup_guard.c", "acar_control/tests/motor_output_pcb_test.c"], ["-Iacar_control/tests/fake_hal"]),
    ("manual-drive", "c", CORE + ["acar_control/manual_drive.c", "acar_control/tests/manual_drive_test.c"], []),
    # The intent suite includes RecoveryRequest acknowledgement and B-hold tests.
    ("manual-intent-recovery", "cpp", ["esp32/manual_drive/tests/manual_drive_logic_test.cpp"], ["-Ishared/AcManualProtocol/src"]),
    ("telemetry-protocol", "c", ["acar_control/tests/telemetry_protocol_test.c"], []),
    ("telemetry-snapshot", "cpp", ["esp32/manual_drive/tests/telemetry_snapshot_test.cpp"], ["-Ishared/AcTelemetryProtocol/src"]),
    ("snapshot-read-clock", "cpp", ["esp32/manual_drive/tests/snapshot_read_clock_test.cpp"], []),
    ("bmi088", "c", ["acar_control/bmi088.c", "acar_control/tests/bmi088_test.c"], []),
    ("imu-bus-recovery", "c", ["acar_control/imu_bus_recovery.c", "acar_control/tests/imu_bus_recovery_test.c"], ["-DACAR_LIDAR_TIMED_STREAM"]),
    ("lidar-wire-protocol-c", "c", ["shared/AcLidarProtocol/tests/lidar_protocol_test.c"], []),
    ("lidar-wire-protocol-cpp", "cpp", ["shared/AcLidarProtocol/tests/lidar_protocol_test.c"], ["-x", "c++"]),
    ("lidar-pose-witness", "c", ["acar_control/lidar_pose_witness.c", "acar_control/tests/lidar_pose_witness_test.c"], []),
    ("lidar-radio-lease", "c", ["acar_control/lidar_radio_lease.c", "acar_control/remote_control.c", "acar_control/tests/lidar_radio_lease_test.c"], []),
    ("manual-uart-lidar", "c", ["acar_control/tests/manual_uart_lidar_test.c"], []),
    ("lidar-protocol", "c", ["acar_control/lidar_protocol.c", "acar_control/tests/lidar_protocol_test.c"], []),
    ("lidar-probe", "c", ["acar_control/lidar_protocol.c", "acar_control/tests/lidar_probe_test.c"], ["-Iacar_control/tests/fake_hal"]),
    ("lidar-probe-timed", "c", ["acar_control/lidar_protocol.c", "acar_control/tests/lidar_timed_probe_test.c"], ["-Iacar_control/tests/fake_hal"]),
    ("lidar-profile-normal", "c", ["acar_control/tests/lidar_profile_test.c"], []),
    ("lidar-profile-diagnostic", "c", ["acar_control/tests/lidar_profile_test.c"], ["-DACAR_LIDAR_C1", "-DACAR_LIDAR_DIAGNOSTIC"]),
    ("lidar-profile-timed", "c", ["acar_control/tests/lidar_profile_test.c"], ["-DACAR_LIDAR_C1", "-DACAR_LIDAR_TIMED_STREAM", "-DACAR_AUTONOMY", "-DACAR_MANUAL_DRIVE", "-DACAR_BMI088"]),
    ("lidar-uart", "c", ["acar_control/tests/lidar_uart_test.c"], ["-Iacar_control/tests/fake_lidar_hal", "-Iacar_control/tests/fake_cmsis"]),
    ("control-lock-normal", "c", ["acar_control/tests/control_lock_test.c"], ["-Iacar_control/tests/fake_cmsis"]),
    ("control-lock-lidar", "c", ["acar_control/tests/control_lock_test.c"], ["-DACAR_LIDAR_C1", "-Iacar_control/tests/fake_cmsis"]),
    ("imu-protocol-c", "c", ["shared/AcImuProtocol/tests/imu_protocol_test.c"], []),
    ("imu-protocol-cpp", "cpp", ["shared/AcImuProtocol/tests/imu_protocol_test.c"], ["-x", "c++"]),
    ("imu-snapshot", "cpp", ["esp32/manual_drive/tests/imu_snapshot_test.cpp"], ["-Ishared/AcImuProtocol/src"]),
    ("motor-diagnostics", "c", ["acar_control/motor_diagnostics.c", "acar_control/tests/motor_diagnostics_test.c"], []),
    ("diagnostic-protocol-c", "c", ["shared/AcDiagnosticProtocol/tests/diagnostic_protocol_test.c"], []),
    ("diagnostic-protocol-cpp", "cpp", ["shared/AcDiagnosticProtocol/tests/diagnostic_protocol_test.c"], ["-x", "c++"]),
    ("network-policy", "cpp", ["esp32/manual_drive/tests/network_policy_test.cpp"], []),
    ("espnow-protocol", "cpp", ["shared/AcEspNowProtocol/tests/esp_now_protocol_test.cpp"], ["-Ishared/AcEspNowProtocol/src"]),
    ("lidar-radio", "cpp", ["esp32/manual_drive/tests/lidar_radio_test.cpp"], ["-Ishared/AcEspNowProtocol/src", "-Ishared/AcLidarProtocol/src", "-Ishared/AcNavigationProtocol/src", "-Ishared/AcControlProtocol/src"]),
    ("espnow-families", "cpp", ["esp32/manual_drive/tests/espnow_families_test.cpp"], ["-Ishared/AcControlProtocol/src", "-Ishared/AcTelemetryProtocol/src", "-Ishared/AcRouteProtocol/src"]),
    ("odometry", "c", ["acar_control/odometry.c", "acar_control/tests/odometry_test.c"], []),
    ("navigation-protocol-c", "c", ["shared/AcNavigationProtocol/tests/navigation_protocol_test.c"], []),
    ("navigation-protocol-cpp", "cpp", ["shared/AcNavigationProtocol/tests/navigation_protocol_test.c"], ["-x", "c++"]),
    ("route-protocol-c", "c", ["shared/AcRouteProtocol/tests/route_protocol_test.c"], ["-Ishared/AcRouteProtocol/src"]),
    ("route-protocol-cpp", "cpp", ["shared/AcRouteProtocol/tests/route_protocol_test.c"], ["-x", "c++", "-Ishared/AcRouteProtocol/src"]),
    ("route-snapshot", "cpp", ["esp32/manual_drive/tests/route_snapshot_test.cpp"], ["-Ishared/AcRouteProtocol/src"]),
    ("navigation-capture", "cpp", ["esp32/manual_drive/tests/navigation_capture_test.cpp"], ["-Ishared/AcNavigationProtocol/src"]),
    ("manual-uart-budget", "c", ["acar_control/tests/manual_uart_budget_test.c"], ["-Ishared/AcImuProtocol/src"]),
    ("bt-allocation-recovery", "cpp", ["esp32/manual_drive/tests/bt_allocation_recovery_test.cpp"], []),
    ("bt-classic-inquiry-stop", "cpp", ["esp32/manual_drive/tests/bt_classic_inquiry_stop_test.cpp"], []),
    ("telemetry-lines-json", "cpp", ["esp32/manual_drive/tests/telemetry_lines_json_test.cpp"], ["-Ishared/AcTelemetryProtocol/src"]),
]


def tool_path(value, candidates):
    if value:
        found = shutil.which(str(value))
        path = Path(found or value)
        if path.is_file():
            return path.resolve()
        raise ValueError(f"Executable not found: {value}")
    for candidate in candidates:
        found = shutil.which(candidate)
        if found:
            return Path(found).resolve()
    raise ValueError(f"Executable not found; tried {', '.join(candidates)}")


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", help="Native gcc, clang, cc or Zig executable")
    parser.add_argument("--cxx", help="Native C++ compiler; not needed with Zig")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "build/host-tests")
    parser.add_argument("--gui-dir", type=Path, help="Optional independent telemetry GUI checkout to validate")
    parser.add_argument("--node", help="Node executable used with --gui-dir")
    args = parser.parse_args()
    try:
        cc = tool_path(args.compiler, ("cc", "gcc", "clang", "zig"))
        zig = cc.stem.lower() == "zig"
        cxx = cc if zig else tool_path(args.cxx, (str(cc.with_name(cc.name.replace("gcc", "g++").replace("clang", "clang++")))
                                                if cc.stem.startswith(("gcc", "clang")) else "c++", "g++", "clang++"))
        node = tool_path(args.node, ("node",)) if args.gui_dir else None
    except ValueError as error:
        parser.error(str(error))
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    receipt_path = output / "results.json"
    receipt = {"checks_passed": False, "status": "running", "hardware_access": False,
               "compiler": str(cc), "cxx": str(cxx), "tests": []}

    def save():
        receipt_path.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")

    def run(name, command, cwd=ROOT, environment=None):
        print(f"[{name}]", flush=True)
        started = time.monotonic()
        result = subprocess.run(command, cwd=cwd, env=environment, capture_output=True,
                                text=True, encoding="utf-8", errors="replace")
        log_path = output / f"{name}.log"
        log_path.write_text(result.stdout + result.stderr, encoding="utf-8")
        record = {"name": name, "passed": result.returncode == 0, "returncode": result.returncode,
                  "command": list(map(str, command)), "seconds": round(time.monotonic() - started, 3),
                  "log": str(log_path.relative_to(output))}
        receipt["tests"].append(record)
        save()
        if result.returncode:
            sys.stderr.write(result.stdout + result.stderr)
        return result.returncode == 0

    save()
    environment = os.environ.copy()
    if zig:
        environment.setdefault("ZIG_GLOBAL_CACHE_DIR", str(output / "cache-global"))
        environment.setdefault("ZIG_LOCAL_CACHE_DIR", str(output / "cache-local"))
    source_paths = {ROOT / source for _, _, sources, _ in TESTS for source in sources}
    # Headers and fake HAL definitions form part of the portable code under test.
    for directory in ("acar_control", "acar_control/tests/fake_hal", "acar_control/tests/fake_lidar_hal", "acar_control/tests/fake_cmsis", "shared/AcManualProtocol/src", "shared/AcTelemetryProtocol/src", "shared/AcDiagnosticProtocol/src", "shared/AcNavigationProtocol/src", "shared/AcImuProtocol/src", "shared/AcEspNowProtocol/src", "shared/AcControlProtocol/src", "shared/AcRouteProtocol/src", "shared/AcLidarProtocol/src"):
        source_paths.update((ROOT / directory).glob("*.h"))
    # Only portable ESP headers are test inputs. Credentials and embedded GUI
    # payloads are intentionally excluded from this source manifest.
    source_paths.update(ROOT / "esp32/manual_drive" / name for name in (
        "ManualDriveLogic.h", "BtLinkGuard.h", "RecoveryRequest.h",
        "NetworkPolicy.h", "TelemetrySnapshot.h", "NavigationCapture.h",
        "BtAllocationRecovery.h", "TelemetryLinesJson.h", "SnapshotReadClock.h",
        "ImuSnapshot.h",
        "PathSnapshot.h", "PathStartRequest.h", "RouteSnapshot.h", "ControllerHoldRequest.h",
        "ControllerGestureDiagnostics.h",
        "ControllerGuardPolicy.h", "FirmwareInfo.h", "EspNowFamilies.h",
        "LidarRelay.h", "LidarRadioPriority.h", "LidarUartFreshness.h",
    ))
    source_paths.update((ROOT / name for name in (
        "tools/run_host_tests.py", "tools/replay_motor_response.py",
        "acar_control/tests/motor_response_replay.c", "acar_control/manual_uart_stm32.c",
        "acar_control/lidar_probe.c", "acar_control/lidar_uart_stm32.c",
        "tools/verify_esp32_build.py", "Tests/test_verify_esp32_build.py",
        "tools/build_firmware.py", "Tests/test_build_lidar_profile.py",
        "tools/check_output_startup_integration.py", "acar_control/main.c",
        "tools/pure_pursuit_bench.py", "Tests/test_pure_pursuit_bench.py",
    )))
    initial_hashes = {path.relative_to(ROOT).as_posix(): sha256(path) for path in sorted(source_paths)}
    receipt["source_sha256"] = initial_hashes
    gui = args.gui_dir.resolve() if args.gui_dir else None
    gui_paths = set()
    if gui:
        gui_paths.update((gui / "public").glob("*.js"))
        gui_paths.update((gui / "tests").rglob("*.test.js"))
        gui_paths.update(path for path in (gui / "tests/fixtures").rglob("*") if path.is_file())
        gui_paths.add(gui / "package.json")
    gui_hashes = {path.relative_to(gui).as_posix(): sha256(path) for path in sorted(gui_paths)}
    receipt["gui_source_sha256"] = gui_hashes
    # Keep the encoded-frame budget test tied to the actual UART producer.
    uart_source = (ROOT / "acar_control/manual_uart_stm32.c").read_text(encoding="utf-8")
    guards = re.findall(r"length\s*\+\s*extra\s*(?:<=|>)\s*(\d+)U", uart_source)
    buffer_matches = re.search(r"transmitting\s*\[\s*AC_MANUAL_FRAME_BYTES\s*\+\s*AC_TELEMETRY_FRAME_BYTES\s*\]", uart_source)
    receipt["tests"].append({"name": "manual-uart-producer-budget-guards",
        "passed": len(guards) >= 3 and set(guards) == {"480"} and buffer_matches is not None,
        "guards_bytes": guards, "buffer_expression": "AC_MANUAL_FRAME_BYTES + AC_TELEMETRY_FRAME_BYTES"})
    save()
    for name, language, sources, flags in TESTS:
        executable = output / (name + (".exe" if os.name == "nt" else ""))
        compiler = cc if language == "c" else cxx
        command = [str(compiler)]
        if zig:
            command.append("cc" if language == "c" else "c++")
            if os.name == "nt":
                command.extend(["-target", "x86_64-windows-gnu"])
        command.extend(["-std=c11" if language == "c" else "-std=c++11", "-Wall", "-Wextra", "-Werror"])
        command.extend(flags + sources + ["-lm", "-o", str(executable)])
        if run(name + "-compile", command, environment=environment):
            run(name, [str(executable)])
    run("output-startup-integration", [sys.executable, str(ROOT / "tools/check_output_startup_integration.py"),
        "--compiler", str(cc), "--output-dir", str(output / "output-startup-integration")], environment=environment)
    run("firmware-preflight-tests", [sys.executable, "-m", "unittest", "discover",
        "-s", "Tests", "-p", "test_verify_esp32_build.py", "-v"], environment=environment)
    run("lidar-build-profile-tests", [sys.executable, "-m", "unittest", "discover",
        "-s", "Tests", "-p", "test_build_lidar_profile.py", "-v"], environment=environment)
    run("pure-pursuit-client-tests", [sys.executable, "-m", "unittest", "discover",
        "-s", "Tests", "-p", "test_pure_pursuit_bench.py", "-v"], environment=environment)
    replay = [sys.executable, str(ROOT / "tools/replay_motor_response.py"), "--compiler", str(cc),
              "--output-dir", str(output / "replay")]
    run("recorded-response-replay", replay, environment=environment)
    if gui:
        navigation_fixture = gui / "tests/fixtures/navigation_wire.txt"
        navigation_executable = output / ("navigation-protocol-c" + (".exe" if os.name == "nt" else ""))
        if navigation_fixture.is_file() and navigation_executable.is_file():
            if run("gui-navigation-fixture", [str(navigation_executable), "--emit-fixtures"]):
                actual = (output / "gui-navigation-fixture.log").read_text(encoding="utf-8")
                expected = navigation_fixture.read_text(encoding="utf-8")
                receipt["tests"].append({"name": "gui-navigation-fixture-match",
                    "passed": actual == expected, "log": "gui-navigation-fixture.log"})
                save()
        for label, library in (("diagnostic", "AcDiagnosticProtocol"), ("imu", "AcImuProtocol")):
            fixture = gui / f"tests/fixtures/{label}_wire.c"
            expected_fixture = gui / f"tests/fixtures/{label}_wire.txt"
            present = fixture.is_file() and expected_fixture.is_file()
            if label == "imu":
                receipt["tests"].append({"name": "gui-imu-fixture-present", "passed": present})
                save()
            if not present:
                continue
            name = f"gui-{label}-fixture"
            executable = output / (name + (".exe" if os.name == "nt" else ""))
            command = [str(cc)] + (["cc"] if zig else [])
            if zig and os.name == "nt":
                command.extend(["-target", "x86_64-windows-gnu"])
            command.extend(["-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-I" + str(ROOT / "shared" / library / "src"),
                            str(fixture), "-o", str(executable)])
            if run(name + "-compile", command, environment=environment):
                if run(name, [str(executable)]):
                    actual = (output / (name + ".log")).read_text(encoding="utf-8")
                    expected = expected_fixture.read_text(encoding="utf-8")
                    receipt["tests"].append({"name": name + "-match",
                        "passed": actual == expected,
                        "log": name + ".log"})
                    save()
        for source in sorted((gui / "public").glob("*.js")):
            run("gui-syntax-" + source.stem, [str(node), "--check", str(source)], cwd=gui)
        gui_tests = sorted((gui / "tests").rglob("*.test.js"))
        if not gui_tests:
            parser.error(f"No GUI test files found in {gui / 'tests'}")
        run("gui-node-tests", [str(node), "--test", *map(str, gui_tests)], cwd=gui)
    changed = [path.relative_to(ROOT).as_posix() for path in source_paths
               if sha256(path) != initial_hashes[path.relative_to(ROOT).as_posix()]]
    changed.extend("gui/" + path.relative_to(gui).as_posix() for path in gui_paths
                   if sha256(path) != gui_hashes[path.relative_to(gui).as_posix()])
    receipt["changed_during_run"] = sorted(changed)
    receipt["checks_passed"] = not changed and all(test["passed"] for test in receipt["tests"])
    receipt["status"] = "passed" if receipt["checks_passed"] else "failed"
    receipt["portable_suites"] = len(TESTS)
    receipt["gui_checked"] = bool(args.gui_dir)
    save()
    print(f"{receipt['status']}: {len(TESTS)} portable suites, recorded replay"
          f"{' and GUI checks' if args.gui_dir else ''}; receipt: {receipt_path}", flush=True)
    return 0 if receipt["checks_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
