"""Reproduce Practice 4.2 tables, CSV exports, and figures from STM32 logs.

Python 3.12; matplotlib is required only for drawing. No hardware access.
Run from any directory: python Reports/Practice4_2/analysis.py
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import statistics
import struct
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
LOCAL_DEPS = ROOT / "build" / "report_deps"
if LOCAL_DEPS.is_dir():
    sys.path.insert(0, str(LOCAL_DEPS))
os.environ.setdefault("MPLCONFIGDIR", str(ROOT / "build" / "matplotlib_cache"))

DEFAULT_TRIALS = {
    "trial_a": {
        "title": "Trial A: initial low-output PID check",
        "source": "captures/motor_LF_20261115_183411.log",
        "reference_rpm": 60.0,
        "duration_s": 5,
        "kp": 0.001,
        "ki": 0.0005,
        "kd": 0.00001,
        "feedforward": 0.0,
        "output_limit": 0.25,
        "closed_loop": True,
    },
    "open_loop": {
        "title": "Separate full-output signal-path check",
        "source": "captures/motor_LF_20261115_182648.log",
        "reference_rpm": 60.0,
        "duration_s": 1,
        "kp": 0.0,
        "ki": 0.0,
        "kd": 0.0,
        "feedforward": 1.0,
        "output_limit": 1.0,
        "closed_loop": False,
    },
}


def kvs(line: str) -> dict:
    return dict(re.findall(r"([A-Za-z_]+)=([^\s]+)", line))


def float_from_bits(text: str) -> float:
    return struct.unpack("<f", struct.pack("<I", int(text.split(",")[0])))[0]


def mean(values):
    return statistics.fmean(values) if values else None


def rms(values):
    return math.sqrt(mean([v * v for v in values])) if values else None


def parse_log(path: Path):
    lines = path.read_text(encoding="utf-8-sig").splitlines()
    frames = {}
    current_t = None
    commands = []
    acknowledgements = []
    pending_command = None
    cfg = None
    for number, line in enumerate(lines, 1):
        if line.startswith("> "):
            command = line[2:]
            commands.append({"command": command, "line": number, "preceding_frame_ms": current_t})
            pending_command = command
            if command.startswith("CFG LF "):
                values = [float(v) for v in command.split()[2:]]
                cfg = dict(zip(("counts_per_revolution", "encoder_sign", "phase", "kp", "ki", "kd", "feedforward", "output_limit", "derivative_filter_s"), values))
            continue
        if line.startswith("ack "):
            acknowledgements.append({"command": pending_command, "response": line, "line": number})
            pending_command = None
            continue
        if line.startswith("t="):
            current_t = int(kvs(line)["t"])
            frame = frames.setdefault(current_t, {"timestamp_ms": current_t})
            frame["raw_line"] = number
            count = re.search(r"\bLF=(-?\d+) A/B=(\d)/(\d) err=(\d+)", line)
            if count:
                frame.update(position_counts=int(count[1]), channel_a=int(count[2]), channel_b=int(count[3]), encoder_read_errors=int(count[4]))
            continue
        fields = kvs(line)
        if line.startswith("control ") and current_t is not None:
            frame = frames.setdefault(current_t, {"timestamp_ms": current_t})
            frame.update(state=int(fields["state"]), faults=int(fields["faults"]), driver_flags=int(fields["drivers"]))
        elif line.startswith("pid "):
            timestamp = int(fields["t"])
            frame = frames.setdefault(timestamp, {"timestamp_ms": timestamp})
            frame.update(kp=float_from_bits(fields["kp_bits"]), ki=float_from_bits(fields["ki_bits"]), kd=float_from_bits(fields["kd_bits"]))
        elif line.startswith("loop "):
            timestamp = int(fields["t"])
            frame = frames.setdefault(timestamp, {"timestamp_ms": timestamp})
            frame.update(reference_rpm=int(fields["ref_milli"]) / 1000,
                         ramp_reference_rpm=int(fields["ramp_milli"]) / 1000,
                         measured_rpm=int(fields["measured_milli"]) / 1000,
                         control_error_rpm=int(fields["error_milli"]) / 1000,
                         duty_fraction=int(fields["duty_milli"]) / 1000,
                         valid=int(fields["valid"]), loop_line=number)
        elif line.startswith("link "):
            timestamp = int(fields["t"])
            frame = frames.setdefault(timestamp, {"timestamp_ms": timestamp})
            for key in ("uart_errors", "isr_bits", "rearm_failures", "tick_max_cycles"):
                frame[key] = int(fields[key])

    rows = sorted((r for r in frames.values() if "loop_line" in r), key=lambda r: r["timestamp_ms"])
    assert rows, f"No loop telemetry in {path}"
    assert len({r["timestamp_ms"] for r in rows}) == len(rows)
    active = [r for r in rows if r.get("state") in (1, 2) and r["reference_rpm"] > 0]
    assert active, f"No active control samples in {path}"
    origin = active[0]["timestamp_ms"]
    for row in rows:
        row["time_from_first_active_sample_s"] = (row["timestamp_ms"] - origin) / 1000
        row["requested_error_rpm"] = row["reference_rpm"] - row["measured_rpm"]
        row["active"] = row in active
        assert abs(row["control_error_rpm"] - (row["ramp_reference_rpm"] - row["measured_rpm"])) <= 0.0021, f"Error mismatch at {row['timestamp_ms']}"
    return rows, active, commands, acknowledgements, cfg


def analyze(key: str, spec: dict):
    path = ROOT / spec["source"]
    rows, active, commands, acks, config = parse_log(path)
    assert config is not None
    for field in ("kp", "ki", "kd", "feedforward", "output_limit"):
        assert math.isclose(config[field], spec[field], rel_tol=1e-6, abs_tol=1e-10), (key, field, config[field], spec[field])
    end_ms = active[-1]["timestamp_ms"]
    tail = [r for r in active if r["timestamp_ms"] >= end_ms - 2000]
    count_interval_s = (tail[-1]["timestamp_ms"] - tail[0]["timestamp_ms"]) / 1000
    count_delta = tail[-1]["position_counts"] - tail[0]["position_counts"]
    count_averaged_speed = config["encoder_sign"] * count_delta * 60 / (config["counts_per_revolution"] * count_interval_s)
    errors = [r["requested_error_rpm"] for r in tail]
    speeds = [r["measured_rpm"] for r in tail]
    active_speed = [r["measured_rpm"] for r in active]
    gaps = [(b["timestamp_ms"] - a["timestamp_ms"]) / 1000 for a, b in zip(rows, rows[1:])]
    saturation = [r["duty_fraction"] >= config["output_limit"] - 0.0005 for r in active]
    band = 0.05 * spec["reference_rpm"]
    settling = None
    if spec["closed_loop"]:
        for i, row in enumerate(active):
            if end_ms - row["timestamp_ms"] < 1000:
                break
            if abs(row["ramp_reference_rpm"] - spec["reference_rpm"]) < 0.001 and all(abs(r["requested_error_rpm"]) <= band for r in active[i:]):
                settling = row["time_from_first_active_sample_s"]
                break
    post_stop = [r for r in rows if r["timestamp_ms"] > end_ms and r.get("state") == 0 and r["duty_fraction"] == 0]
    zero_speed_post = [r for r in post_stop if abs(r["measured_rpm"]) < 0.001]
    final_ack = bool(commands[-1]["command"] == "STOP" and acks[-1]["command"] == "STOP" and acks[-1]["response"] == "ack OK")
    csv_path = HERE / "data" / f"{key}.csv"
    columns = ["timestamp_ms", "time_from_first_active_sample_s", "active", "state", "reference_rpm", "ramp_reference_rpm", "measured_rpm", "control_error_rpm", "requested_error_rpm", "duty_fraction", "valid", "position_counts", "channel_a", "channel_b", "encoder_read_errors", "faults", "driver_flags", "uart_errors", "isr_bits", "rearm_failures", "tick_max_cycles", "kp", "ki", "kd", "raw_line", "loop_line"]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows({k: row.get(k, "") for k in columns} for row in rows)
    metrics = {
        "title": spec["title"], "closed_loop": spec["closed_loop"],
        "config": config,
        "requested_reference_rpm": spec["reference_rpm"], "requested_run_duration_s": spec["duration_s"],
        "telemetry": {"all_loop_samples": len(rows), "active_samples": len(active), "observed_active_span_s": (end_ms - active[0]["timestamp_ms"]) / 1000,
                      "interval_mean_s": mean(gaps), "interval_min_s": min(gaps), "interval_max_s": max(gaps), "rate_mean_hz": 1 / mean(gaps),
                      "nominal_control_period_s": 0.01, "nominal_telemetry_period_s": 0.2},
        "active_window": {"min_speed_rpm": min(active_speed), "max_speed_rpm": max(active_speed), "mean_speed_rpm": mean(active_speed),
                          "min_duty_percent": min(r["duty_fraction"] for r in active) * 100, "max_duty_percent": max(r["duty_fraction"] for r in active) * 100,
                          "saturated_exported_sample_count": sum(saturation), "saturated_exported_sample_fraction": mean(saturation),
                          "max_absolute_control_error_rpm": max(abs(r["control_error_rpm"]) for r in active),
                          "peak_overshoot_rpm": max(0, max(active_speed) - spec["reference_rpm"]) if spec["closed_loop"] else None,
                          "observed_settling_time_s": settling, "settling_band_rpm": band if spec["closed_loop"] else None},
        "final_2s": {"sample_count": len(tail), "observed_span_s": (tail[-1]["timestamp_ms"] - tail[0]["timestamp_ms"]) / 1000,
                     "count_delta": count_delta, "count_interval_s": count_interval_s,
                     "count_averaged_speed_rpm": count_averaged_speed,
                     "count_averaged_requested_error_rpm": spec["reference_rpm"] - count_averaged_speed if spec["closed_loop"] else None,
                     "mean_speed_rpm": mean(speeds), "speed_standard_deviation_rpm": statistics.pstdev(speeds),
                     "mean_requested_error_rpm": mean(errors), "root_mean_square_requested_error_rpm": rms(errors),
                     "mean_absolute_requested_error_rpm": mean([abs(e) for e in errors]), "mean_duty_percent": mean([r["duty_fraction"] for r in tail]) * 100,
                     "definition": "Count-averaged speed uses cumulative position change over the observed interval. Other statistics are unweighted exported instantaneous-speed samples in the final two seconds of active telemetry; they do not cover every 100 Hz controller update."},
        "checks": {"commands": len(commands), "ok_acknowledgements": sum(a["response"] == "ack OK" for a in acks),
                   "error_acknowledgements": sum(a["response"] == "ack ERROR" for a in acks), "all_commands_acknowledged_ok": len(commands) == len(acks) and all(a["response"] == "ack OK" for a in acks),
                   "final_stop_acknowledged": final_ack, "post_stop_zero_output_samples": len(post_stop), "post_stop_zero_speed_samples": len(zero_speed_post),
                   "invalid_loop_samples": sum(not r["valid"] for r in rows), "max_supervisor_faults": max(r.get("faults", 0) for r in rows),
                   "max_encoder_read_errors": max(r.get("encoder_read_errors", 0) for r in rows), "max_uart_errors": max(r.get("uart_errors", 0) for r in rows),
                   "max_uart_rearm_failures": max(r.get("rearm_failures", 0) for r in rows), "max_uart_isr_error_bits": max(r.get("isr_bits", 0) for r in rows),
                   "maximum_observed_control_tick_cycles": max(r.get("tick_max_cycles", 0) for r in rows),
                   "maximum_observed_control_tick_us_at_64MHz": max(r.get("tick_max_cycles", 0) for r in rows) / 64},
        "files": {"raw_log": spec["source"], "original_capture_path": spec.get("original_source", spec["source"]), "raw_log_sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "csv": f"data/{key}.csv", "figure": f"figures/{key}.png" if spec["closed_loop"] else None},
        "qualifications": ["Speed uses the existing manual calibration of 1132.1 counts per output-shaft revolution.",
                           "Exported telemetry is approximately 5 Hz; controller calculations run nominally at 100 Hz.",
                           "Driver supply was set nominally to 12 V; terminal voltage and current were not measured during this session.",
                           "DRV8871 does not expose an external fault pin in this setup; zero software driver flags do not establish absence of internal protection."]
    }
    if not spec["closed_loop"]:
        metrics["qualifications"].append("Feedforward-only pulse; the numerical 60 RPM protocol field was not a regulated speed target.")
        for field in ("mean_requested_error_rpm", "root_mean_square_requested_error_rpm", "mean_absolute_requested_error_rpm"):
            metrics["final_2s"][field] = None
    return metrics, rows


def plot_trial(key: str, spec: dict, metrics: dict, rows: list):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MultipleLocator

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.titlesize": 11, "axes.labelsize": 10,
                         "savefig.facecolor": "white"})
    fig, axes = plt.subplots(3, 1, figsize=(8.4, 7.2), sharex=True,
                             gridspec_kw={"height_ratios": [1.4, 1, 1]})
    x = [r["time_from_first_active_sample_s"] for r in rows]
    speed = [r["measured_rpm"] for r in rows]
    ref = [r["reference_rpm"] for r in rows]
    ramp = [r["ramp_reference_rpm"] for r in rows]
    l1, = axes[0].step(x, ref, where="post", color="#303848", linestyle="--", linewidth=1.5, label="Requested reference")
    l2, = axes[0].plot(x, ramp, color="#b2680d", linestyle=":", linewidth=1.5, label="Ramped reference")
    l3, = axes[0].plot(x, speed, color="#1266b4", marker="o", markersize=3.2, linewidth=1.3, label="Measured speed")
    axes[0].set_ylabel("Speed\n(revolutions/minute)")
    axes[0].set_ylim(bottom=-8, top=max(80, spec["reference_rpm"] * 1.15, max(speed) * 1.12))
    axes[1].plot(x, [r["control_error_rpm"] for r in rows], color="#88489c", marker="o", markersize=3.2, linewidth=1.3)
    axes[1].axhline(0, color="#676f77", linewidth=0.7)
    axes[1].set_ylabel("Control error\n(revolutions/minute)")
    axes[2].plot(x, [r["duty_fraction"] * 100 for r in rows], color="#177c67", marker="o", markersize=3.2, linewidth=1.3)
    axes[2].axhline(spec["output_limit"] * 100, color="#a14d1e", linestyle="--", linewidth=1, label="Output limit")
    axes[2].set_ylabel("Duty cycle (%)")
    axes[2].set_ylim(-2, max(30, spec["output_limit"] * 105))
    axes[2].set_xlabel("Time from first active telemetry sample (seconds)")
    for ax in axes:
        ax.grid(True, color="#dce2e7", linewidth=0.6)
        ax.set_axisbelow(True)
        ax.xaxis.set_major_locator(MultipleLocator(1))
    first_disarmed = next((r for r in rows if r["time_from_first_active_sample_s"] > 0 and r.get("state") == 0), None)
    if first_disarmed:
        stop_t = first_disarmed["time_from_first_active_sample_s"]
        for ax in axes:
            ax.axvline(stop_t, color="#969fa5", linestyle="--", linewidth=0.8)
        axes[2].annotate("First stopped-state sample", xy=(stop_t, 0), xytext=(stop_t - 2.4, 24), fontsize=8,
                         arrowprops={"arrowstyle": "->", "color": "#666666"}, color="#555555")
    fig.suptitle(spec["title"], x=0.13, ha="left", fontsize=13, fontweight="bold", y=0.985)
    fig.legend(handles=[l1, l2, l3], loc="upper center", bbox_to_anchor=(0.54, 0.94), ncol=3, frameon=False, fontsize=9)
    axes[2].legend(loc="upper left", bbox_to_anchor=(0, -0.37), frameon=False, fontsize=8)
    fig.text(0.13, 0.012, "Markers are exported measurements (~5 Hz). Lines guide the eye; control runs at 100 Hz.", fontsize=8, color="#4c5963")
    fig.subplots_adjust(left=0.16, right=0.98, top=0.86, bottom=0.14, hspace=0.2)
    fig.savefig(HERE / "figures" / f"{key}.png", dpi=220)
    fig.savefig(HERE / "figures" / f"{key}.pdf")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial-b", help="Workspace-relative raw log of the 200 RPM, 8-second trial.")
    parser.add_argument("--no-plots", action="store_true")
    args = parser.parse_args()
    (HERE / "data").mkdir(parents=True, exist_ok=True)
    (HERE / "figures").mkdir(parents=True, exist_ok=True)
    trials = dict(DEFAULT_TRIALS)
    manifest = HERE / "data" / "trial_manifest.json"
    if args.trial_b:
        trials["trial_b"] = {"title": "Trial B: initial PID with full output range", "source": args.trial_b,
                             "reference_rpm": 200.0, "duration_s": 8, "kp": 0.003, "ki": 0.005, "kd": 0.00001,
                             "feedforward": 0.0, "output_limit": 1.0, "closed_loop": True}
    elif manifest.exists():
        trials = json.loads(manifest.read_text(encoding="utf-8"))
    raw_directory = HERE / "data" / "raw"
    raw_directory.mkdir(parents=True, exist_ok=True)
    for key, spec in trials.items():
        original = ROOT / spec["source"]
        bundled = raw_directory / f"{key}.log"
        spec["original_source"] = spec.get("original_source", spec["source"])
        if original.exists() and original.resolve() != bundled.resolve():
            bundled.write_bytes(original.read_bytes())
        elif not bundled.exists():
            raise FileNotFoundError(f"Neither original nor bundled log is available: {original}")
        spec["source"] = bundled.relative_to(ROOT).as_posix()
    manifest.write_text(json.dumps(trials, indent=2) + "\n", encoding="utf-8")
    metrics = {"date_local": "2026-11-15", "timezone": "America/Mexico_City", "wheel": "front left",
               "board": "NUCLEO-H753ZI / STM32H753ZIT6", "driver": "DRV8871", "motor": "GM25-370",
               "nominal_instantaneous_speed_increment_rpm_per_count": 60 / (1132.1 * 0.01),
               "gains_status": "provisional, not optimized", "trials": {}}
    for key, spec in trials.items():
        result, rows = analyze(key, spec)
        metrics["trials"][key] = result
        if not args.no_plots and spec["closed_loop"]:
            plot_trial(key, spec, result, rows)
    (HERE / "data" / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({k: {"speed_peak": v["active_window"]["max_speed_rpm"], "last_2s": v["final_2s"], "checks": v["checks"]} for k, v in metrics["trials"].items()}, indent=2))


if __name__ == "__main__":
    main()
