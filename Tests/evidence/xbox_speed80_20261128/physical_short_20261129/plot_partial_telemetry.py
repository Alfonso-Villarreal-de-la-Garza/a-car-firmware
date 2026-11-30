"""Reproduce the static figure from the curated CSV files, without interpolation.

Run with Python and matplotlib; all inputs and output are beside this script.
"""
from collections import defaultdict
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


HERE = Path(__file__).resolve().parent
EVIDENCE = json.loads((HERE / "evidence.json").read_text(encoding="utf-8"))
for name, digest in EVIDENCE["files_sha256"].items():
    if hashlib.sha256((HERE / name).read_bytes()).hexdigest() != digest:
        raise RuntimeError(f"Curated input hash mismatch: {name}")


def read_csv(name):
    with (HERE / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


nav = read_csv("navigation_samples.csv")
wheels = read_csv("wheel_samples.csv")
route = read_csv("planned_route_relative.csv")
terminal = EVIDENCE["first_observed_complete"]
complete = next(row for row in nav if row["phase_name"] == "complete")
internal_mm = terminal["estimated_distance_to_route_home_m"] * 1000
internal_heading = terminal["estimated_heading_error_vs_route_home_deg"]
physical_cm = [v * 100 for v in terminal["external_distance_error_m"]["approximate_range"]]

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10,
    "axes.titleweight": "bold", "axes.titlesize": 11,
    "axes.labelcolor": "#283d52", "text.color": "#20364b",
    "axes.edgecolor": "#a8b5bf", "xtick.color": "#536879",
    "ytick.color": "#536879", "grid.color": "#dce3e9",
    "grid.alpha": .8, "axes.spines.top": False, "axes.spines.right": False,
    "savefig.facecolor": "white", "figure.facecolor": "white",
})
fig = plt.figure(figsize=(13.5, 7.8), layout=None)
grid = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.6],
                       left=.062, right=.975, top=.79, bottom=.25, wspace=.24)
ax_map = fig.add_subplot(grid[0, 0])
ax_rpm = fig.add_subplot(grid[0, 1])

fig.text(.062, .948, "SHORT FIGURE | PARTIAL TELEMETRY", fontsize=18, weight="bold")
fig.text(.062, .908, "29 November 2026  ·  4 stored checkpoints  ·  21 received snapshots",
         fontsize=11, color="#536879")
fig.text(.062, .864,
         "Firmware reported COMPLETE; a team member confirmed the new figure finished. "
         "Most of the motion was not captured.", fontsize=10)

# The closed line represents the stored plan only. Observed poses remain discrete.
# Match the live GUI: forward +X is up; +Y is left.
rx = [-float(row["relative_y_m"]) for row in route]
ry = [float(row["relative_x_m"]) for row in route]
ax_map.plot(rx + [rx[0]], ry + [ry[0]], "--", color="#889aa8", lw=1.8,
            label="Stored polygon (plan)", zorder=1)
ax_map.scatter(rx, ry, s=90, facecolor="white", edgecolor="#889aa8", zorder=2)
offsets = [(-17, -17), (-17, 9), (8, 9), (8, -14)]
for row, dxdy in zip(route, offsets):
    ax_map.annotate(row["checkpoint"],
                    (-float(row["relative_y_m"]), float(row["relative_x_m"])),
                    xytext=dxdy, textcoords="offset points", weight="bold", fontsize=10)
running = [row for row in nav if row["phase_name"] != "complete"]
ax_map.scatter([-float(row["relative_y_m"]) for row in running],
               [float(row["relative_x_m"]) for row in running],
               marker="o", color="#087f8c", s=28, alpha=.8,
               label="Captured fused positions", zorder=3)
cx, cy = -float(complete["relative_y_m"]), float(complete["relative_x_m"])
ax_map.scatter([cx], [cy], marker="*", color="#d18822", edgecolor="#8b570f",
               linewidth=.7, s=170, label="First COMPLETE estimate", zorder=5)
ax_map.annotate("COMPLETE", (cx, cy), xytext=(16, -34),
                textcoords="offset points", color="#9b661b", fontsize=9,
                arrowprops={"arrowstyle": "-", "color": "#9b661b", "lw": .8})
ax_map.set_title("Stored route and discrete fused positions", loc="left", pad=12)
ax_map.set(xlabel="−Y [m] · right", ylabel="+X [m] · forward",
           xlim=(-.10, .72), ylim=(-.10, .72))
ax_map.set_aspect("equal", adjustable="box")
ax_map.grid(True, lw=.7)
ax_map.legend(loc="center", bbox_to_anchor=(.50, .47), frameon=True,
              facecolor="white", edgecolor="#e0e6eb", framealpha=.96,
              fontsize=8.7, borderpad=.8, labelspacing=.7)

# Data are grouped by the canonical continuity identifier. Lines are never
# extended across groups or capture windows; isolated records remain markers.
colors = {"lf": "#0072b2", "rf": "#d55e00", "lb": "#009e73", "rb": "#a45a9e"}
groups = defaultdict(list)
for row in wheels:
    groups[(row["wheel"], row["capture_window"], row["continuous_group"])].append(row)
for (wheel, _, _), rows in groups.items():
    rows.sort(key=lambda row: float(row["time_from_first_observation_s"]))
    t = [float(row["time_from_first_observation_s"]) for row in rows]
    ax_rpm.plot(t, [float(row["reference_rpm"]) for row in rows],
                color=colors[wheel], linestyle="--", lw=1.0, marker="s",
                markersize=3.7, markerfacecolor="white", markeredgewidth=.9, zorder=3)
    ax_rpm.plot(t, [float(row["measured_rpm"]) for row in rows],
                color=colors[wheel], linestyle="-", lw=1.2, marker="o",
                markersize=3.4, alpha=.85, zorder=4)

end_first = max(float(row["time_from_first_observation_s"]) for row in nav if row["capture_window"] == "1")
start_second = min(float(row["time_from_first_observation_s"]) for row in nav if row["capture_window"] == "2")
ax_rpm.axvspan(end_first, start_second, color="#eef1f4", zorder=0)
ax_rpm.text((end_first + start_second) / 2, 9.5,
            "NO CAPTURE BETWEEN WINDOWS\n"
            f"{EVIDENCE['coverage']['host_recording_gap_s']:.2f} s host recording gap\n"
            f"{(start_second-end_first):.2f} s between navigation samples",
            ha="center", va="center", color="#687984", fontsize=9.2, linespacing=1.7)
ax_rpm.annotate("Later captured speeds\nand outputs are zero", (83.7, 0),
                xytext=(75, -14), color="#536879", fontsize=8.7, ha="center",
                arrowprops={"arrowstyle": "->", "color": "#7b8a96", "lw": .8})
ax_rpm.set_title("Wheel speed and PID reference | captured records only", loc="left", pad=12)
ax_rpm.set(xlabel="STM32 time since first navigation sample [s]",
           ylabel="Signed wheel speed [rev/min]", xlim=(-2, 89), ylim=(-19, 20))
ax_rpm.set_yticks([-15, -10, -5, 0, 5, 10, 15, 20])
ax_rpm.grid(True, lw=.7)
wheel_legend = [Line2D([0], [0], color=color, lw=2, label=wheel.upper()) for wheel, color in colors.items()]
style_legend = [Line2D([0], [0], color="#536879", marker="o", lw=1.1, markersize=4, label="Measured"),
                Line2D([0], [0], color="#536879", marker="s", markerfacecolor="white",
                       linestyle="--", lw=1.1, markersize=4, label="PID reference")]
ax_rpm.legend(handles=wheel_legend + style_legend, loc="upper right",
              ncol=3, frameon=True, facecolor="white", edgecolor="#e0e6eb",
              framealpha=.96, fontsize=8.7, borderpad=.8, columnspacing=1.7)

fig.text(.062, .134,
         f"First COMPLETE fused estimate: {internal_mm:.2f} mm from origin; {internal_heading:+.3f}° from initial heading.",
         fontsize=10.3, weight="bold", color="#087580")
fig.text(.062, .104,
         f"Team member's physical estimate: about 1–2 in (about {physical_cm[0]:.1f}–{physical_cm[1]:.1f} cm). "
         "Physical heading error was not reported.", fontsize=10)
fig.text(.062, .063,
         "Markers are received samples, not a reconstructed trajectory. The dashed polygon is the stored plan in the encoder–IMU frame.",
         fontsize=8.1, color="#647481")
fig.text(.062, .039,
         f"Captured peak |wheel speed|: {EVIDENCE['observed_control_ranges']['measured_rpm']['maximum_absolute']:.3f} rev/min. "
         "This short test does not qualify 264 rev/min, 0.94 m/s, repeatability or long-route accuracy.",
         fontsize=8.1, color="#647481")

output = HERE / "partial_telemetry_summary.png"
fig.savefig(output, dpi=180)
plt.close(fig)
print(output)
