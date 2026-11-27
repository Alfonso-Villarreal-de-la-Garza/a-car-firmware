"""Build a reproducible local occupancy-map rehearsal from recorded L1 scans.

No serial port, MCU, network, or third-party Python packages are used. The
reference is frozen before the temporal holdout is scored. It is a sensor-frame
static-session prototype, not SLAM or an absolute accuracy measurement.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
from pathlib import Path
from statistics import median


ROOT = Path(__file__).resolve().parents[1]
FRAME_ID = "lidar_local_reference"
LINE = re.compile(rb"^@([^*\r\n]+)\*([0-9A-Fa-f]{4})$")


def crc16(body: bytes) -> int:
    crc = 0xFFFF
    for byte in body:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def read_clouds(raw: bytes) -> tuple[list[dict], dict]:
    """Reassemble ordered, CRC-valid triplets with a single common identity.

    This is a file replay: host arrival timestamps are not recorded, so a
    first-to-last-fragment reception deadline cannot be verified offline.
    """
    clouds, pending = [], None
    counts = {"lidar_lines": 0, "bad_lines": 0, "abandoned_clouds": 0,
              "complete_clouds": 0, "duplicate_clouds": 0}
    last = None
    for line in raw.splitlines():
        if not line.startswith(b"@L1,"):
            continue
        counts["lidar_lines"] += 1
        match = LINE.fullmatch(line)
        if not match or crc16(match[1]) != int(match[2], 16):
            counts["bad_lines"] += 1
            if pending:
                counts["abandoned_clouds"] += 1
            pending = None
            continue
        fields = match[1].split(b",")
        if (len(fields) != 10 or any(not re.fullmatch(rb"\d{1,10}", f) for f in fields[1:9])
                or not re.fullmatch(rb"[0-9A-F]{240}", fields[9])):
            counts["bad_lines"] += 1
            pending = None
            continue
        boot, probe, seq, time_ms, part, parts, start, count = map(int, fields[1:9])
        if (any(x > 0xFFFFFFFF for x in (boot, probe, seq, time_ms))
                or not boot or not probe or not seq or parts != 3 or part not in range(3)
                or start != part * 60 or count != 60):
            counts["bad_lines"] += 1
            pending = None
            continue
        key = (boot, probe, seq, time_ms)
        values = [int(fields[9][i:i + 4], 16) for i in range(0, 240, 4)]
        if part == 0:
            if pending:
                counts["abandoned_clouds"] += 1
            pending = {"key": key, "parts": [values]}
        elif pending and pending["key"] == key and part == len(pending["parts"]):
            pending["parts"].append(values)
        else:
            counts["bad_lines"] += 1
            pending = None
            continue
        if len(pending["parts"]) != 3:
            continue
        if key == last:
            counts["duplicate_clouds"] += 1
        else:
            if last and (key[:2] != last[:2] or not 0 < ((seq - last[2]) & 0xFFFFFFFF) < 0x80000000
                         or not 0 < ((time_ms - last[3]) & 0xFFFFFFFF) < 0x80000000):
                raise ValueError("Capture must contain one ordered boot/probe session")
            clouds.append({"boot_id": boot, "probe": probe, "seq": seq, "time_ms": time_ms,
                           "ranges_q2": sum(pending["parts"], [])})
            last = key
        pending = None
    if pending:
        counts["abandoned_clouds"] += 1
    counts["complete_clouds"] = len(clouds)
    if counts["bad_lines"] or counts["abandoned_clouds"]:
        raise ValueError(f"Incomplete/corrupted input rejected: {counts}")
    return clouds, counts


def points_from_cloud(cloud: dict, max_range_m: float = 12.0) -> list[tuple[float, float]]:
    points = []
    for index, q2 in enumerate(cloud["ranges_q2"]):
        radius = q2 / 4000.0
        if q2 == 0 or radius > max_range_m:
            continue
        angle = math.radians(2 * index + 1)
        points.append((radius * math.sin(angle), radius * math.cos(angle)))
    return points


def cell_for(grid: dict, x: float, y: float) -> tuple[int, int] | None:
    col = math.floor((x - grid["origin_m"][0]) / grid["resolution_m"])
    row = math.floor((y - grid["origin_m"][1]) / grid["resolution_m"])
    if 0 <= col < grid["width"] and 0 <= row < grid["height"]:
        return col, row
    return None


def ray_cells(start: tuple[int, int], end: tuple[int, int]):
    """Integer Bresenham: only traversed cells, no fan/wedge flood fill."""
    x, y = start
    xe, ye = end
    dx, dy = abs(xe - x), -abs(ye - y)
    sx, sy = (1 if x < xe else -1), (1 if y < ye else -1)
    error = dx + dy
    while True:
        yield x, y
        if (x, y) == (xe, ye):
            break
        twice = 2 * error
        if twice >= dy:
            error += dy
            x += sx
        if twice <= dx:
            error += dx
            y += sy


def build_grid(clouds: list[dict], resolution: float = 0.1, half_extent: float = 12.5) -> dict:
    size = math.ceil(2 * half_extent / resolution)
    grid = {"resolution_m": resolution, "width": size, "height": size,
            "origin_m": [-half_extent, -half_extent], "row_order": "x fastest, y increasing",
            "values": {"unknown_or_uncertain": -1, "free": 0, "occupied": 100}}
    log_odds, observations = [0.0] * (size * size), [0] * (size * size)
    start = cell_for(grid, 0.0, 0.0)
    hit_increment, miss_increment = math.log(0.7 / 0.3), math.log(0.4 / 0.6)
    for cloud in clouds:
        hits, frees = set(), set()
        for x, y in points_from_cloud(cloud):
            end = cell_for(grid, x, y)
            if end is None:
                continue
            cells = list(ray_cells(start, end))
            hits.add(end[1] * size + end[0])
            frees.update(row * size + col for col, row in cells[:-1])
        # An endpoint in this scan must not be cleared by another ray in it.
        for indices, increment in ((frees - hits, miss_increment), (hits, hit_increment)):
            for index in indices:
                observations[index] += 1
                log_odds[index] = max(-3.5, min(3.5, log_odds[index] + increment))
    occupied_threshold = math.log(0.65 / 0.35)
    free_threshold = math.log(0.35 / 0.65)
    grid["data"] = [100 if seen >= 3 and value >= occupied_threshold else
                    0 if seen >= 3 and value <= free_threshold else -1
                    for value, seen in zip(log_odds, observations)]
    return grid


def occupied_centers(grid: dict) -> list[tuple[float, float]]:
    res, width = grid["resolution_m"], grid["width"]
    return [(grid["origin_m"][0] + (i % width + 0.5) * res,
             grid["origin_m"][1] + (i // width + 0.5) * res)
            for i, state in enumerate(grid["data"]) if state == 100]


def compare_points(grid: dict, points: list, tolerance: float = 0.2,
                   dx: float = 0.0, dy: float = 0.0, yaw_deg: float = 0.0) -> dict:
    centers = occupied_centers(grid)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    distances, unknown = [], 0
    for px, py in points:
        x, y = c * px - s * py + dx, s * px + c * py + dy
        cell = cell_for(grid, x, y)
        if cell is None or grid["data"][cell[1] * grid["width"] + cell[0]] == -1:
            unknown += 1
            continue
        distances.append(min((math.hypot(x - ox, y - oy) for ox, oy in centers), default=math.inf))
    matched = sum(d <= tolerance for d in distances)
    coverage = 100 * len(distances) / len(points) if points else 0
    return {"points": len(points), "known_points": len(distances), "unknown_points": unknown,
            "matched_known_points": matched,
            "known_coverage_percent": round(coverage, 2) if points else None,
            "within_tolerance_percent_of_known": round(100 * matched / len(distances), 2) if distances else None,
            "map_support_percent_of_all": round(100 * matched / len(points), 2) if points else None,
            "overlap_status": "sufficient_for_prototype_comparison" if coverage >= 50 else "insufficient_overlap",
            "minimum_overlap_percent_provisional": 50,
            "median_distance_m": round(median(distances), 4) if distances and centers else None,
            "tolerance_m": tolerance, "synthetic_transform": {"dx_m": dx, "dy_m": dy, "yaw_deg_ccw": yaw_deg}}


def save_pgm(grid: dict, path: Path):
    # Image rows run downward; map rows run upward. Flip exactly once.
    width, height = grid["width"], grid["height"]
    shades = {-1: 205, 0: 254, 100: 0}
    pixels = bytes(shades[grid["data"][row * width + col]]
                   for row in reversed(range(height)) for col in range(width))
    path.write_bytes(f"P5\n# A-CAR local recorded-data prototype\n{width} {height}\n255\n".encode() + pixels)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, default=ROOT / "Tests/evidence/lidar_gui_20261126/rx_drain_30s.log")
    parser.add_argument("--output", type=Path, default=ROOT / "Reports/LidarMapTest")
    args = parser.parse_args()
    raw = args.capture.read_bytes()
    clouds, input_checks = read_clouds(raw)
    if len(clouds) < 10:
        raise ValueError("At least ten complete clouds are required")
    split = len(clouds) // 2
    reference, holdout = clouds[:split], clouds[split:]
    grid = build_grid(reference)
    scans = [{"seq": cloud["seq"], "time_ms": cloud["time_ms"],
              "points": [[round(x, 6), round(y, 6)] for x, y in points_from_cloud(cloud)]}
             for cloud in holdout]
    all_points = [point for scan in scans for point in scan["points"]]
    try:
        source_path = args.capture.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        source_path = args.capture.name
    payload = {
        "schema": "acar.offline-lidar-test/v1", "map_id": "lidar-local-test-2026-11-26",
        "status": "recorded stationary-session prototype; not SLAM or ground truth",
        "frame": {"id": FRAME_ID, "units": "m", "x_positive": "sensor right at 90 degrees",
                  "y_positive": "sensor zero direction, displayed up", "yaw_positive": "CCW",
                  "sensor_pose_m_rad": [0, 0, 0], "robot_extrinsics": None,
                  "assumption": "Sensor remains at the same position and orientation for entire capture"},
        "source": {"relative_path": source_path, "sha256": hashlib.sha256(raw).hexdigest(),
                   "boot_id": clouds[0]["boot_id"], "probe": clouds[0]["probe"],
                   "input_checks": input_checks, "arrival_deadline_check": "not possible in untimestamped text replay",
                   "angle_model": "180 nearest-return sectors, 2 deg wide, rendered at 2*i+1 deg clockwise from sensor zero",
                   "distance_conversion": "metres = q2 / 4000", "max_accepted_range_m": 12.0},
        "split": {"reference_clouds": len(reference), "comparison_clouds": len(holdout),
                  "reference_seq": [reference[0]["seq"], reference[-1]["seq"]],
                  "comparison_seq": [holdout[0]["seq"], holdout[-1]["seq"]],
                  "reference_time_ms": [reference[0]["time_ms"], reference[-1]["time_ms"]],
                  "comparison_time_ms": [holdout[0]["time_ms"], holdout[-1]["time_ms"]],
                  "independent_physical_session": False},
        "mapping": {"method": "per-scan cell evidence, capped log odds, endpoint priority within each scan",
                    "p_hit": 0.7, "p_miss": 0.4, "log_odds_limit": 3.5,
                    "occupied_threshold": 0.65, "free_threshold": 0.35, "minimum_observations": 3,
                    "zero_return": "skip; no free-space ray", "unobserved": "unknown",
                    "probabilities": "provisional inverse-model parameters, not calibrated likelihoods",
                    "motion_compensation": False, "scan_matching": False},
        "grid": grid, "comparison": {"tolerance_m": 0.2, "scans": scans},
        "summary": {"grid_counts": {str(state): grid["data"].count(state) for state in (-1, 0, 100)},
                    "holdout": compare_points(grid, all_points),
                    "synthetic_shift_0_5_m": compare_points(grid, all_points, dx=0.5),
                    "meaning": "Temporal same-session consistency only; no absolute position/range accuracy claim"},
    }
    args.output.mkdir(parents=True, exist_ok=True)
    encoded = json.dumps(payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    (args.output / "map_test.json").write_text(encoded + "\n", encoding="utf-8")
    (args.output / "metrics.json").write_text(json.dumps({"source": payload["source"], "split": payload["split"],
                                                        "summary": payload["summary"]}, indent=2) + "\n", encoding="utf-8")
    save_pgm(grid, args.output / "map_test.pgm")
    (args.output / "map_test.yaml").write_text(
        "# Static prototype only; frame_id lidar_local_reference, not robot/world aligned\n"
        "image: map_test.pgm\nmode: trinary\nresolution: 0.1\norigin: [-12.5, -12.5, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")
    template = (ROOT / "tools/lidar_map_viewer.html").read_text(encoding="utf-8")
    if template.count("__MAP_PAYLOAD__") != 1:
        raise ValueError("Viewer template must contain exactly one payload marker")
    (args.output / "index.html").write_text(template.replace("__MAP_PAYLOAD__", encoded.replace("<", "\\u003c")), encoding="utf-8")
    print(json.dumps({"output": str(args.output), "split": payload["split"], "summary": payload["summary"]}, indent=2))


if __name__ == "__main__":
    main()
