"""Analyze saved four-encoder telemetry; never opens a serial port."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re


WHEELS = ("LF", "RF", "LB", "RB")
HEADERS = re.compile(r"^t=(\d+) ", re.MULTILINE)
READING = re.compile(r"\b(LF|RF|LB|RB)=(-?\d+) A/B=([01])/([01]) err=(\d+)")
FIELDS = re.compile(r"([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)")


def fields(line):
    return dict(FIELDS.findall(line))


def numeric_frames(text, prefix, names):
    result = []
    for line in text.splitlines():
        if not line.startswith(prefix + " "):
            continue
        values = fields(line)
        try:
            result.append({name: int(values[name]) for name in names})
        except (KeyError, ValueError):
            continue
    return result


def counter_stats(rows, name):
    values = [row[name] for row in rows]
    return {
        "first": values[0] if values else None,
        "last": values[-1] if values else None,
        "maximum": max(values) if values else None,
        "values": sorted(set(values)),
        "counter_decreases": sum(b < a for a, b in zip(values, values[1:])),
    }


def analyze(log, selected_wheel, summary_path=None):
    raw = log.read_bytes()
    text = raw.decode("utf-8-sig", errors="replace")
    headers = list(HEADERS.finditer(text))
    if not headers:
        raise ValueError("No complete report-time header found in the saved log")
    start = 0
    breaks = []
    for index in range(1, len(headers)):
        gap = int(headers[index][1]) - int(headers[index - 1][1])
        if gap <= 0 or gap > 1000:
            start = index
            breaks.append({"header_index": index, "gap_ms": gap,
                           "reason": "reset_wrap_or_duplicate" if gap <= 0 else "gap_over_1000_ms"})
    offset = headers[start].start()
    segment = text[offset:]
    rows = []
    incomplete = 0
    for index in range(start, len(headers)):
        end = headers[index + 1].start() if index + 1 < len(headers) else len(text)
        body = text[headers[index].start():end]
        first_line = body.splitlines()[0]
        readings = list(READING.finditer(first_line))
        if len(readings) != 4 or {match[1] for match in readings} != set(WHEELS):
            incomplete += 1
            continue
        row = {"time_ms": int(headers[index][1]), "wheels": {}}
        for match in readings:
            row["wheels"][match[1]] = {
                "position": int(match[2]), "ab": match[3] + match[4],
                "errors": int(match[5]),
            }
        control = numeric_frames(body, "control", ("state", "faults", "drivers", "valid"))
        row["valid_mask"] = control[0]["valid"] if control else None
        rows.append(row)
    if not rows:
        raise ValueError("Final contiguous segment contains no complete four-wheel report")

    wheel_stats = {}
    for bit, wheel in enumerate(WHEELS):
        positions = [row["wheels"][wheel]["position"] for row in rows]
        changes = [b - a for a, b in zip(positions, positions[1:])]
        errors = [row["wheels"][wheel]["errors"] for row in rows]
        masks = [row["valid_mask"] for row in rows if row["valid_mask"] is not None]
        wheel_stats[wheel] = {
            "samples": len(positions), "first_position_counts": positions[0],
            "last_position_counts": positions[-1], "minimum_position_counts": min(positions),
            "maximum_position_counts": max(positions), "net_change_counts": positions[-1] - positions[0],
            "snapshot_absolute_change_lower_bound_counts": sum(map(abs, changes)),
            "positive_changes": sum(value > 0 for value in changes),
            "negative_changes": sum(value < 0 for value in changes),
            "zero_changes": sum(value == 0 for value in changes),
            "ab_state_histogram": {state: count for state, count in
                                   sorted(Counter(row["wheels"][wheel]["ab"] for row in rows).items())},
            "read_errors_first": errors[0], "read_errors_last": errors[-1],
            "read_errors_maximum": max(errors),
            "read_error_counter_decreases": sum(b < a for a, b in zip(errors, errors[1:])),
            "control_frames_matched": len(masks),
            "valid_control_frames": sum(bool(mask & (1 << bit)) for mask in masks),
        }

    controls = numeric_frames(segment, "control", ("state", "faults", "drivers", "valid"))
    links = numeric_frames(segment, "link", ("t", "uart_errors", "isr_bits", "rearm_failures", "tick_max_cycles"))
    identities = [fields(line) for line in segment.splitlines() if line.startswith("identity ")]
    selected = wheel_stats[selected_wheel]
    cross = [wheel for wheel in WHEELS if wheel != selected_wheel and
             wheel_stats[wheel]["snapshot_absolute_change_lower_bound_counts"] > 0]
    result = {
        "source_log": str(log.resolve()), "source_sha256": hashlib.sha256(raw).hexdigest(),
        "selected_wheel": selected_wheel,
        "analysis_scope": "Final contiguous report-time segment; split at nonpositive timestamp change or gap above 1000 ms, matching capture_telemetry_passive.ps1.",
        "total_report_headers": len(headers), "excluded_report_headers": start,
        "prefix_characters_excluded": offset, "segment_breaks": breaks,
        "first_report_ms": int(headers[start][1]), "last_report_ms": int(headers[-1][1]),
        "complete_four_wheel_reports": len(rows), "incomplete_four_wheel_reports": incomplete,
        "first_complete_report_ms": rows[0]["time_ms"], "last_complete_report_ms": rows[-1]["time_ms"],
        "duration_between_complete_reports_seconds": (rows[-1]["time_ms"] - rows[0]["time_ms"]) / 1000,
        "wheels": wheel_stats,
        "control": {"frames": len(controls), **{
            name + "_values": sorted({row[name] for row in controls})
            for name in ("state", "faults", "drivers", "valid")}},
        "identity": {"frames": len(identities), "last": identities[-1] if identities else None,
                     "profiles": sorted({row["profile"] for row in identities if "profile" in row}),
                     "output_enabled_values": sorted({row["output_enabled"] for row in identities if "output_enabled" in row})},
        "uart_link": {"frames": len(links), **{
            name: counter_stats(links, name)
            for name in ("uart_errors", "isr_bits", "rearm_failures", "tick_max_cycles")}},
        "observations": {
            "selected_wheel_movement_observed": selected["snapshot_absolute_change_lower_bound_counts"] > 0,
            "selected_wheel_both_directions_observed": selected["positive_changes"] > 0 and selected["negative_changes"] > 0,
            "other_wheels_with_observed_count_changes": cross,
        },
        "limitations": [
            "Absolute changes between roughly 5 Hz snapshots are a lower bound, not total physical travel; reversals between reports may be hidden.",
            "All four A/B states are not required in sampled reports; intermediate quadrature transitions may occur between snapshots.",
            "No movement does not establish a healthy, disconnected or damaged encoder. Valid masks describe firmware numeric validity, not wiring health.",
            "Changes on another wheel are reported for review, not automatically classified as electrical cross-talk; other wheels may have moved physically.",
            "No motor actuation, serial access, reset or debugger operation is performed by this analyzer.",
        ],
    }
    if summary_path:
        summary = json.loads(summary_path.read_text(encoding="utf-8-sig"))
        expected = {"first_report_ms": result["first_report_ms"],
                    "last_report_ms": result["last_report_ms"],
                    "prefix_bytes_excluded_from_summary": offset}
        result["passive_summary_comparison"] = {
            "path": str(summary_path.resolve()),
            "checks": {key: {"summary": summary.get(key), "analyzer": value,
                             "matches": summary.get(key) == value} for key, value in expected.items()},
            "commands_sent_recorded": summary.get("commands_sent"),
            "note": "The passive script labels its decoded-string offset as bytes. Comparison uses the same character-index segmentation; UTF-8 replacement characters can differ from raw-byte offsets.",
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--wheel", required=True, choices=WHEELS)
    parser.add_argument("--summary", type=Path, help="Optional passive-capture JSON to cross-check segmentation")
    args = parser.parse_args()
    try:
        result = analyze(args.log, args.wheel, args.summary)
    except (OSError, ValueError) as error:
        parser.exit(2, f"Analysis failed: {error}\n")
    output = args.log.with_suffix(".encoder.json")
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"Final segment: {result['complete_four_wheel_reports']} reports, "
          f"{result['first_complete_report_ms']}..{result['last_complete_report_ms']} ms; "
          f"excluded {result['excluded_report_headers']} old headers")
    for wheel in WHEELS:
        item = result["wheels"][wheel]
        print(f"{wheel}: net={item['net_change_counts']}, snapshot_abs_lower_bound="
              f"{item['snapshot_absolute_change_lower_bound_counts']}, "
              f"+/-/0={item['positive_changes']}/{item['negative_changes']}/{item['zero_changes']}, "
              f"AB={item['ab_state_histogram']}, errors={item['read_errors_first']}..{item['read_errors_last']}")
    observation = result["observations"]
    print(f"Selected {args.wheel}: movement={observation['selected_wheel_movement_observed']}, "
          f"bidirectional={observation['selected_wheel_both_directions_observed']}; "
          f"other moving channels={observation['other_wheels_with_observed_count_changes']}")
    print(f"Saved {output}")


if __name__ == "__main__":
    main()
