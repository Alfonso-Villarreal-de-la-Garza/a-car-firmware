"""Reproduce the lifted-wheel manual-drive capture summary using only stdlib."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import struct


ROOT = Path(__file__).resolve().parents[1]
CAPTURES = {
    "link_idle": "link_idle_20261121_213420_399",
    "forward_deadman": "manual_forward_deadman_20261121_213617_738",
    "reverse_b_stop": "manual_reverse_turn_b_20261121_213907_708",
    "idle_turn_attempt_1": "manual_turn_radio_loss_20261121_214237_076",
    "idle_turn_attempt_2": "manual_turn_radio_loss_live_20261121_214443_395",
    "radio_stop": "manual_radio_stop_live_20261121_214901_254",
    "reconnect_no_rearm": "manual_reconnect_no_rearm_20261121_215323_241",
}
WHEELS = ("LF", "RF", "LB", "RB")
MAX_GAP_MS = 1000
POSITION = re.compile(
    r"t=(\d+) " + r" \| ".join(
        label + r"=(-?\d+) A/B=([01])/([01]) err=(\d+)" for label in WHEELS
    )
)
ESP_FIELDS = (
    "t connected ble_guard bt_loop_age input input_age permission x y a b rb "
    "left right txseq ackseq ack_age stm_state faults valid reason rx_bad tx_failed"
).split()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def fields(line):
    pairs = [token.split("=", 1) for token in line.split()[1:]]
    require(all(len(pair) == 2 for pair in pairs), "Malformed key/value line")
    result = dict(pairs)
    require(len(result) == len(pairs), "Duplicate key in telemetry")
    return result


def vector(value):
    result = [int(item) for item in value.split(",")]
    require(len(result) == 4, "Expected four wheel values")
    return result


def float_bits(values):
    result = [struct.unpack("<f", struct.pack("<I", item))[0] for item in values]
    require(all(math.isfinite(item) for item in result), "Nonfinite PID gain")
    return result


def read_lines(path):
    raw = path.read_bytes()
    parts = raw.splitlines(keepends=True)
    complete = [part.decode("utf-8", errors="replace").rstrip("\r\n")
                for part in parts if part.endswith(b"\n")]
    return complete, len(parts) - len(complete)


def latest_segment(records):
    require(bool(records), "No complete telemetry records")
    cuts = [0]
    for index in range(1, len(records)):
        delta = records[index]["t"] - records[index - 1]["t"]
        if delta <= 0 or delta > MAX_GAP_MS:
            cuts.append(index)
    start = cuts[-1]
    selected = records[start:]
    return selected, records[:start], {
        "segments_found": len(cuts),
        "buffered_prefix_records_excluded": start,
        "selected_uptime_ms": [selected[0]["t"], selected[-1]["t"]],
        "maximum_selected_gap_ms": max(
            (right["t"] - left["t"] for left, right in zip(selected, selected[1:])),
            default=0,
        ),
    }


def stm_records(lines):
    records = []
    incomplete = 0
    for index, line in enumerate(lines):
        position = POSITION.fullmatch(line)
        if position is None:
            continue
        try:
            require(index + 3 < len(lines), "Incomplete trailing block")
            require(lines[index + 1].startswith("control "), "Missing control line")
            require(lines[index + 2].startswith("pid "), "Missing PID line")
            require(lines[index + 3].startswith("link "), "Missing link line")
            control = fields(lines[index + 1])
            pid = fields(lines[index + 2])
            link = fields(lines[index + 3])
            timestamp = int(position[1])
            require(timestamp == int(pid["t"]) == int(link["t"]), "Block timestamp mismatch")
            record = {
                "line": index, "t": timestamp,
                "state": int(control["state"]), "faults": int(control["faults"]),
                "drivers": int(control["drivers"]), "valid": int(control["valid"]),
                "rpm": vector(control["rpm_milli"]),
                "duty": vector(control["duty_milli"]),
                "cpr": vector(control["cpr_milli"]), "sign": vector(control["sign"]),
                "reference": vector(pid["ref_milli"]), "ramp": vector(pid["ramp_milli"]),
                "kp": float_bits(vector(pid["kp_bits"])),
                "ki": float_bits(vector(pid["ki_bits"])),
                "kd": float_bits(vector(pid["kd_bits"])),
                "uart_errors": int(link["uart_errors"]),
                "isr_bits": int(link["isr_bits"]),
                "rearm_failures": int(link["rearm_failures"]),
                "tick_max_cycles": int(link["tick_max_cycles"]),
                "encoder_read_errors": [int(position[5 + wheel * 4]) for wheel in range(4)],
            }
            records.append(record)
        except (ValueError, KeyError):
            incomplete += 1
    return records, incomplete


def typed_rows(lines, prefix, required):
    rows = []
    invalid = 0
    for index, line in enumerate(lines):
        if not line.startswith(prefix):
            continue
        try:
            parsed = fields(line)
            result = {key: int(parsed[key]) for key in required}
            result["line"] = index
            rows.append(result)
        except (ValueError, KeyError):
            invalid += 1
    return rows, invalid


def counter_change(records, name):
    values = [row[name] for row in records]
    require(all(right >= left for left, right in zip(values, values[1:])),
            f"Counter reset inside selected segment for {name}")
    return {"first": values[0], "last": values[-1], "increase": values[-1] - values[0]}


def active_request(row):
    return row["permission"] == 2 and (row["left"] != 0 or row["right"] != 0)


def summarize(source_dir, name):
    paths = [source_dir / f"{name}_{channel}.log" for channel in ("stm", "esp")]
    metadata_path = source_dir / f"{name}.json"
    metadata = json.loads(metadata_path.read_text(encoding="utf-8-sig"))
    require(not metadata["reset_requested"] and not metadata["commands_sent"],
            f"Capture requested a reset or injected commands in {name}")
    stm_lines, stm_tail = read_lines(paths[0])
    esp_lines, esp_tail = read_lines(paths[1])
    all_blocks, incomplete = stm_records(stm_lines)
    blocks, buffered, stm_selection = latest_segment(all_blocks)
    all_esp, invalid_esp = typed_rows(esp_lines, "manual t=", ESP_FIELDS)
    esp, _, esp_selection = latest_segment(all_esp)
    require(blocks[-1]["t"] - blocks[0]["t"] <= metadata["seconds"] * 1000 + MAX_GAP_MS,
            f"STM segment exceeds capture duration in {name}")
    require(esp[-1]["t"] - esp[0]["t"] <= metadata["seconds"] * 1000 + MAX_GAP_MS,
            f"ESP segment exceeds capture duration in {name}")
    require(blocks[-1]["t"] - blocks[0]["t"] >= metadata["seconds"] * 1000 - MAX_GAP_MS and
            esp[-1]["t"] - esp[0]["t"] >= metadata["seconds"] * 1000 - MAX_GAP_MS,
            f"Selected segment covers too little of the capture in {name}")

    manual_rows, invalid_manual = typed_rows(
        stm_lines, "manual t=", "t session ackseq state faults valid reason calibrated".split()
    )
    manual_rows = [row for row in manual_rows
                   if blocks[0]["t"] - MAX_GAP_MS <= row["t"] <= blocks[-1]["t"] + MAX_GAP_MS]
    identities = []
    for line in stm_lines:
        if line.startswith("identity "):
            row = fields(line)
            if blocks[0]["t"] - MAX_GAP_MS <= int(row["t"]) <= blocks[-1]["t"] + MAX_GAP_MS:
                identities.append(row)
    require(bool(identities) and bool(manual_rows), f"Missing identity/manual status in {name}")
    require(all(row["profile"] == "4DRV8874_MANUAL" and row["target"] == "manual-control"
                for row in identities), f"Unexpected firmware profile in {name}")
    require(all(row["driver_fault_mask"] == "0" for row in identities),
            f"Identity reported a driver fault in {name}")

    active = [row for row in blocks if any(value > 0 for value in row["duty"])]
    requested = [row for row in esp if active_request(row)]
    require(all(row["faults"] == 0 and row["drivers"] == 0 and row["valid"] == 15
                for row in blocks), f"STM fault or invalid feedback in {name}")
    require(all(row["faults"] == 0 and row["valid"] == 15 for row in esp),
            f"ESP reported a fault or invalid STM feedback in {name}")
    require(all(abs(value) <= 80000 for row in blocks for key in ("reference", "ramp")
                for value in row[key]), f"Reference exceeded 80 RPM in {name}")
    require(all(0 <= value <= 250 for row in blocks for value in row["duty"]),
            f"Duty exceeded 25 percent in {name}")
    require(all(row["reference"][0] == row["reference"][2] and
                row["reference"][1] == row["reference"][3] for row in blocks),
            f"Left/right wheel mapping mismatch in {name}")
    require(all(row["sign"] == [-1, 1, -1, 1] and
                all(abs(gain - 0.001) < 1e-7 for gain in row["kp"]) and
                row["ki"] == [0, 0, 0, 0] and row["kd"] == [0, 0, 0, 0]
                for row in active), f"Unexpected active calibration/gains in {name}")
    require(all(row["cpr"] == [1132100] * 4 for row in blocks),
            f"Unexpected encoder conversion in {name}")
    final = blocks[-1]
    require(final["state"] == 0 and final["rpm"] == [0] * 4 and final["duty"] == [0] * 4,
            f"Final STM state was not stopped in {name}")

    uart = {key: counter_change(blocks, key) for key in ("uart_errors", "rearm_failures")}
    uart["new_isr_bits"] = blocks[-1]["isr_bits"] & ~blocks[0]["isr_bits"]
    require(all(uart[key]["increase"] == 0 for key in ("uart_errors", "rearm_failures"))
            and uart["new_isr_bits"] == 0, f"UART errors increased in {name}")
    esp_counters = {key: counter_change(esp, key) for key in ("rx_bad", "tx_failed")}
    require(all(item["increase"] == 0 for item in esp_counters.values()),
            f"ESP link errors increased in {name}")
    read_error_increases = [blocks[-1]["encoder_read_errors"][wheel] -
                            blocks[0]["encoder_read_errors"][wheel] for wheel in range(4)]
    require(read_error_increases == [0] * 4, f"Encoder read errors increased in {name}")

    source_hashes = {
        path.name: {"bytes": path.stat().st_size,
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
        for path in [*paths, metadata_path]
    }
    result = {
        "capture": name,
        "duration_host_seconds": round(metadata["seconds"], 6),
        "sources": source_hashes,
        "selection": {
            "stm": stm_selection, "esp": esp_selection,
            "incomplete_stm_blocks_excluded": incomplete,
            "incomplete_tail_lines_excluded": {"stm": stm_tail, "esp": esp_tail},
            "malformed_auxiliary_rows_excluded": invalid_esp + invalid_manual,
        },
        "complete_stm_blocks": len(blocks), "esp_status_rows": len(esp),
        "active_pwm_blocks": len(active), "nonzero_authorized_esp_rows": len(requested),
        "peak_abs_measured_rpm": {
            wheel: round(max(abs(row["rpm"][index]) for row in blocks) / 1000, 3)
            for index, wheel in enumerate(WHEELS)
        },
        "measured_rpm_range": {
            wheel: [round(min(row["rpm"][index] for row in blocks) / 1000, 3),
                    round(max(row["rpm"][index] for row in blocks) / 1000, 3)]
            for index, wheel in enumerate(WHEELS)
        },
        "peak_duty_milli": {
            wheel: max(row["duty"][index] for row in blocks)
            for index, wheel in enumerate(WHEELS)
        },
        "peak_abs_reference_rpm": max(abs(value) for row in blocks for value in row["reference"]) / 1000,
        "max_input_age_ms_while_authorized_nonzero": max((row["input_age"] for row in requested), default=None),
        "vcp_uart": uart, "esp_uart": esp_counters,
        "encoder_read_error_increase": read_error_increases,
        "faults_observed": 0, "driver_fault_mask_observed": 0,
        "valid_mask_observed": [15],
        "stm_sessions": sorted({row["session"] for row in manual_rows}),
        "stm_source_sha256": sorted({row["source_sha256"] for row in identities}),
        "final": {"stm_state": final["state"], "rpm_milli": final["rpm"],
                  "duty_milli": final["duty"], "esp_connected": esp[-1]["connected"],
                  "esp_guard": esp[-1]["ble_guard"], "esp_permission": esp[-1]["permission"]},
    }
    return result, {"stm": blocks, "buffered": buffered, "esp": esp,
                    "esp_lines": esp_lines, "stm_manual": manual_rows}


def analyze(source_dir):
    summaries = {}
    data = {}
    for key, name in CAPTURES.items():
        summaries[key], data[key] = summarize(source_dir, name)
    source_hashes = {value for capture in summaries.values() for value in capture["stm_source_sha256"]}
    require(len(source_hashes) == 1, "Different STM firmware fingerprints in selected captures")

    idle = data["link_idle"]
    guards, _ = typed_rows(idle["esp_lines"], "bt_guard ",
                           "t safe ble verified interval_units latency timeout_ms update_status".split())
    verified = [row for row in guards if row["safe"] == 1 and row["verified"] == 1]
    require(any(row["update_status"] == 0 and row["interval_units"] == 24 and
                row["latency"] == 0 and row["timeout_ms"] == 500 for row in verified),
            "HCI connection parameter confirmation missing")
    sessions = {row["session"] for row in idle["stm_manual"]}
    ack_overlap = {row["ackseq"] for row in idle["stm_manual"]} & {
        row["ackseq"] for row in idle["esp"]
    }
    require(len(sessions) == 1 and 0 not in sessions and bool(ack_overlap),
            "Idle link session/acknowledgement proof missing")

    forward = [row for row in data["forward_deadman"]["stm"] if any(row["duty"])]
    require(bool(forward) and all(value > 0 for row in forward for value in row["rpm"]),
            "Forward motion was not measured on all four wheels")
    held = [row for row in data["forward_deadman"]["esp"]
            if active_request(row) and row["input_age"] > 500]
    require(bool(held), "Held nonzero input with BLE liveness was not captured")
    require(all(row["connected"] == 1 and row["ble_guard"] == 1 for row in held),
            "Held input lacked connected/verified BLE guard")
    last_forward_request = max(row["line"] for row in data["forward_deadman"]["esp"] if active_request(row))
    released_rb = [row for row in data["forward_deadman"]["esp"]
                   if row["line"] > last_forward_request and row["rb"] == 0 and
                   row["permission"] == 0 and row["left"] == row["right"] == 0]
    require(bool(released_rb), "RB release and zero request were not captured after forward motion")

    reverse = [row for row in data["reverse_b_stop"]["stm"] if any(row["duty"])]
    require(bool(reverse) and all(value < 0 for row in reverse for value in row["rpm"]),
            "Reverse motion was not measured on all four wheels")
    b_stop = [row for row in data["reverse_b_stop"]["esp"] if row["b"] == 1 and row["rb"] == 1]
    require(bool(b_stop) and all(row["permission"] == 0 and row["left"] == row["right"] == 0
                               for row in b_stop), "B did not override held RB")

    for key in ("idle_turn_attempt_1", "idle_turn_attempt_2"):
        require(summaries[key]["active_pwm_blocks"] == 0 and
                summaries[key]["nonzero_authorized_esp_rows"] == 0,
                "A nominal idle capture contained motion")
        summaries[key]["interpretation"] = "idle window; excluded as steering or radio-stop evidence"

    radio = data["radio_stop"]
    event_positions = {}
    for event in ("manual_arm_requested", "manual_authorized", "disconnected", "manual_stop"):
        matches = [index for index, line in enumerate(radio["esp_lines"])
                   if line == f"event={event}" or line.startswith(f"event={event} ")]
        require(bool(matches), f"Radio-stop event missing: {event}")
        event_positions[event] = matches[0]
    require(list(event_positions.values()) == sorted(event_positions.values()),
            "Radio-stop events did not occur in arm/authorize/disconnect/stop order")
    prior_request = [row for row in radio["esp"]
                     if row["line"] < event_positions["disconnected"] and active_request(row)]
    after_disconnect = [row for row in radio["esp"]
                        if row["line"] > event_positions["disconnected"]]
    require(bool(prior_request) and summaries["radio_stop"]["active_pwm_blocks"] > 0,
            "Radio-stop capture lacks prior active motion")
    require(bool(after_disconnect) and all(row["connected"] == 0 and row["permission"] == 0
                and row["left"] == row["right"] == 0 for row in after_disconnect),
            "Disconnected controller retained drive permission")
    require(after_disconnect[-1]["stm_state"] == 0, "ESP did not observe disarmed STM after disconnect")

    reconnect = data["reconnect_no_rearm"]
    require(all(row["connected"] == 1 and row["ble_guard"] == 1 and row["permission"] == 0
                and row["stm_state"] == 0 for row in reconnect["esp"]),
            "Reconnect granted automatic authorization")
    require(summaries["reconnect_no_rearm"]["active_pwm_blocks"] == 0,
            "Reconnect capture contained PWM")

    buffered_turns = []
    for key, capture in data.items():
        for row in capture["buffered"]:
            refs = row["reference"]
            matching = (refs[0] > 0 and refs[2] > 0 and refs[1] < 0 and refs[3] < 0)
            if matching and row["sign"] == [-1, 1, -1, 1] and all(
                    abs(gain - 0.001) < 1e-7 for gain in row["kp"]):
                buffered_turns.append({"capture": CAPTURES[key], "stm_uptime_ms": row["t"],
                                       "rpm_milli": row["rpm"], "reference_milli": refs})

    return {
        "schema_version": 1, "date_local": "2026-11-21",
        "scope": "Lifted-wheel bench tests of Xbox/ESP32 UART2 manual control of four DRV8874 motors.",
        "method": {
            "stm_block": "Adjacent complete position/control/pid/link lines with identical STM uptime.",
            "timeline": "Last continuous uptime segment per device; cuts at resets or gaps greater than 1000 ms.",
            "clocks": "ESP, STM and host clocks are not synchronized. No end-to-end radio-loss latency is calculated.",
            "console_sampling": "STM reports approximately every 200 ms; ESP manual status approximately every 100 ms.",
            "hashes": "SHA-256 covers the original log and capture metadata bytes before parsing.",
        },
        "configuration": {"kp": 0.001, "ki": 0, "kd": 0, "feedforward": 0.003,
                          "duty_limit": 0.25, "reference_limit_rpm": 80,
                          "ramp_rpm_per_second": 200, "forward_phase_mask": 5,
                          "encoder_sign": [-1, 1, -1, 1], "counts_per_revolution": [1132.1] * 4,
                          "status": "Provisional P/feedforward settings; CPR inherited from the earlier single-motor bench calibration."},
        "verified_behaviors": {
            "uart_session_and_ack_roundtrip": {"session": next(iter(sessions)), "ackseq_overlap_count": len(ack_overlap)},
            "ble_hci_guard": {"interval_units": 24, "latency": 0, "supervision_timeout_ms": 500,
                              "hci_update_status": 0, "source": CAPTURES["link_idle"] + "_esp.log"},
            "forward_four_wheels": True,
            "rb_release_stop_final_zero": {"post_motion_rb_released_rows": len(released_rb)},
            "held_nonzero_input": {"rows_older_than_500ms": len(held),
                                   "max_input_age_ms": max(row["input_age"] for row in held)},
            "reverse_four_wheels": True,
            "b_overrides_held_rb": {"rows": len(b_stop)},
            "controller_power_off": {"prior_active_motion": True,
                                     "event_order": list(event_positions),
                                     "post_disconnect_permission_zero": True,
                                     "final_stm_pwm_and_rpm_zero": True,
                                     "physical_stop": "Confirmed by the user during the continuous 85-second capture."},
            "reconnect_without_rearming": True,
            "steering": {"evidence": "User-confirmed physical operation; the two intended steering capture windows were idle.",
                         "buffered_out_of_window_candidates": buffered_turns},
        },
        "limits": [
            "Wheel-suspended bench operation does not establish behavior with the vehicle on the ground.",
            "CPR is a shared inherited reference, not a new per-wheel calibration.",
            "Console snapshots do not resolve exact physical power-off, PWM-stop or stopping-time latency.",
            "The two nominal turn/radio-loss windows were idle and provide no steering or radio-stop measurement.",
            "The reconnection test kept the ESP32 powered and does not test persistence across an ESP32 reset.",
        ],
        "captures": summaries,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=ROOT / "captures/manual_drive_20261121")
    parser.add_argument("--output", type=Path,
                        default=ROOT / "Tests/evidence/manual_drive_20261121/runtime_summary.json")
    args = parser.parse_args()
    result = analyze(args.source_dir)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                           encoding="utf-8")
    print(f"Validated {len(result['captures'])} paired captures. Wrote {args.output}")


if __name__ == "__main__":
    main()
