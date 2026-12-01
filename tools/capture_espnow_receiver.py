#!/usr/bin/env python3
"""Receive ESP-NOW USB telemetry without commands or requested board resets.

The hot loop only reads fixed-size blocks and records their monotonic completion
times. JSON decoding, newline matching and file output happen after the port is
closed. Timestamps measure host reads, never radio arrival or end-to-end delay.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import statistics
import sys
import time


BAUD = 230400
READ_TIMEOUT_SECONDS = 0.020
READ_BYTES = 4096


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def capture(port, seconds, *, serial_factory=None, clock=time.perf_counter,
            utc_clock=utc_now):
    """Return raw read buckets plus metadata; injectable dependencies are offline-testable."""
    if not 1 <= seconds <= 180:
        raise ValueError("seconds must be between 1 and 180")
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial

    stream = None
    chunks = []
    started = None
    interrupted = False
    metadata = {
        "started_utc": utc_clock(), "port": port, "baud": BAUD,
        "requested_seconds": seconds, "commands_sent": [],
        "reset_requested": False, "dtr_enable": False, "rts_enable": False,
        "read_timeout_ms": READ_TIMEOUT_SECONDS * 1000,
        "read_block_bytes": READ_BYTES,
        "host_arrival_clock_started_utc": None,
        "capture_read_ended_utc": None, "capture_elapsed_ms": None,
        "failure": None,
    }
    try:
        # Configure control lines before opening. Do not flush, write, toggle
        # reset lines, or discard input: startup bytes are useful evidence.
        stream = serial_factory(port=None, baudrate=BAUD, timeout=READ_TIMEOUT_SECONDS,
                                xonxoff=False, rtscts=False, dsrdtr=False)
        stream.dtr = False
        stream.rts = False
        stream.port = port
        stream.open()
        metadata["host_arrival_clock_started_utc"] = utc_clock()
        started = clock()
        while clock() - started < seconds:
            data = stream.read(READ_BYTES)
            completed_ms = (clock() - started) * 1000
            if data:
                chunks.append((data, completed_ms))
    except KeyboardInterrupt:
        interrupted = True
        metadata["failure"] = "KeyboardInterrupt: capture interrupted; partial bytes retained"
    except Exception as error:
        metadata["failure"] = f"{type(error).__name__}: {error}"
    finally:
        # Freeze the actual read window before closing, parsing or writing.
        if started is not None:
            metadata["capture_elapsed_ms"] = (clock() - started) * 1000
        metadata["capture_read_ended_utc"] = utc_clock()
        if stream is not None:
            try:
                stream.close()
            except Exception as error:
                if metadata["failure"] is None:
                    metadata["failure"] = f"CloseError: {error}"
    metadata["interrupted"] = interrupted
    return chunks, metadata


def _summary(values):
    numeric = [v for v in values if type(v) in (int, float)]
    return {"Count": len(numeric), "Minimum": min(numeric) if numeric else None,
            "Maximum": max(numeric) if numeric else None,
            "Average": statistics.fmean(numeric) if numeric else None}


def build_report(chunks, metadata, log_path):
    """Match complete raw-byte lines to their actual read-completion buckets."""
    raw = b"".join(data for data, _ in chunks)
    arrivals, frames, gaps, gateway, read_buckets = [], [], [], [], []
    lidar_lines = 0
    invalid = 0
    complete_lines = 0
    chunk_start = 0
    line_start = 0
    previous_arrival = None
    for read_bucket, (data, completed_ms) in enumerate(chunks, 1):
        read_buckets.append({"bucket": read_bucket, "byte_start": chunk_start,
                             "end_exclusive": chunk_start + len(data),
                             "host_read_complete_ms": completed_ms})
        search = 0
        while True:
            local_lf = data.find(b"\n", search)
            if local_lf < 0:
                break
            lf = chunk_start + local_lf
            start = line_start
            line_start = lf + 1
            complete_lines += 1
            search = local_lf + 1
            line = raw[start:lf].decode("utf-8", errors="replace").rstrip("\r")
            if line.startswith("gateway"):
                gateway.append(line)
            if not line.startswith("{"):
                continue
            try:
                value = json.loads(line)
                if isinstance(value, dict) and value.get("bridge") == "espnow-lidar" and \
                        type(value.get("receiver_session")) is int and value["receiver_session"] > 0 and \
                        isinstance(value.get("lidar"), dict):
                    # Classification only. The offline production parser checks
                    # CRC, fields, source identity and per-sensor freshness.
                    # Never count the added stream as corrupt legacy core JSON.
                    lidar_lines += 1
                    continue
                if not isinstance(value, dict) or value.get("bridge") != "espnow" or \
                        type(value.get("receiver_session")) is not int or value["receiver_session"] <= 0:
                    invalid += 1
                    continue
                snapshot = value.get("snapshot")
                if not isinstance(snapshot, dict):
                    invalid += 1
                    continue
            except (ValueError, TypeError):
                invalid += 1
                continue
            gap = None if previous_arrival is None else completed_ms - previous_arrival
            if gap is not None:
                gaps.append(gap)
            arrivals.append({
                "host_read_complete_ms": completed_ms, "read_bucket": read_bucket,
                "byte_start": start, "newline_byte_offset": lf, "line_bytes": lf - start + 1,
                "gap_ms": gap, "receiver_session": value.get("receiver_session"),
                "sender_session": snapshot.get("session"),
                "publication_sequence": value.get("publication_sequence"),
                "snapshot_sequence": snapshot.get("sequence"),
                "source_age_ms": snapshot.get("age_ms"),
                "transport_age_estimate_ms": value.get("transport_age_ms"),
            })
            frames.append(value)
            previous_arrival = completed_ms
        chunk_start += len(data)

    report = dict(metadata)
    report.update({
        "capture_tool": "python-pyserial-blocking-v1",
        "bytes": len(raw), "log": str(Path(log_path).resolve()),
        "frames": len(frames), "invalid_json_lines": invalid,
        "lidar_json_lines": lidar_lines,
        "receiver_sessions": sorted({f["receiver_session"] for f in frames}),
        "sender_sessions": sorted({f["snapshot"]["session"] for f in frames
                                   if type(f["snapshot"].get("session")) is int}),
        "source_ages_ms": [_summary(f["snapshot"].get("age_ms") for f in frames)],
        "transport_age_estimates_ms": [_summary(f.get("transport_age_ms") for f in frames)],
        "host_arrival_scope": (
            "Monotonic host pyserial.read completion buckets for complete JSON envelopes "
            "accepted by the bridge/receiver-session filter. Not RF arrival time or "
            "end-to-end latency; lines completed in one read share a timestamp. "
            "JSON and byte-boundary analysis happen after closing the serial port."
        ),
        "host_read_buckets": len(chunks), "read_buckets": read_buckets,
        "read_bucket_scope": (
            "All raw byte ranges from actual pyserial.read calls, including LiDAR and "
            "non-JSON lines. Each line's LF belongs to one read-completion bucket. "
            "These are host observations, not RF arrivals or end-to-end latency."
        ), "complete_line_count": complete_lines,
        "partial_tail_bytes": len(raw) - line_start,
        "host_arrivals": arrivals, "host_arrival_gaps_ms": _summary(gaps),
        "gateway_tail": gateway[-4:],
        "first_frame": frames[:1], "last_frame": frames[-1:],
    })
    return raw, report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Receiver USB serial port, e.g. COM10")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--output-directory", type=Path, default=Path("captures/espnow"))
    args = parser.parse_args(argv)
    if not 1 <= args.seconds <= 180:
        parser.error("--seconds must be between 1 and 180")
    output = args.output_directory.resolve()
    output.mkdir(parents=True, exist_ok=True)
    stem = output / ("receiver_py_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    chunks, metadata = capture(args.port, args.seconds)
    raw, report = build_report(chunks, metadata, stem.with_suffix(".log"))
    stem.with_suffix(".bin").write_bytes(raw)
    stem.with_suffix(".log").write_text(raw.decode("utf-8", errors="replace"), encoding="utf-8", newline="")
    report["ended_utc"] = utc_now()
    report_path = stem.with_suffix(".json")
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({"metadata": str(report_path), "port": report["port"],
                      "bytes": report["bytes"], "frames": report["frames"],
                      "capture_elapsed_ms": report["capture_elapsed_ms"],
                      "failure": report["failure"]}, ensure_ascii=False))
    return 130 if metadata["interrupted"] else 1 if metadata["failure"] else 0


if __name__ == "__main__":
    sys.exit(main())
