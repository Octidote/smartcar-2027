"""Export a frozen RT1186 navigation trace from the debugger to CSV."""

import argparse
import csv
import json
import math
from pathlib import Path
import struct
import sys


HEADER = struct.Struct("<4sHH7I")
SAMPLE_V1 = struct.Struct("<4I14f3Hh4B2H")
SAMPLE_V2 = struct.Struct("<4I14f3Hh4B2H2f")
SAMPLE_V3 = struct.Struct("<4I14f3Hh4B2H2fIHBx")
SAMPLE_V4 = struct.Struct("<4I14f3Hh4B2H2fIHBx3f")
SAMPLE_V5 = struct.Struct("<4I14f3Hh4B2H2fIHBx3f2I")
SAMPLE_V6 = struct.Struct(SAMPLE_V5.format + "2f")
SAMPLE_COLUMNS = (
    "index", "time_ms", "left_count", "right_count",
    "speed_mps", "yaw_rate_rad_s", "approach_cap_mps", "field_cap_mps",
    "left_speed_mps", "right_speed_mps", "left_target_mps", "right_target_mps",
    "left_effort", "right_effort", "x_m", "y_m", "heading_rad", "position_error_m",
    "head_sequence", "head_age_ms", "range_mm", "bearing_cdeg", "mode", "wheel_fault",
    "odometry", "head_quality", "flags", "guard",
)
FLAG_COLUMNS = (
    "start_permitted", "stop_input", "healthy", "gate_requested", "heartbeat",
    "head_fresh", "reference_valid", "ranged_approach", "encoder_valid", "has_frame", "detected",
    "estimated_range_valid", "estimated_range_used", "field_overspeed",
)
RANGE_COLUMNS = ("estimated_range_lower_m", "estimated_range_upper_m")
HEAD_COLUMNS = ("head_uart_errors", "head_rx_age_ms", "head_lock_frames")
ODOMETRY_COLUMNS = ("heading_error_rad", "x_error_m", "y_error_m")
REJECTION_COLUMNS = ("head_bad_candidates", "head_rejected_frames")
STEERING_COLUMNS = ("head_to_body_now_rad", "steering_bias_rad")
COLUMNS = ("session", *SAMPLE_COLUMNS, *RANGE_COLUMNS, *HEAD_COLUMNS,
           "elapsed_ms", "relative_to_trigger_ms", "trigger", *FLAG_COLUMNS, *ODOMETRY_COLUMNS,
           *REJECTION_COLUMNS, *STEERING_COLUMNS)
TRIGGERS = ("", "hold", "stopped", "fault", "manual")
MASK = (1 << 32) - 1
TIMING = struct.Struct("<4s11I")


def elapsed(now, previous):
    return (now - previous) & MASK


def read_trace(data):
    if len(data) < HEADER.size:
        raise ValueError("Dump is shorter than the trace header")
    magic, version, sample_bytes, capacity, session, written, trigger_at, trigger, frozen, _ = HEADER.unpack_from(data)
    formats = {1: (SAMPLE_V1, SAMPLE_COLUMNS),
               2: (SAMPLE_V2, (*SAMPLE_COLUMNS, *RANGE_COLUMNS)),
               3: (SAMPLE_V3, (*SAMPLE_COLUMNS, *RANGE_COLUMNS, *HEAD_COLUMNS)),
               4: (SAMPLE_V4, (*SAMPLE_COLUMNS, *RANGE_COLUMNS, *HEAD_COLUMNS, *ODOMETRY_COLUMNS)),
               5: (SAMPLE_V5, (*SAMPLE_COLUMNS, *RANGE_COLUMNS, *HEAD_COLUMNS, *ODOMETRY_COLUMNS,
                                *REJECTION_COLUMNS)),
               6: (SAMPLE_V6, (*SAMPLE_COLUMNS, *RANGE_COLUMNS, *HEAD_COLUMNS, *ODOMETRY_COLUMNS,
                                *REJECTION_COLUMNS, *STEERING_COLUMNS))}
    if magic != b"SCTR" or version not in formats or sample_bytes != formats[version][0].size:
        raise ValueError("Unrecognized navigation trace format")
    sample, columns = formats[version]
    if not capacity or len(data) != HEADER.size + capacity * sample.size:
        raise ValueError("Dump size does not match the trace capacity")
    if frozen != 1:
        raise ValueError("Trace is still recording. Freeze it on the target and export again")
    if not written:
        raise ValueError("Frozen trace contains no samples")
    start = max(1, written - capacity + 1)
    if trigger >= len(TRIGGERS) or (trigger == 0 and trigger_at != 0) or (trigger and not start <= trigger_at <= written):
        raise ValueError("Trace trigger falls outside the available records")

    samples = []
    for index in range(start, written + 1):
        slot = (index - 1) % capacity
        values = dict(zip(columns, sample.unpack_from(data, HEADER.size + slot * sample.size), strict=True))
        if values["index"] != index:
            raise ValueError(f"Trace slot {slot} holds index {values['index']}, expected {index}")
        if samples and not 0 < elapsed(values["time_ms"], samples[-1]["time_ms"]) < 2**31:
            raise ValueError(f"Invalid timestamp order at index {index}")
        samples.append(values)

    first_ms = samples[0]["time_ms"]
    trigger_ms = elapsed(samples[trigger_at - start]["time_ms"], first_ms) if trigger else None
    for row in samples:
        row["session"] = session
        row["elapsed_ms"] = elapsed(row["time_ms"], first_ms)
        row["relative_to_trigger_ms"] = row["elapsed_ms"] - trigger_ms if trigger_ms is not None else None
        row["trigger"] = TRIGGERS[trigger] if row["index"] == trigger_at else ""
        for bit, flag in enumerate(FLAG_COLUMNS):
            row[flag] = (row["flags"] >> bit) & 1
        if not row["estimated_range_valid"]:
            for key in RANGE_COLUMNS:
                row[key] = None
        if not row["has_frame"]:
            for key in ("head_sequence", "head_age_ms", "range_mm", "bearing_cdeg", "head_quality"):
                row[key] = None
        if not row["has_frame"] or row.get("head_rx_age_ms") == 0xffff:
            row["head_rx_age_ms"] = None
        if version >= 6 and not row["reference_valid"]:
            row["head_to_body_now_rad"] = None
    return samples


def read_timing(data, max_tick_gap_us=None):
    if len(data) != TIMING.size:
        raise ValueError("Expected the 48-byte RT1186 navigation timing snapshot")
    (magic, version, core_hz, available, handlers, ticks, handler, control, handler_gap, tick_gap,
     overruns, pending) = TIMING.unpack(data)
    if magic != b"NTIM" or version != 1 or available not in (0, 1) or core_hz < 1000:
        raise ValueError("Unrecognized or uninitialized navigation timing snapshot")
    if not available:
        raise ValueError("The target cycle counter was unavailable")
    if (not 2 <= ticks <= handlers or not 0 < control <= handler or not 0 < handler_gap <= tick_gap or
            max(overruns, pending) > handlers):
        raise ValueError("Need an initialized, consistent capture with at least two control ticks")
    if max_tick_gap_us is not None and (not math.isfinite(max_tick_gap_us) or max_tick_gap_us <= 0):
        raise ValueError("The test's maximum tick gap must be finite and positive")
    scale = 1_000_000 / core_hz
    within_interrupt_budget = handler < core_hz // 1000 and overruns == 0 and pending == 0
    tick_gap_ok = max_tick_gap_us is None or tick_gap * scale <= max_tick_gap_us
    return {"core_hz": core_hz, "measured_handlers": handlers, "measured_control_ticks": ticks,
            "max_handler_us": round(handler * scale, 3), "max_control_us": round(control * scale, 3),
            "max_handler_start_interval_us": round(handler_gap * scale, 3),
            "max_control_start_interval_us": round(tick_gap * scale, 3), "handler_overruns": overruns,
            "pending_systick_at_end": pending, "max_tick_gap_us": max_tick_gap_us,
            "interrupt_budget_pass": within_interrupt_budget, "pass": within_interrupt_budget and tick_gap_ok}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dump", type=Path, help="Frozen navigation trace or a halted timing snapshot with --timing")
    parser.add_argument("--timing", action="store_true", help="Read rt1186_navigation_timing and report timing in microseconds")
    parser.add_argument("--max-tick-gap-us", type=float, help="Optional acceptance threshold for the largest control start interval")
    args = parser.parse_args()
    if args.max_tick_gap_us is not None and not args.timing:
        parser.error("--max-tick-gap-us requires --timing")
    try:
        data = args.dump.read_bytes()
        if args.timing:
            report = read_timing(data, args.max_tick_gap_us)
            print(json.dumps(report, indent=2))
            return int(not report["pass"])
        rows = read_trace(data)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    writer = csv.DictWriter(sys.stdout, fieldnames=COLUMNS, lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    raise SystemExit(main())
