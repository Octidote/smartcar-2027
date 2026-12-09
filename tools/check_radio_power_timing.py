"""Compare radio supply measurements with wireless packet deadlines on a shared clock."""

import argparse
from bisect import bisect_left, bisect_right
import json
from math import isfinite
from pathlib import Path

from calibrate_head_link import HEAD_MAX_SAMPLE_AGE_MS, read_capture, read_logic2_capture
from check_body_power import read_trace


RAILS = ("head_radio_v", "body_radio_v")


def transport_deadline(path):
    profile = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(profile, dict) or set(profile) != {"transport_ms", "uncertainty_ms"}:
        raise ValueError("Use a head-link transport profile")
    if any(type(value) is not int or value < 0 for value in profile.values()):
        raise ValueError("Transport profile needs nonnegative integer milliseconds")
    deadline = profile["transport_ms"] + profile["uncertainty_ms"]
    if not 0 < deadline < HEAD_MAX_SAMPLE_AGE_MS:
        raise ValueError("Transport deadline must be within the firmware's age budget")
    return deadline


def analyze(records, readings, times_ms, deadline_ms, floors, voltage_error, clock_error, offset_ms):
    groups = {status: {"frames": 0, "possible_rail_dip": 0, "confirmed_rail_dip": 0}
              for status in ("on_time", "late", "missing", "ambiguous")}
    details = []
    overlaps = 0
    previous_end = None
    for sequence, tx, rx, _ in records:
        start = tx + offset_ms
        end = start + deadline_ms
        if previous_end is not None and start - clock_error <= previous_end + clock_error:
            overlaps += 1
        previous_end = end
        lo = bisect_right(times_ms, start - clock_error) - 1
        hi = bisect_left(times_ms, end + clock_error)
        if lo < 0 or hi == len(times_ms):
            raise ValueError(f"Supply trace does not bracket the full transmit window for sequence {sequence}")
        if rx is None:
            status = "missing"
        elif rx - tx + clock_error <= deadline_ms:
            status = "on_time"
        elif rx - tx - clock_error > deadline_ms:
            status = "late"
        else:
            status = "ambiguous"
        group = groups[status]
        group["frames"] += 1
        rails = {}
        # Samples outside the guaranteed common interval can indicate a possible
        # coincidence. Count a confirmed dip only inside that common interval.
        inside_lo = bisect_left(times_ms, start + clock_error, lo, hi + 1)
        inside_hi = bisect_right(times_ms, end - clock_error, lo, hi + 1)
        for rail, floor in zip(RAILS, floors, strict=True):
            values = readings[rail]
            lowest = min(values[lo:hi + 1])
            requested_window = values[inside_lo:inside_hi]
            rails[rail] = {
                "lowest_sample_v": lowest,
                "possible_dip": lowest - voltage_error < floor,
                "confirmed_dip": bool(requested_window and min(requested_window) + voltage_error < floor),
            }
        group["possible_rail_dip"] += int(any(row["possible_dip"] for row in rails.values()))
        group["confirmed_rail_dip"] += int(any(row["confirmed_dip"] for row in rails.values()))
        if status != "on_time":
            details.append({"sequence": sequence, "status": status, "tx_ms": tx, "rx_ms": rx,
                            "supply_window_ms": [start - clock_error, end + clock_error], "rails": rails})
    return {"transport_deadline_ms": deadline_ms, "frames_by_outcome": groups,
            "overlapping_adjacent_windows": overlaps, "not_clearly_on_time": details}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uart", type=Path)
    parser.add_argument("supply", type=Path)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--logic2", action="store_true")
    parser.add_argument("--rail-floors-v", type=float, nargs=2, required=True, metavar=("HEAD", "BODY"))
    parser.add_argument("--voltage-error-v", type=float, required=True)
    parser.add_argument("--clock-error-ms", type=float, required=True,
                        help="Bound on timestamp and time-alignment error")
    parser.add_argument("--supply-offset-ms", type=float, default=0.0,
                        help="Add this to UART time to obtain time on the supply trace")
    parser.add_argument("--max-sample-us", type=float, required=True)
    args = parser.parse_args()
    positive = (*args.rail_floors_v, args.voltage_error_v, args.clock_error_ms, args.max_sample_us)
    if not all(isfinite(value) and value > 0 for value in positive) or not isfinite(args.supply_offset_ms):
        parser.error("Use finite limits and positive error allowances")
    try:
        deadline = transport_deadline(args.profile)
        if 2 * args.clock_error_ms >= deadline:
            raise ValueError("Clock error is too large to resolve the transport window")
        read = read_logic2_capture if args.logic2 else read_capture
        records, diagnostics = read(args.uart)
        if not records:
            raise ValueError("UART capture has no packets")
        if (diagnostics.get("head_tx_unframed_bytes") or
                any((b[0] - a[0]) % 65536 != 1 for a, b in zip(records, records[1:]))):
            raise ValueError("Missing Head TX evidence; capture every transmitted frame")
        readings, times = read_trace(args.supply, RAILS, with_timestamps=True)
        if set(readings) != set(RAILS):
            raise ValueError("Supply CSV needs time_s, head_radio_v and body_radio_v")
        max_gap = 1e6 * max(b - a for a, b in zip(times, times[1:]))
        if max_gap > args.max_sample_us + 1e-7:
            raise ValueError("Supply trace contains gaps beyond the specified sample interval")
        report = analyze(records, readings, [t * 1000 for t in times], deadline, args.rail_floors_v,
                         args.voltage_error_v, args.clock_error_ms, args.supply_offset_ms)
    except (OSError, OverflowError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
