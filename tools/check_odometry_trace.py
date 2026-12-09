"""Compare RT1186 navigation estimates with synchronized video measurements."""

import argparse
import csv
import json
from math import hypot, isfinite, pi, remainder
from pathlib import Path

from build_body_bench import BENCH_FOOTPRINT_AND_MARGIN_M, read_field_profile


MEASUREMENTS = (
    "session", "index", "x_m", "y_m", "heading_rad", "position_margin_m", "heading_margin_rad",
)
TRACE_FIELDS = (
    "session", "index", "elapsed_ms", "odometry", "x_m", "y_m", "heading_rad",
    "position_error_m", "heading_error_rad", "x_error_m", "y_error_m",
)
ODOM_VALID = 1


def rows(path, required):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        header = reader.fieldnames or ()
        if len(header) != len(set(header)) or not set(required) <= set(header):
            raise ValueError(f"{path}: missing or duplicate columns")
        seen = set()
        session = None
        for row in reader:
            try:
                sample = (int(row["session"]), int(row["index"]))
                if not 0 <= sample[0] <= 0xffffffff or not 0 < sample[1] <= 0xffffffff:
                    raise ValueError("invalid session or sample number")
                if sample in seen or (session is not None and sample[0] != session) or None in row:
                    raise ValueError("duplicate sample, mixed sessions, or unexpected column")
            except (ValueError, TypeError) as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error
            session = sample[0]
            seen.add(sample)
            yield sample, row
        if not seen:
            raise ValueError(f"{path}: no sample rows")


def numbers(row, *fields):
    try:
        values = tuple(float(row[field]) for field in fields)
    except (ValueError, TypeError) as error:
        raise ValueError(f"Missing or invalid value for {', '.join(fields)}") from error
    if not all(map(isfinite, values)):
        raise ValueError(f"Non-finite value for {', '.join(fields)}")
    return values


def field_reserve(sample, field):
    if field is None or sample["odometry"] != ODOM_VALID:
        return None
    keys = ("x_m", "y_m", "x_error_m", "y_error_m")
    if any(sample.get(key) is None or not isfinite(sample[key]) for key in keys):
        return None
    x, y, ex, ey = (sample[key] for key in keys)
    if min(ex, ey) < 0:
        return None
    return edge_clearances(x, y, ex, ey, field, BENCH_FOOTPRINT_AND_MARGIN_M)


def edge_clearances(x, y, ex, ey, field, allowance):
    (width, length), boundary_margin = field
    margin = allowance + boundary_margin
    return {"x_min_m": x - ex - margin, "x_max_m": width - x - ex - margin,
            "y_min_m": y - ey - margin, "y_max_m": length - y - ey - margin}


def matched_field_status(x, y, position_margin, field, footprint):
    lower = edge_clearances(x, y, position_margin, position_margin, field, footprint)
    (width, length), boundary_margin = field
    # A maximum radius proves containment, but cannot prove contact in a
    # specific direction. Use the centre itself for the upper bound.
    upper = edge_clearances(x, y, -position_margin, -position_margin,
                            ((width, length), -boundary_margin), 0.0)
    if min(upper.values()) <= 0:
        result = "outside_or_touching"
    elif min(lower.values()) <= 0:
        result = "uncertain"
    else:
        result = "clear"
    return {"result": result, "clearance_low_m": lower, "clearance_high_m": upper}


def field_intervals(observations, speed_bound):
    if len(observations) < 2:
        raise ValueError("Inter-sample clearance needs at least two matched observations")
    intervals = []
    for (before, x0, y0, margin0), (after, x1, y1, margin1) in zip(observations, observations[1:]):
        gap_ms = after["elapsed_ms"] - before["elapsed_ms"]
        if gap_ms <= 0 or after["index"] <= before["index"]:
            raise ValueError("Use matched observations in increasing time and sample order")
        travel = speed_bound * (gap_ms / 1000.0)
        if not isfinite(travel):
            raise ValueError("Invalid travel limit for a matched interval")
        minimum_travel = max(0.0, hypot(x1 - x0, y1 - y0) - margin0 - margin1)
        if minimum_travel > travel + 1e-12:
            raise ValueError(f"Observed displacement contradicts the speed bound at samples {before['index']}–{after['index']}")
        first = before["video_field"]["clearance_low_m"]
        last = after["video_field"]["clearance_low_m"]
        # At fraction u, the two endpoint cones give first-travel*u and
        # last-travel*(1-u). The minimum of their maximum is the crossing
        # of the cones, clamped to the ends when one dominates throughout.
        lower = {edge: max(a - travel, last[edge] - travel, 0.5 * (a + last[edge] - travel))
                 for edge, a in first.items()}
        intervals.append({"first_index": before["index"], "last_index": after["index"],
                          "first_elapsed_ms": before["elapsed_ms"], "last_elapsed_ms": after["elapsed_ms"],
                          "result": "clear" if min(lower.values()) > 0.0 else "unconfirmed",
                          "clearance_low_m": lower})
    tightest = min(((value, edge, item["first_index"], item["last_index"]) for item in intervals
                    for edge, value in item["clearance_low_m"].items()))
    value, edge, first_index, last_index = tightest
    return {"speed_bound_mps": speed_bound, "intervals": intervals,
            "confirmed_clear_intervals": sum(item["result"] == "clear" for item in intervals),
            "minimum_clearance": {"lower_m": value, "edge": edge, "first_index": first_index,
                                  "last_index": last_index}}


def compare(trace, measurements, field=None, footprint=None, speed_bound=None):
    output = []
    observations = []
    for (session, index), observation in measurements:
        key = (session, index)
        if key not in trace:
            raise ValueError(f"Sample {key} is outside the exported trace")
        record = trace[key]
        x, y, heading, dx, da = numbers(observation, *MEASUREMENTS[2:])
        if dx < 0 or not 0 <= da <= pi:
            raise ValueError(f"Invalid measurement uncertainty at sample {index}")
        elapsed, status = int(record["elapsed_ms"]), int(record["odometry"])
        sample = {"index": index, "elapsed_ms": elapsed}
        if field is not None:
            sample["video_field"] = matched_field_status(x, y, dx, field, footprint)
        if speed_bound is not None:
            observations.append((sample, x, y, dx))
        if status != ODOM_VALID:
            output.append({**sample, "result": "odometry_invalid", "status": status})
            continue
        tx, ty, th, radius, yaw, x_error, y_error = numbers(record, *TRACE_FIELDS[4:])
        if min(radius, yaw, x_error, y_error) < 0:
            raise ValueError(f"Negative trace error bounds at sample {index}")
        ex, ey = abs(x - tx), abs(y - ty)
        errors = {"radial_m": (hypot(ex, ey), dx, radius), "x_m": (ex, dx, x_error),
                  "y_m": (ey, dx, y_error), "heading_rad": (abs(remainder(heading - th, 2 * pi)), da, yaw)}
        limits = {}
        for name, (observed, uncertainty, budget) in errors.items():
            low, high = max(0.0, observed - uncertainty), observed + uncertainty
            limits[name] = {"error_low": low, "error_high": high, "bound": budget}
        if any(item["error_low"] > item["bound"] for item in limits.values()):
            result = "outside"
        elif any(item["error_high"] > item["bound"] for item in limits.values()):
            result = "uncertain"
        else:
            result = "covered"
        if field is not None:
            sample["controller_field_reserve_m"] = edge_clearances(tx, ty, x_error, y_error, field,
                                                                  BENCH_FOOTPRINT_AND_MARGIN_M)
        output.append({**sample, "result": result, "errors": limits})
    report = {"session": session, "samples": output}
    if field is not None:
        limiting = [(value, sample["index"], sample["elapsed_ms"], edge) for sample in output
                    for edge, value in sample["video_field"]["clearance_low_m"].items()]
        value, index, elapsed_ms, edge = min(limiting)
        report["field"] = {"footprint_m": footprint, "bench_allowance_m": BENCH_FOOTPRINT_AND_MARGIN_M,
                           "minimum_video_clearance": {"index": index, "elapsed_ms": elapsed_ms, "edge": edge,
                                                       "lower_m": value},
                           "confirmed_clear_samples": sum(s["video_field"]["result"] == "clear" for s in output)}
        if speed_bound is not None:
            report["field"]["between_samples"] = field_intervals(observations, speed_bound)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, help="Frozen RT1186 navigation dump or exported navigation CSV with per-axis errors")
    parser.add_argument("measurements", type=Path, help="Video measurements matched by session and sample index")
    parser.add_argument("--field-profile", type=Path, help="Surveyed field profile used by the RT1186 build")
    parser.add_argument("--footprint-m", type=float, help="Measured maximum horizontal distance from ball center to the outside of the vehicle")
    parser.add_argument("--speed-bound-mps", type=float, help="Conservative measured ball-centre speed bound for checking between samples")
    args = parser.parse_args()
    if (args.field_profile is None) != (args.footprint_m is None):
        parser.error("Field verification requires both --field-profile and --footprint-m")
    if args.footprint_m is not None and (not isfinite(args.footprint_m) or args.footprint_m <= 0):
        parser.error("Use a finite positive measured vehicle footprint")
    if args.speed_bound_mps is not None and (args.field_profile is None or not isfinite(args.speed_bound_mps)
                                           or args.speed_bound_mps <= 0):
        parser.error("Inter-sample verification requires a field profile and a finite positive speed bound")
    try:
        if args.trace.suffix.lower() == ".bin":
            from read_navigation_trace import read_trace

            trace = {(record["session"], record["index"]): record for record in read_trace(args.trace.read_bytes())}
        else:
            trace = dict(rows(args.trace, TRACE_FIELDS))
        field = read_field_profile(args.field_profile) if args.field_profile else None
        report = compare(trace, rows(args.measurements, MEASUREMENTS), field, args.footprint_m, args.speed_bound_mps)
    except (OSError, KeyError, ValueError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    if args.speed_bound_mps is not None:
        intervals = report["field"]["between_samples"]
        if intervals["confirmed_clear_intervals"] != len(intervals["intervals"]):
            return 1
    return int(any(sample["result"] != "covered" or
                   (field is not None and sample["video_field"]["result"] != "clear") for sample in report["samples"]))


if __name__ == "__main__":
    raise SystemExit(main())
