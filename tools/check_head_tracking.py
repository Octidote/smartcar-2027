"""Estimate static head mounting yaw and dynamic tracking error from matched video angles."""

import argparse
import csv
import json
from math import atan2, cos, degrees, fsum, hypot, isfinite, radians, remainder, sin
from pathlib import Path


FIELDS = ("run", "condition", "time_ms", "head_deg", "body_deg", "margin_deg", "source")
CONDITIONS = ("static", "straight", "left", "right", "reverse", "stop", "crossing")


def read_trials(path):
    runs = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError("Use the documented head tracking CSV header")
        for row in reader:
            try:
                run, condition, source = (row[field] for field in ("run", "condition", "source"))
                if None in row or not run or condition not in CONDITIONS or not (source or "").strip():
                    raise ValueError("missing run, condition or video reference")
                time, head, body, margin = (float(row[field]) for field in FIELDS[2:6])
                if not all(map(isfinite, (time, head, body, margin))) or time < 0 or not 0 < margin <= 30:
                    raise ValueError("timestamps and angle uncertainty are invalid")
                if not -180 <= head <= 180 or not -180 <= body <= 180:
                    raise ValueError("use signed angles within ±180 degrees")
                previous = runs.setdefault(run, [])
                if previous and (time <= previous[-1][1] or condition != previous[0][0]):
                    raise ValueError("run must have one condition and increasing time")
                previous.append((condition, time, remainder(head - body, 360), margin))
            except (TypeError, ValueError) as error:
                raise ValueError(f"Row {reader.line_num}: {error}") from error
    if not runs or any(len(series) < 3 for series in runs.values()):
        raise ValueError("Record at least three samples per run")
    if {series[0][0] for series in runs.values()} != set(CONDITIONS):
        raise ValueError("Record static, straight, both turns, reversal, stop and beacon crossing")
    return runs


def evaluate(runs, sensor_error_deg):
    static = [radians(angle) for series in runs.values() for condition, _, angle, _ in series if condition == "static"]
    x, y = (fsum(fn(angle) for angle in static) for fn in (cos, sin))
    if hypot(x, y) < 0.9 * len(static):
        raise ValueError("Static marks do not consistently identify the forward direction")
    mounting = degrees(atan2(y, x))
    result = {}
    for run, series in runs.items():
        errors = [abs(remainder(angle - mounting, 360)) + margin for _, _, angle, margin in series]
        result[run] = {"condition": series[0][0], "samples": len(series),
                       "max_observed_error_deg": max(errors), "last_observed_error_deg": errors[-1]}
    measured_error = max(row["max_observed_error_deg"] for row in result.values())
    return {
        "static_head_to_body_yaw_rad": radians(mounting),
        "max_observed_tracking_error_deg": measured_error,
        "optical_error_rad_candidate": radians(measured_error + sensor_error_deg),
        "runs": result,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video_angles", type=Path)
    parser.add_argument("--sensor-error-deg", type=float, required=True, help="Independent worst-case bearing sensor error")
    args = parser.parse_args()
    if not 0 <= args.sensor_error_deg < 90:
        parser.error("Use an optical sensor error between 0 and 90 degrees")
    try:
        report = evaluate(read_trials(args.video_angles), args.sensor_error_deg)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
