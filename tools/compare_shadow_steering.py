"""Compare ordinary and interior-arc commands at matched filmed checkpoints."""

import argparse
import json
from math import degrees, hypot, isfinite, pi, radians, remainder
from pathlib import Path

from check_odometry_trace import MEASUREMENTS, numbers, rows
from read_navigation_trace import read_trace


def checkpoints(dump, data, video):
    records = {(sample["session"], sample["index"]): sample for sample in read_trace(data)}
    if "steering_bias_rad" not in next(iter(records.values())):
        raise ValueError(f"{dump.name} requires a version 6 navigation trace")
    points = []
    for key, measurement in rows(video, MEASUREMENTS):
        if key not in records:
            raise ValueError(f"{video.name} sample {key} is outside {dump.name}")
        pose = numbers(measurement, *MEASUREMENTS[2:])
        if pose[3] < 0 or not 0 <= pose[4] <= pi:
            raise ValueError(f"{video.name} sample {key} has invalid pose margins")
        if points and key[1] <= points[-1][0]["index"]:
            raise ValueError(f"{video.name} checkpoints must be in capture order")
        points.append((records[key], pose))
    return points


def command(sample):
    fields = ("bearing_cdeg", "head_to_body_now_rad", "steering_bias_rad", "yaw_rate_rad_s", "field_cap_mps")
    if (sample["odometry"] != 1 or not all(sample[key] for key in
            ("gate_requested", "head_fresh", "reference_valid", "detected"))):
        return None
    bearing, transform, bias, yaw, cap = numbers(sample, *fields)
    lamp = remainder(radians(bearing / 100) + transform, 2 * pi)
    return {"lamp_bearing_deg": degrees(lamp), "steering_bias_deg": degrees(bias),
            "steering_angle_deg": degrees(remainder(lamp + bias, 2 * pi)),
            "yaw_rate_rad_s": yaw, "field_cap_mps": cap}


def compare(reference, candidate, max_position_gap, max_heading_gap, max_lamp_gap, *, arc_reference=False):
    if not reference or len(reference) != len(candidate):
        raise ValueError("Mark the same numbered checkpoints in both videos")
    results = []
    for number, ((direct, p), (arc, q)) in enumerate(zip(reference, candidate, strict=True), 1):
        distance = hypot(q[0] - p[0], q[1] - p[1]) + p[3] + q[3]
        heading = abs(remainder(q[2] - p[2], 2 * pi)) + p[4] + q[4]
        before, after = command(direct), command(arc)
        lamp_gap = None
        yaw_change = None
        issues = []
        if distance > max_position_gap or heading > max_heading_gap:
            issues.append("pose_mismatch")
        if before is None or after is None:
            issues.append("no_active_tracking_command")
        else:
            lamp_gap = abs(remainder(after["lamp_bearing_deg"] - before["lamp_bearing_deg"], 360))
            yaw_change = after["yaw_rate_rad_s"] - before["yaw_rate_rad_s"]
            if lamp_gap > max_lamp_gap:
                issues.append("lamp_bearing_mismatch")
            if not arc_reference and abs(before["steering_bias_deg"]) > 0.0001:
                issues.append("reference_has_steering_bias")
        results.append({"checkpoint": number, "reference_index": direct["index"], "arc_index": arc["index"],
                        "position_gap_upper_m": distance, "heading_gap_upper_deg": degrees(heading),
                        "lamp_bearing_gap_deg": lamp_gap, "yaw_command_change_rad_s": yaw_change,
                        "reference": before, "arc": after, "issues": issues})
    comparable = [row for row in results if not row["issues"]]
    changed = [r for r in comparable if abs(r["reference"]["steering_bias_deg"] - r["arc"]["steering_bias_deg"]) > 0.0001]
    matched_arc = sum(abs(r["reference"]["steering_bias_deg"]) > 0.0001 and
                      abs(r["arc"]["steering_bias_deg"]) > 0.0001 for r in changed)
    return {"matched_changed_arc_checkpoints": matched_arc, "reference_arc": arc_reference, "changed_bias_checkpoints": len(changed),
            "reference_bias_checkpoints": sum(abs(r["reference"]["steering_bias_deg"]) > 0.0001 for r in comparable),
            "reference_session": reference[0][0]["session"], "arc_session": candidate[0][0]["session"],
            "comparable_checkpoints": len(comparable),
            "arc_bias_checkpoints": sum(abs(row["arc"]["steering_bias_deg"]) > 0.0001 for row in comparable),
            "checkpoints": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arc-reference", action="store_true",
                        help="Compare two arc settings. Require active reference bias and a changed bias.")
    parser.add_argument("reference_bin", type=Path)
    parser.add_argument("reference_video_csv", type=Path, help="Matched measurements from align_odometry_video.py")
    parser.add_argument("arc_bin", type=Path)
    parser.add_argument("arc_video_csv", type=Path, help="Matched measurements from align_odometry_video.py")
    parser.add_argument("--max-position-gap-m", type=float, required=True)
    parser.add_argument("--max-heading-gap-deg", type=float, required=True)
    parser.add_argument("--max-lamp-gap-deg", type=float, required=True)
    args = parser.parse_args()
    gaps = (args.max_position_gap_m, args.max_heading_gap_deg, args.max_lamp_gap_deg)
    if not all(isfinite(gap) and gap > 0 for gap in gaps) or max(gaps[1:]) > 180:
        parser.error("Use finite positive comparison margins, with angle limits of at most 180 degrees")
    try:
        reference_data = args.reference_bin.read_bytes()
        arc_data = args.arc_bin.read_bytes()
        if reference_data == arc_data:
            raise ValueError("Use independent captures for the two builds")
        reference = checkpoints(args.reference_bin, reference_data, args.reference_video_csv)
        arc = checkpoints(args.arc_bin, arc_data, args.arc_video_csv)
        report = compare(reference, arc, gaps[0], radians(gaps[1]), gaps[2], arc_reference=args.arc_reference)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    if args.arc_reference and not report["matched_changed_arc_checkpoints"]:
        return 1
    return int(report["comparable_checkpoints"] != len(report["checkpoints"]) or not report["arc_bias_checkpoints"])


if __name__ == "__main__":
    raise SystemExit(main())
