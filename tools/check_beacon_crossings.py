"""Prepare and score real beacon-controller crossing trials from a CSV log."""

import argparse
import csv
import json
from math import ceil, isfinite
from pathlib import Path
from statistics import median

from calibrate_stop_envelope import calibrate as fit_stop_envelope, read_trials as read_stop_trials


PLAN = {
    "screen": [(method, 0, 150, 10) for method in ("control", "bare", "reflector")],
    "coverage": [("selected", offset, speed, 5) for speed in (150, 300) for offset in (-50, -25, 0, 25, 50)],
    "roll": [("control_before", 0, 150, 2)] + [
        (f"axis_{axis}_{angle:03}", 0, 150, 2) for axis in ("a", "b") for angle in (0, 90, 180, 270)
    ] + [("control_after", 0, 150, 2)],
}
FIELDS = ("method", "offset_mm", "target_mm_s", "attempt", "result", "measured_mm_s", "video", "notes")
VIDEO_FIELDS = ("marker_1_ms", "marker_2_ms", "interval_margin_ms",
                "marker_spacing_mm", "spacing_margin_mm", "actual_offset_mm", "offset_margin_mm")
CROSSING_FIELDS = ("lamp_entry_ms", "lamp_exit_ms", "lamp_interval_margin_ms",
                   "lamp_spacing_mm", "lamp_spacing_margin_mm")
ROLL_FIELDS = ("roll_angle_deg", "roll_margin_deg")
OUTCOMES = {"hit", "miss", "invalid"}
OFFSET_TOLERANCE_MM = 5.0
SPEED_TOLERANCE = 0.10
BEFORE = ("control_before", 0, 150, 2)
AFTER = ("control_after", 0, 150, 2)


def recommend_spacing(target_mm_s, fps, spacing_margin_mm, frame_margin):
    if not all(isfinite(v) and v > 0 for v in (target_mm_s, fps, spacing_margin_mm, frame_margin)):
        raise ValueError("Target speed, cadence, spacing uncertainty and frame uncertainty must be positive")
    # Use only part of the allowed band for camera/ruler error at nominal speed.
    # The remaining tolerance accommodates small changes in the actual approach.
    tolerance = SPEED_TOLERANCE / 2
    interval_margin = frame_margin / fps
    minimum = (spacing_margin_mm + (1 + tolerance) * target_mm_s * interval_margin) / tolerance
    return {
        "target_mm_s": target_mm_s,
        "capture_fps": fps,
        "interval_margin_ms": interval_margin * 1000,
        "spacing_margin_mm": spacing_margin_mm,
        "marker_spacing_mm": ceil(minimum / 10) * 10,
    }


def conditions(phase, control_checks, speeds=None):
    plan = PLAN[phase] if speeds is None else [
        ("selected", offset, speed, 5) for speed in speeds for offset in (-50, -25, 0, 25, 50)
    ]
    return [BEFORE, *plan, AFTER] if control_checks else plan


def prepare(path, phase, measured=False, control_checks=False, speeds=None, through_lamp=False):
    with path.open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        header = (*FIELDS, *VIDEO_FIELDS) if measured else FIELDS
        if through_lamp:
            header = (*header, *CROSSING_FIELDS)
        header = (*header, *ROLL_FIELDS) if phase == "roll" else header
        writer.writerow(header)
        for method, offset, speed, count in conditions(phase, control_checks, speeds):
            for attempt in range(1, count + 1):
                writer.writerow((method, offset, speed, attempt, *([""] * (len(header) - 4))))


def interval_speed(values):
    t1, t2, time_margin, spacing, spacing_margin = values
    if not all(map(isfinite, values)):
        raise ValueError("video measurements must be finite")
    interval = t2 - t1
    if t1 < 0 or not 0 < time_margin < interval or not 0 < spacing_margin < spacing:
        raise ValueError("video measurements need ordered timestamps and positive error margins")
    speed_low = 1000 * (spacing - spacing_margin) / (interval + time_margin)
    speed_high = 1000 * (spacing + spacing_margin) / (interval - time_margin)
    return 1000 * spacing / interval, speed_low, speed_high


def video_measurement(row, offset, target):
    *timing, actual_offset, offset_margin = [float(row[field]) for field in VIDEO_FIELDS]
    if not all(map(isfinite, (actual_offset, offset_margin))) or offset_margin <= 0:
        raise ValueError("video offset needs a finite value and positive error margin")
    if abs(actual_offset - offset) + offset_margin > OFFSET_TOLERANCE_MM:
        raise ValueError("video offset interval is outside the planned corridor: record invalid and repeat")
    speed, low, high = interval_speed(timing)
    if low < target * (1 - SPEED_TOLERANCE) or high > target * (1 + SPEED_TOLERANCE):
        raise ValueError("video approach speed interval is outside the target band: record invalid and repeat")
    return speed, low, high


def lamp_measurement(row):
    values = [float(row[field]) for field in CROSSING_FIELDS]
    entry, _, _, spacing, spatial_error = values
    _, low, high = interval_speed(values)
    if entry <= float(row["marker_2_ms"]):
        raise ValueError("lamp entry must follow both approach marks in the same video")
    if spacing - spatial_error < 100 or spacing + spatial_error > 200:
        raise ValueError("lamp marks must span 100–200 mm across the center, including spacing uncertainty")
    return low, high


def roll_angle(row, method):
    angle, margin = (float(row[field]) for field in ROLL_FIELDS)
    if not all(map(isfinite, (angle, margin))) or not 0 <= angle < 360 or margin <= 0:
        raise ValueError("roll angle must be in [0, 360) with a positive measurement margin")
    target = int(method.rsplit("_", 1)[1])
    difference = abs((angle - target + 180) % 360 - 180)
    if difference + margin > 45:
        raise ValueError("roll angle interval crosses the planned quadrant: record invalid and repeat")
    return angle


def read_trials(path, phase, require_measured=False, control_checks=False, speeds=None, through_lamp=False):
    plan = {(method, offset, speed): count for method, offset, speed, count in conditions(phase, control_checks, speeds)}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        header = tuple(reader.fieldnames or ())
        approach_header = (*FIELDS, *VIDEO_FIELDS)
        crossing_header = (*approach_header, *CROSSING_FIELDS)
        crossing = header == crossing_header
        measured = header == approach_header or crossing
        valid_headers = ((*FIELDS, *ROLL_FIELDS),) if phase == "roll" else (FIELDS, approach_header)
        if phase == "coverage":
            valid_headers = (*valid_headers, crossing_header)
        if header not in valid_headers:
            raise ValueError("CSV header differs from the prepared trial sheet")
        if require_measured and (phase != "coverage" or not measured):
            raise ValueError("Measured coverage requires the extended video trial sheet")
        if through_lamp and not crossing:
            raise ValueError("Speed evidence requires a coverage sheet with both approach and across-lamp timestamps")
        trials = {key: {} for key in plan}
        seen = set()
        for row in reader:
            try:
                key = (row["method"], int(row["offset_mm"]), int(row["target_mm_s"]))
                attempt = int(row["attempt"])
                identity = (key, attempt)
                if key not in plan or attempt < 1 or identity in seen or None in row:
                    raise ValueError("unexpected condition or repeated trial number")
                seen.add(identity)
                result = (row["result"] or "").strip().lower()
                speed_text = (row["measured_mm_s"] or "").strip()
                video = (row["video"] or "").strip()
                if not result and not any((row.get(field) or "").strip() for field in header[5:]):
                    continue
                if result not in OUTCOMES:
                    raise ValueError("completed trial needs hit, miss or invalid")
                if result == "invalid":
                    if not (row["notes"] or "").strip():
                        raise ValueError("invalid trial needs a reason")
                elif not video:
                    raise ValueError("hit or miss needs a video reference")
                speed = float(speed_text) if speed_text else None
                if speed is not None and (not isfinite(speed) or speed <= 0):
                    raise ValueError("measured speed must be finite and positive")
                bounds = None
                crossing_bounds = None
                coverage_sample = phase == "coverage" and key[0] == "selected" and result != "invalid"
                if measured and result != "invalid" and key[0] not in ("control_before", "control_after"):
                    calculated, low, high = video_measurement(row, key[1], key[2])
                    if speed is not None and abs(speed - calculated) > 1.0:
                        raise ValueError("manual speed differs from video-derived speed")
                    speed, bounds = calculated, (low, high)
                    if crossing:
                        crossing_bounds = lamp_measurement(row)
                rolling_sample = phase == "roll" and key[0].startswith("axis_") and result != "invalid"
                angle = roll_angle(row, key[0]) if rolling_sample else None
                needs_speed = coverage_sample or rolling_sample
                if needs_speed and speed is None:
                    raise ValueError("trial needs a measured speed")
                band = max(15, key[2] * 0.1)
                if needs_speed and abs(speed - key[2]) > band:
                    raise ValueError("speed is outside this condition: record invalid and repeat")
                trials[key][attempt] = (result, speed, bounds, angle, reader.line_num, crossing_bounds)
            except (TypeError, ValueError) as error:
                raise ValueError(f"Row {reader.line_num}: {error}") from error
        for key, attempts in trials.items():
            if attempts and len(attempts) != max(attempts):
                raise ValueError(f"{key} has gaps between completed attempts")
    return trials


def score(path, phase, require_measured=False, control_checks=False, speeds=None, through_lamp=False):
    trials = read_trials(path, phase, require_measured, control_checks, speeds, through_lamp)
    cells = []
    used_rows = {}
    for method, offset, speed, required in conditions(phase, control_checks, speeds):
        attempts = trials[method, offset, speed]
        # Take the first required valid trials by attempt number. Repeats can
        # replace invalid trials, but cannot erase an earlier measured miss.
        samples = [sample for _, sample in sorted(attempts.items()) if sample[0] != "invalid"][:required]
        hits = sum(result == "hit" for result, *_ in samples)
        measured = [value for _, value, *_ in samples if value is not None]
        intervals = [bounds for _, _, bounds, *_ in samples if bounds is not None]
        angles = [angle for _, _, _, angle, *_ in samples if angle is not None]
        crossing_intervals = [bounds for *_, bounds in samples if bounds is not None]
        used_rows.setdefault(method, []).extend(line for *_, line, _ in samples)
        cells.append({"method": method, "offset_mm": offset, "target_mm_s": speed,
                      "required": required, "valid": len(samples), "hits": hits,
                      "misses": len(samples) - hits,
                      "invalid_attempts": sum(result == "invalid" for result, *_ in attempts.values()),
                      "median_mm_s": median(measured) if measured else None,
                      "video_verified_trials": len(intervals),
                      "video_speed_span_mm_s": [min(low for low, _ in intervals), max(high for _, high in intervals)]
                      if intervals else None,
                      "lamp_speed_span_mm_s": [min(low for low, _ in crossing_intervals),
                                               max(high for _, high in crossing_intervals)]
                      if crossing_intervals else None,
                      "pass": hits == required})
        if phase == "roll" and method.startswith("axis_"):
            cells[-1]["observed_roll_angles_deg"] = angles
    if phase == "screen":
        selected = [cell["method"] for cell in cells[1:] if cell["pass"]] if cells[0]["pass"] else []
        passed = bool(selected)
        extra = {"controller_control_pass": cells[0]["pass"], "passing_shells": selected}
    else:
        passed = all(cell["pass"] for cell in cells)
        extra = {}
        if phase == "roll" or control_checks:
            before, after = used_rows["control_before"], used_rows["control_after"]
            evidence_rows = [line for method, lines in used_rows.items()
                             if method.startswith("axis_") or method == "selected" for line in lines]
            bracketed = bool(before and evidence_rows and after and
                             max(before) < min(evidence_rows) <= max(evidence_rows) < min(after))
            controls_pass = bracketed and cells[0]["pass"] and cells[-1]["pass"]
            extra.update(controller_control_pass=controls_pass, controls_bracket_trials=bracketed)
            passed = passed and controls_pass
    return {"phase": phase, "pass": passed, "conditions": cells, **extra}


def check_speed_evidence(coverage_path, coverage_speeds, stop_path, stop_speeds, candidate, directional):
    coverage = score(coverage_path, "coverage", require_measured=True, control_checks=True,
                     speeds=coverage_speeds, through_lamp=True)
    stop = fit_stop_envelope(read_stop_trials(stop_path, stop_speeds, directional), directional)
    top = [cell for cell in coverage["conditions"]
           if cell["method"] == "selected" and cell["target_mm_s"] == max(coverage_speeds)]
    coverage_low = min((cell["video_speed_span_mm_s"] or [0.0])[0] for cell in top)
    lamp_low = min((cell["lamp_speed_span_mm_s"] or [0.0])[0] for cell in top)
    stop_max = stop["profile"]["max_speed_mps"] * 1000.0 if stop["profile"] else None
    checks = {
        "measured_coverage_pass": coverage["pass"],
        "coverage_speed_floor_met": coverage_low >= candidate,
        "lamp_speed_floor_met": lamp_low >= candidate,
        "stop_holdout_pass": stop["profile"] is not None,
        "stop_speed_floor_met": stop_max is not None and stop_max >= candidate,
    }
    passed = all(checks.values())
    profile = None
    if passed:
        profile = {**stop["profile"], "max_speed_mps": min(coverage_low, stop_max) / 1000.0,
                   "crossing_speed_mps": candidate / 1000.0}
    return {"pass": passed, "checks": checks, "candidate_mm_s": candidate, "profile": profile,
            "top_coverage_lower_mm_s": coverage_low, "top_lamp_lower_mm_s": lamp_low,
            "stop_profile_max_mm_s": stop_max,
            "coverage": coverage, "stop": stop}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    for action in ("prepare", "score"):
        command = commands.add_parser(action)
        command.add_argument("phase", choices=PLAN)
        command.add_argument("capture", type=Path)
        command.add_argument("--measured", action="store_true",
                             help="Prepare or require coverage with video-based speed and offset verification")
        command.add_argument("--control-checks", action="store_true",
                             help="Require two reference-object trials before and after coverage")
        command.add_argument("--through-lamp", action="store_true",
                             help="Include or require a second speed interval across the lamp center")
        command.add_argument("--speeds", nargs="+", type=int, metavar="MM_S",
                             help="Coverage bands in mm/s (default: 150 300)")
    evidence = commands.add_parser("speed-evidence", help="Check crossing and stopping evidence for a candidate speed")
    evidence.add_argument("coverage", type=Path)
    evidence.add_argument("stops", type=Path)
    evidence.add_argument("--coverage-speeds", nargs="+", type=int, required=True, metavar="MM_S")
    evidence.add_argument("--stop-speeds", nargs="+", type=int, required=True, metavar="MM_S")
    evidence.add_argument("--candidate-mm-s", required=True, type=float)
    evidence.add_argument("--directional", action="store_true", help="Use the directional stop trial sheet")
    evidence.add_argument("--profile", type=Path, help="Write navigation profile from passing crossing and stop evidence")
    video = commands.add_parser("plan-video", help="Estimate marker spacing for the phone's capture cadence")
    video.add_argument("--fps", required=True, type=float)
    video.add_argument("--speed", type=float, nargs="+", default=(150, 300), metavar="MM_S")
    video.add_argument("--spacing-margin-mm", type=float, default=1.0)
    video.add_argument("--interval-margin-frames", type=float, default=1.0,
                       help="Timing uncertainty for the interval across both marks, in frame periods")
    args = parser.parse_args()
    if args.action == "plan-video":
        try:
            plans = [recommend_spacing(speed, args.fps, args.spacing_margin_mm, args.interval_margin_frames)
                     for speed in args.speed]
        except (ValueError, OverflowError) as error:
            parser.error(str(error))
        print(json.dumps(plans, indent=2, allow_nan=False))
        return 0
    if args.action == "speed-evidence":
        for speeds in (args.coverage_speeds, args.stop_speeds):
            if any(speed <= 0 for speed in speeds) or len(set(speeds)) != len(speeds):
                parser.error("Use distinct positive speed bands")
        if not isfinite(args.candidate_mm_s) or args.candidate_mm_s <= 0:
            parser.error("Use a positive finite candidate speed")
        try:
            report = check_speed_evidence(args.coverage, args.coverage_speeds, args.stops, args.stop_speeds,
                                          args.candidate_mm_s, args.directional)
            if args.profile and report["profile"]:
                with args.profile.open("x", encoding="utf-8") as stream:
                    json.dump(report["profile"], stream, indent=2, allow_nan=False)
                    stream.write("\n")
        except (OSError, ValueError) as error:
            parser.error(str(error))
        print(json.dumps(report, indent=2, allow_nan=False))
        return int(not report["pass"])
    if args.measured and args.phase != "coverage":
        parser.error("--measured applies to coverage trials")
    if args.through_lamp and not args.measured:
        parser.error("--through-lamp requires --measured coverage")
    if args.control_checks and args.phase != "coverage":
        parser.error("--control-checks applies to coverage trials")
    if args.speeds is not None and (args.phase != "coverage" or any(speed <= 0 for speed in args.speeds) or
                                   len(set(args.speeds)) != len(args.speeds)):
        parser.error("--speeds requires coverage and distinct positive speed bands")
    try:
        if args.action == "prepare":
            prepare(args.capture, args.phase, args.measured, args.control_checks, args.speeds, args.through_lamp)
            return 0
        report = score(args.capture, args.phase, args.measured, args.control_checks, args.speeds, args.through_lamp)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not report["pass"])


if __name__ == "__main__":
    raise SystemExit(main())
