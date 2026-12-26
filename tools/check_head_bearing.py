"""Check independent light-on and light-off captures of the head's actual output."""

import argparse
import csv
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path

from calibrate_head_bench import percentile
from read_head_bench import OBSERVATION_COLUMNS


POSITIONS = set(range(16))
MIN_QUALITY = 55  # HEAD_MIN_QUALITY in firmware/body/params.h
LOCK_FRAMES = 3  # HEAD_LOCK_FRAMES in firmware/body/params.h
LOCK_MAX_CHANGE_CDEG = 4500  # HEAD_LOCK_MAX_CHANGE_CDEG in firmware/body/params.h
MANIFEST_FIELDS = ("condition", "bearing_deg", "capture")


def capture_frames(path):
    previous = None
    missing = 0
    longest_gap = 0
    frames = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(OBSERVATION_COLUMNS):
            raise ValueError(f"{path.name} needs the observation CSV from read_head_bench.py")
        for row in reader:
            try:
                if None in row:
                    raise ValueError("unexpected observation column")
                sequence = int(row["sequence"])
                detected = int(row["detected"])
                bearing = float(row["bearing_deg"])
                quality = int(row["quality"])
                age = int(row["sample_age_ms"])
                if not 0 <= sequence <= 65535 or not 0 <= age <= 65535:
                    raise ValueError("sequence or age outside wire format")
                if detected == 1:
                    if not -180 <= bearing <= 180 or not 1 <= quality <= 100:
                        raise ValueError("invalid detected bearing or quality")
                elif detected != 0 or bearing != 0 or quality != 0:
                    raise ValueError("invalid undetected observation")
                gap = 0
                if previous is not None:
                    advance = (sequence - previous) % 65536
                    if not 0 < advance < 32768:
                        raise ValueError("duplicate sequence, out-of-order capture, or head reset")
                    gap = advance - 1
                    missing += gap
                    longest_gap = max(longest_gap, gap)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path.name} row {reader.line_num}: {error}") from error
            previous = sequence
            frames.append((detected == 1 and quality >= MIN_QUALITY, bearing, age, gap))
    return frames, missing, longest_gap


def longest_false_lock_streak(frames, max_age_ms):
    previous_cdeg = None
    streak = longest = 0
    for detected, bearing, age, gap in frames:
        if not detected or age >= max_age_ms:
            previous_cdeg = None
            streak = 0
            continue
        bearing_cdeg = round(bearing * 100)
        if gap or previous_cdeg is None:
            streak = 0
        else:
            change_cdeg = abs((bearing_cdeg - previous_cdeg + 18000) % 36000 - 18000)
            if change_cdeg > LOCK_MAX_CHANGE_CDEG:
                streak = 0
        previous_cdeg = bearing_cdeg
        streak += 1
        longest = max(longest, streak)
    return longest


def light_on_metrics(frames, missing, expected, margin, max_age_ms):
    errors = []
    streak = longest_unusable = delivered_streak = longest_delivered = 0
    for locked, bearing, age, gap in frames:
        streak += gap
        if locked and age < max_age_ms:
            errors.append((bearing - expected + 180) % 360 - 180)
            longest_unusable = max(longest_unusable, streak)
            streak = delivered_streak = 0
        else:
            streak += 1
            delivered_streak += 1
            longest_unusable = max(longest_unusable, streak)
            longest_delivered = max(longest_delivered, delivered_streak)
    absolute = [min(180.0, abs(error) + margin) for error in errors]
    return dict(usable_fraction=len(errors) / (len(frames) + missing),
                longest_unusable_delivered_streak=longest_delivered,
                longest_unusable_windows=longest_unusable, reference_margin_deg=margin,
                signed_error_median_deg=percentile(errors, .5) if errors else None,
                absolute_error_p95_deg=percentile(absolute, .95) if errors else None,
                absolute_error_worst_deg=max(absolute, default=None))


def evaluate(args):
    conditions = {}
    files_used = set()
    with args.manifest.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if rows.fieldnames not in (list(MANIFEST_FIELDS), [*MANIFEST_FIELDS, "reference_margin_deg"]):
            raise ValueError("Manifest needs condition,bearing_deg,capture; leave bearing_deg blank for light-off")
        for row in rows:
            if None in row or any(value is None for value in row.values()):
                raise ValueError(f"Manifest row {rows.line_num} has missing or extra columns")
            condition = row["condition"].strip()
            angle = float(row["bearing_deg"]) if row["bearing_deg"] else None
            capture = row["capture"].strip()
            if not condition or not capture:
                raise ValueError(f"Manifest row {rows.line_num} needs a condition and a unique capture file")
            path = (args.manifest.parent / capture).resolve()
            digest = sha256(path.read_bytes()).digest()
            if digest in files_used:
                raise ValueError(f"Manifest row {rows.line_num} reuses capture data")
            if angle is not None and (not isfinite(angle) or (angle / 22.5) % 1 != 0):
                raise ValueError(f"Manifest row {rows.line_num} needs an angle on the 22.5 degree grid")
            margin_text = row.get("reference_margin_deg", "").strip()
            margin = float(margin_text) if margin_text else 0.0
            if (not isfinite(margin) or not 0 <= margin < 11.25 or (angle is None and margin != 0) or
                    ("reference_margin_deg" in row and angle is not None and not margin_text)):
                raise ValueError(f"Manifest row {rows.line_num} needs a reference margin in [0, 11.25) degrees for light-on")
            position = None if angle is None else int(angle / 22.5) % 16
            captures = conditions.setdefault(condition, {})
            if position in captures:
                raise ValueError(f"Manifest row {rows.line_num} repeats a position")
            captures[position] = path, margin
            files_used.add(digest)
    if not conditions or any(set(captures) != POSITIONS | {None} for captures in conditions.values()):
        raise ValueError("Each condition needs a light-off capture and all sixteen bearings")

    results, issues = [], []
    for condition, captures in conditions.items():
        for position, (path, margin) in captures.items():
            expected = None if position is None else 22.5 * position
            frames, missing, longest_gap = capture_frames(path)
            if len(frames) < args.min_frames:
                raise ValueError(f"{path.name} needs at least {args.min_frames} delivered frames")
            total = len(frames) + missing
            label = f"{condition}/{path.name}"
            row = {"condition": condition, "expected_deg": expected, "capture": str(path),
                   "received": len(frames), "missing": missing, "longest_sequence_gap": longest_gap}
            if missing / total > args.max_loss:
                issues.append(f"{label}: frame loss exceeded the limit")
            if expected is None:
                false = sum(locked for locked, _, _, _ in frames)
                row["false_detections"] = false
                false_streak = longest_false_lock_streak(frames, args.max_age_ms)
                row["longest_false_lock_streak"] = false_streak
                if args.reject_false_locks and false_streak >= LOCK_FRAMES:
                    issues.append(f"{label}: consecutive fresh false detections could acquire a bearing lock")
                if false / len(frames) > args.max_false:
                    issues.append(f"{label}: light-off false detections exceeded the limit")
            else:
                metrics = light_on_metrics(frames, missing, expected, margin, args.max_age_ms)
                row.update(metrics)
                if row["usable_fraction"] < args.min_detection:
                    issues.append(f"{label}: usable detections fell below the required fraction")
                p95 = row["absolute_error_p95_deg"]
                if p95 is not None and p95 > args.max_p95_deg:
                    issues.append(f"{label}: 95th percentile angle error exceeded the limit")
                worst = row["absolute_error_worst_deg"]
                if worst is not None and worst > args.max_error_deg:
                    issues.append(f"{label}: largest angle error exceeded the limit")
                if args.max_unusable_windows is not None and row["longest_unusable_windows"] > args.max_unusable_windows:
                    issues.append(f"{label}: consecutive missing or unusable windows exceeded the limit")
            results.append(row)
    return {"conditions": results, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--min-frames", type=int, default=100)
    parser.add_argument("--max-age-ms", type=int, required=True)
    parser.add_argument("--min-detection", type=float, required=True)
    parser.add_argument("--max-false", type=float, required=True)
    parser.add_argument("--reject-false-locks", action="store_true",
                        help="Reject three adjacent fresh light-off detections within the body bearing continuity limit")
    parser.add_argument("--max-loss", type=float, required=True)
    parser.add_argument("--max-p95-deg", type=float, required=True)
    parser.add_argument("--max-error-deg", type=float, required=True)
    parser.add_argument("--max-unusable-windows", type=int,
                        help="Maximum consecutive missing, low-quality or stale light-on windows")
    args = parser.parse_args()
    if (args.min_frames < 2 or not 0 < args.max_age_ms <= 100 or
            not 0 < args.min_detection <= 1 or not 0 <= args.max_loss < 1 or
            not 0 <= args.max_false < 1 or not 0 < args.max_p95_deg <= args.max_error_deg <= 180 or
            (args.max_unusable_windows is not None and args.max_unusable_windows < 0)):
        parser.error("Invalid capture limits")
    try:
        report = evaluate(args)
    except (OSError, ValueError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
