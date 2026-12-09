"""Fit and independently check the two wheel-to-sphere motion scales."""

import argparse
import csv
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
from statistics import median

from build_body_bench import DEFAULT_FIELD_M, WHEEL_STEP_SIGNS, odometry_definitions, read_field_profile, validate_odometry_profile
from read_navigation_trace import read_trace
from read_wheel_loop_bench import counter_delta, decode as decode_wheel_trace


FIELDS = (
    "trial", "split", "motion", "speed_band", "left_start", "left_end", "right_start",
    "right_end", "reference", "reference_margin", "count_margin", "source",
)
TRACE_FIELDS = (*FIELDS[:4], "trace", "start_index", "end_index", *FIELDS[8:])
MOTIONS = {
    "forward": ("forward_scale", 1),
    "reverse": ("forward_scale", -1),
    "left": ("yaw_arm_m", 1),
    "right": ("yaw_arm_m", -1),
}


def trace_counts(path, row, traces, splits):
    source = (path.parent / row["trace"]).resolve()
    if source not in traces:
        raw = source.read_bytes()
        if raw.startswith(b"WHL1"):
            wheel_rows, end_ms, guard, wheel_fault = decode_wheel_trace(raw)
            if not end_ms or guard or wheel_fault:
                raise ValueError("Wheel fixture trace must show a normal completed trial")
            samples = {index: {"left_count": sample[1], "right_count": sample[2], "encoder_valid": True,
                               "refs": sample[5:7], "time_ms": sample[0]} for index, sample in enumerate(wheel_rows, 1)}
        else:
            samples = {sample["index"]: sample for sample in read_trace(raw)}
        traces[source] = (sha256(raw).digest(), samples)
    digest, samples = traces[source]
    if splits.setdefault(digest, row["split"]) != row["split"]:
        raise ValueError("Use independent trace captures for fitting and checking")
    first, last = int(row["start_index"]), int(row["end_index"])
    if first >= last or first not in samples or last not in samples:
        raise ValueError("Trace indices must select an increasing interval inside the frozen capture")
    if any(not samples[index]["encoder_valid"] for index in range(first, last + 1)):
        raise ValueError("Trace interval contains invalid encoder data")
    if "refs" in samples[first]:
        signs = WHEEL_STEP_SIGNS[row["motion"]]
        if any(not all(isfinite(ref) and ref * sign > 0 for ref, sign in zip(samples[index]["refs"], signs, strict=True))
               for index in range(first, last + 1)):
            raise ValueError("Wheel trace commands disagree with the recorded motion")
        if any((samples[index + 1]["time_ms"] - samples[index]["time_ms"]) & 0xffffffff != 5
               for index in range(first, last)):
            raise ValueError("Wheel trace interval must contain consecutive 5 ms samples")
    return [counter_delta(samples[first][key], samples[last][key]) for key in ("left_count", "right_count")]


def read_trials(path, config):
    scale = [config[f"{side}_meters_per_count"] for side in ("left", "right")]
    polarity = [config[f"{side}_encoder_polarity"] for side in ("left", "right")]
    trials = []
    ids = set()
    traces, splits = {}, {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        columns = tuple(reader.fieldnames or ())
        if columns not in (FIELDS, TRACE_FIELDS):
            raise ValueError("Use the documented motion calibration CSV header")
        for row in reader:
            try:
                trial, split, motion, band = (row[key] for key in FIELDS[:4])
                if (not trial or trial in ids or split not in ("fit", "check") or
                        band not in ("low", "high") or not (row["source"] or "").strip() or None in row):
                    raise ValueError("missing or duplicate trial, invalid test group, or missing source")
                key, direction = MOTIONS[motion]
                if columns == TRACE_FIELDS:
                    counts = trace_counts(path, row, traces, splits)
                else:
                    counts = [counter_delta(int(row[f"{side}_start"]), int(row[f"{side}_end"]))
                              for side in ("left", "right")]
                reference, uncertainty = (float(row[k]) for k in ("reference", "reference_margin"))
                count_margin = int(row["count_margin"])
                if (not isfinite(reference) or not isfinite(uncertainty) or count_margin < 1 or
                        uncertainty <= 0 or direction * reference <= uncertainty):
                    raise ValueError("reference sign must match motion, with positive measurement margins")
                left, right = [d * p * s for d, p, s in zip(counts, polarity, scale, strict=True)]
                observed = (right - left if key == "yaw_arm_m" else left + right) / 2
                wheel_margin = count_margin * sum(scale) / 2
                if direction * observed <= wheel_margin:
                    raise ValueError("encoder direction or signal margin disagrees with reference")
                trials.append((trial, split, motion, band, abs(observed), wheel_margin,
                               abs(reference), uncertainty))
                ids.add(trial)
            except (KeyError, OSError, TypeError, ValueError) as error:
                raise ValueError(f"Row {reader.line_num}: {error}") from error
    expected = {(split, motion, band) for split in ("fit", "check")
                for motion in MOTIONS for band in ("low", "high")}
    missing = expected - {(row[1], row[2], row[3]) for row in trials}
    if missing:
        raise ValueError(f"Missing trial groups: {sorted(missing)}")
    return trials


def prepare_trace_sheet(path):
    with path.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(TRACE_FIELDS)
        for split in ("fit", "check"):
            for motion in MOTIONS:
                for band in ("low", "high"):
                    writer.writerow((f"{split}-{motion}-{band}", split, motion, band, *([""] * 7)))


def evaluate(trials, forward_limit, yaw_limit):
    limits = {"forward_scale": forward_limit, "yaw_arm_m": yaw_limit}
    result = {}
    for key, limit in limits.items():
        subset = [row for row in trials if MOTIONS[row[2]][0] == key]
        nominal = median(wheel / reference for _, split, _, _, wheel, _, reference, _ in subset if split == "fit")
        checks = []
        for trial, split, motion, band, wheel, wheel_margin, ref, ref_margin in subset:
            if split != "check":
                continue
            low = (wheel - wheel_margin) / (nominal * (ref + ref_margin))
            high = (wheel + wheel_margin) / (nominal * (ref - ref_margin))
            upper_error = max(abs(low - 1), abs(high - 1))
            checks.append({"trial": trial, "motion": motion, "speed_band": band,
                           "relative_error_upper": upper_error,
                           "error_per_estimated_unit_upper": max(abs(1 / low - 1), abs(1 / high - 1)),
                           "passes": upper_error <= limit})
        result[key] = {"value": nominal, "limit": limit, "checks": checks}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path)
    parser.add_argument("--prepare-trace-sheet", action="store_true", help="Create a CSV for frozen binary traces")
    parser.add_argument("--base-profile", type=Path, help="Measured profile with current wheel scales")
    parser.add_argument("--field-profile", type=Path, help="Field profile paired with the odometry anchor")
    parser.add_argument("--forward-error", type=float, help="Allowed holdout relative translation error")
    parser.add_argument("--yaw-error", type=float, help="Allowed holdout relative turning error")
    parser.add_argument("--distance-error-target", type=float,
                        help="Compare independent straight tests with this error per estimated metre")
    parser.add_argument("--output", type=Path, help="Write an updated build profile if all holdouts pass")
    args = parser.parse_args()
    if args.prepare_trace_sheet:
        try:
            prepare_trace_sheet(args.trials)
        except OSError as error:
            parser.error(str(error))
        return 0
    if args.base_profile is None or args.forward_error is None or args.yaw_error is None:
        parser.error("Calibration requires --base-profile, --forward-error and --yaw-error")
    if not all(0 < value < 1 for value in (args.forward_error, args.yaw_error)):
        parser.error("Error limits must be fractions strictly between zero and one")
    if args.distance_error_target is not None and not 0 < args.distance_error_target < 1:
        parser.error("Distance error target must be a fraction strictly between zero and one")
    try:
        field_m, boundary_margin = read_field_profile(args.field_profile) if args.field_profile else (DEFAULT_FIELD_M, 0.0)
        odometry_definitions(args.base_profile, field_m, boundary_margin)
        profile = json.loads(args.base_profile.read_text(encoding="utf-8"))
        result = evaluate(read_trials(args.trials, profile), args.forward_error, args.yaw_error)
        passed = all(check["passes"] for fit in result.values() for check in fit["checks"])
        distance_error = 1.25 * max(row["error_per_estimated_unit_upper"] for row in result["forward_scale"]["checks"])
        distance_report = {"straight_only_candidate_per_m": distance_error}
        if args.distance_error_target is not None:
            distance_report.update(target_per_m=args.distance_error_target,
                                   meets_target=distance_error <= args.distance_error_target)
            passed = passed and distance_report["meets_target"]
        if passed and args.output:
            profile.update({key: fit["value"] for key, fit in result.items()})
            validate_odometry_profile(profile, field_m, boundary_margin)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(profile, stream, indent=2, allow_nan=False)
                stream.write("\n")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({"passed": passed, "fit": result, "distance_error": distance_report},
                     indent=2, allow_nan=False))
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
