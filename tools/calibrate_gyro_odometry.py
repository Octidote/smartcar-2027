"""Estimate level-bench gyroscope bias and turn-error allowances from recorded trials."""

import argparse
import csv
import json
from math import hypot, isfinite
from pathlib import Path
from statistics import mean

from build_body_bench import DEFAULT_FIELD_M, read_field_profile, validate_odometry_profile


FIELDS = ("run", "kind", "condition", "duration_s", "integral_x_rad", "integral_y_rad",
          "integral_z_rad", "reference_rad", "margin_rad", "source")
KINDS = ("bias_fit", "stationary_check", "turn_check")
CONSTANT_SCALE_KINDS = (*KINDS, "scale_fit", "reversal_check")
SAFETY_FACTOR = 1.25


def load(path, constant_scale=False):
    trials = {kind: [] for kind in (CONSTANT_SCALE_KINDS if constant_scale else KINDS)}
    ids = set()
    sources = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError("CSV header differs from the gyro trial sheet")
        for row in reader:
            try:
                name, kind, condition, source = (row[field] for field in ("run", "kind", "condition", "source"))
                if None in row or not all(v and v.strip() for v in (name, condition, source)) or name in ids:
                    raise ValueError("missing source, condition or unique run ID")
                if constant_scale and source.strip() in sources:
                    raise ValueError("each run needs a separate capture reference")
                duration, x, y, z, ref, margin = (float(row[field]) for field in FIELDS[3:9])
                if not all(map(isfinite, (duration, x, y, z, ref, margin))) or duration <= 0 or margin <= 0:
                    raise ValueError("enter finite measurements with positive duration and uncertainty")
                if kind in ("turn_check", "scale_fit"):
                    if abs(ref) <= margin:
                        raise ValueError("reference turn angle must exceed its uncertainty")
                elif kind == "reversal_check":
                    if abs(ref) > margin:
                        raise ValueError("a reversal must return to its starting angle within measurement uncertainty")
                elif kind not in KINDS or ref != 0:
                    raise ValueError("unknown trial kind or non-zero stationary reference")
                elif duration < 1.0:
                    raise ValueError("stationary intervals must be at least one second")
                trials[kind].append((name, condition, duration, (x, y, z), ref, margin))
                ids.add(name)
                sources.add(source.strip())
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(f"Row {reader.line_num}: {error}") from error
    if any(len(group) < 2 for group in trials.values()):
        raise ValueError("Record at least two independent runs of each kind")
    checks = trials["stationary_check"]
    if len({condition for _, condition, *_ in checks}) < 2:
        raise ValueError("Use at least two stationary check conditions, such as cold and warm")
    if {ref > 0 for _, _, _, _, ref, _ in trials["turn_check"]} != {False, True}:
        raise ValueError("Verify turns in both directions")
    if constant_scale:
        for condition in ("cold", "warm"):
            if not any(row[1] == condition for row in trials["stationary_check"]):
                raise ValueError(f"Need a {condition} stationary check")
            for kind in ("scale_fit", "turn_check"):
                if {row[4] > 0 for row in trials[kind] if row[1] == condition} != {False, True}:
                    raise ValueError(f"Need both directions for {condition} {kind}")
            if not any(row[1] == condition for row in trials["reversal_check"]):
                raise ValueError(f"Need a {condition} reversal check")
    return trials


def estimate(trials):
    fit = trials["bias_fit"]
    bias = [mean(angles[i] / seconds for _, _, seconds, angles, _, _ in fit) for i in range(3)]
    if hypot(*bias) > 0.25:
        raise ValueError("Bias magnitude exceeds the supported RT1186 profile range")
    stationary = []
    for name, condition, seconds, angles, _, margin in trials["stationary_check"]:
        residual = hypot(*(a / seconds - b for a, b in zip(angles, bias, strict=True)))
        stationary.append({"run": name, "condition": condition, "rate_upper_rad_s": residual + margin / seconds})
    rate_bound = SAFETY_FACTOR * max(row["rate_upper_rad_s"] for row in stationary)
    turns = []
    for name, condition, seconds, angles, ref, margin in trials["turn_check"]:
        corrected = angles[2] - bias[2] * seconds
        if corrected * ref <= 0 or abs(corrected) <= margin:
            raise ValueError(f"Run {name}: check yaw axis, sign and reference resolution")
        # Normalize to the measured integrated turn, the quantity used by odometry.
        upper = (abs(corrected - ref) + margin) / abs(corrected)
        turns.append({"run": name, "condition": condition, "scale_error_upper": upper})
    return {
        "parameters": {**dict(zip((f"gyro_bias_{axis}_rad_s" for axis in "xyz"), bias, strict=True)),
                       "gyro_rate_error_rad_s": rate_bound,
                       "gyro_scale_error": SAFETY_FACTOR * max(row["scale_error_upper"] for row in turns)},
        "stationary_checks": stationary,
        "turn_checks": turns,
    }


def fixed_scale(trials, parameters):
    bias = parameters["gyro_bias_z_rad_s"]
    rate_bound = max(1e-6, parameters["gyro_rate_error_rad_s"])
    # Fit the fractional error against the measured, bias-corrected angle,
    # reserving the full angle-reference margin before intersecting intervals.
    lower, upper = -1.0, 1.0
    fit = []
    for name, _, seconds, angles, reference, margin in trials["scale_fit"]:
        measured = angles[2] - bias * seconds
        if measured * reference <= 0 or abs(measured) <= margin:
            raise ValueError(f"Run {name}: check yaw axis, sign and reference resolution")
        center = (measured - reference) / measured
        tolerance = (rate_bound * seconds - margin) / abs(measured)
        interval = [center - tolerance, center + tolerance]
        lower, upper = max(lower, interval[0]), min(upper, interval[1])
        fit.append({"run": name, "coefficient_interval": interval})

    if lower > upper:
        return {"passed": False, "fit": fit, "reason": "No common scale fits the runs at the stationary rate bound"}
    coefficient = (lower + upper) / 2
    scale_bound = max(1e-6, SAFETY_FACTOR * max(abs(lower), abs(upper)))
    checks = []
    for kind in ("turn_check", "reversal_check"):
        for name, condition, seconds, angles, reference, margin in trials[kind]:
            measured = angles[2] - bias * seconds
            residual_upper = (abs(measured * (1 - coefficient) - reference) + margin) / seconds
            checks.append({"run": name, "kind": kind, "condition": condition,
                           "rate_upper_rad_s": residual_upper, "passed": residual_upper <= rate_bound})
    passed = all(row["passed"] for row in checks)
    return {"passed": passed, "coefficient": coefficient, "fit_interval": [lower, upper], "fit": fit,
            "independent_checks": checks,
            "parameters": {**parameters, "constant_gyro_scale": True,
                           "gyro_rate_error_rad_s": rate_bound, "gyro_scale_error": scale_bound} if passed else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--rate-target-rad-s", type=float, help="Upper target for residual angular rate")
    parser.add_argument("--scale-target", type=float, help="Upper target for a fractional turn-scale error")
    parser.add_argument("--constant-scale", action="store_true", help="Fit one gyro scale and check independent turns")
    parser.add_argument("--base", type=Path, help="Calibrated odometry profile to merge with the verified gyro values")
    parser.add_argument("--field-profile", type=Path, help="Surveyed field used to validate the merged profile")
    parser.add_argument("--output", type=Path, help="Write a new odometry profile after verification")
    args = parser.parse_args()
    targets = {key: value for key, value in (
        ("gyro_rate_error_rad_s", args.rate_target_rad_s), ("gyro_scale_error", args.scale_target),
    ) if value is not None}
    if any(not isfinite(value) or value <= 0 for value in targets.values()):
        parser.error("Measurement targets must be positive finite numbers")
    if (args.base is None) != (args.output is None) or (args.field_profile and not args.output):
        parser.error("Use --base and --output together, with an optional --field-profile")
    if args.output and not args.constant_scale:
        parser.error("Writing a fixed-scale profile requires --constant-scale")
    try:
        trials = load(args.capture, args.constant_scale)
        report = estimate(trials)
        parameters = report["parameters"]
        if args.constant_scale:
            report["constant_scale"] = fixed_scale(trials, parameters)
            parameters = report["constant_scale"].get("parameters")
        if targets and parameters is not None:
            report["targets"] = {key: {"maximum": value, "met": parameters[key] <= value}
                                 for key, value in targets.items()}
        passed = parameters is not None and all(item["met"] for item in report.get("targets", {}).values())
        if passed and args.output:
            base = json.loads(args.base.read_text(encoding="utf-8"))
            dimensions, margin = read_field_profile(args.field_profile) if args.field_profile else (DEFAULT_FIELD_M, 0)
            validate_odometry_profile(base, dimensions, margin)
            merged = {**base, **parameters}
            validate_odometry_profile(merged, dimensions, margin)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(merged, stream, indent=2, allow_nan=False)
                stream.write("\n")
    except (OSError, ValueError, OverflowError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
