"""Fit a candidate lateral odometry bound from synchronized video and wheel logs."""

import argparse
import csv
from hashlib import sha256
import json
from math import cos, hypot, isfinite, pi, remainder, sin
from pathlib import Path

from build_body_bench import DEFAULT_FIELD_M, read_field_profile, validate_odometry_profile
from calibrate_shell_motion import counter_delta
from check_odometry_trace import MEASUREMENTS, numbers, rows
from read_navigation_trace import elapsed, read_trace


CONDITIONS = ("forward", "reverse", "left", "right", "pivot", "seam")
FIXED_SCALE_CONDITIONS = (*CONDITIONS, "beacon")
FIELDS = ("split", "condition", "trace", "video_csv")
WHEELS = ("left", "right")


def measure(config, trace, video, count_margin, max_segment_ms, fixed_scale=False):
    samples = {rec["index"]: rec for rec in trace}
    if len(video) < 3:
        raise ValueError("Each video track needs at least three synchronized observations")
    points = []
    for (session, index), row in video:
        if index not in samples or samples[index]["session"] != session:
            raise ValueError("Video session or sample index does not match the frozen trace")
        x, y, heading, pos_error, angle_error = numbers(row, *MEASUREMENTS[2:])
        if pos_error < 0 or not 0 <= angle_error <= pi:
            raise ValueError("Invalid position or heading uncertainty")
        points.append((index, x, y, heading, pos_error, angle_error))
    scales = [config[f"{side}_meters_per_count"] for side in WHEELS]
    polarities = [config[f"{side}_encoder_polarity"] for side in WHEELS]
    metres_per_count = sum(scales) / (2 * config["forward_scale"])
    upper = 0.0
    moving = 0
    segments = []
    for a, b in zip(points, points[1:]):
        first, last = a[0], b[0]
        duration = elapsed(samples[last]["time_ms"], samples[first]["time_ms"])
        if last <= first or not 0 < duration <= max_segment_ms:
            raise ValueError("Video indices must increase within the declared measurement interval")
        if duration != (last - first) * 5 or not all(
                samples[i]["encoder_valid"] and samples[i]["odometry"] == 1 for i in range(first, last + 1)):
            raise ValueError("Every segment needs consecutive valid wheel and odometry samples")

        # Sum absolute wheel travel over each tick, including in-place rotation.
        # The endpoint count margin is deducted once per wheel per direction run.
        wheel_travel = 0.0
        for side, scale in zip(WHEELS, scales, strict=True):
            field = f"{side}_count"
            net = 0
            distance = 0
            for i in range(first, last):
                delta = counter_delta(samples[i][field], samples[i + 1][field])
                if net * delta < 0:
                    distance += max(0, abs(net) - count_margin)
                    net = 0
                net += delta
            wheel_travel += (distance + max(0, abs(net) - count_margin)) * scale
        wheel_travel /= 2 * config["forward_scale"]

        dx, dy = b[1] - a[1], b[2] - a[2]
        yaw_delta = remainder(b[3] - a[3], 2 * pi)
        middle = a[3] + yaw_delta / 2
        _, first_yaw_error = numbers(samples[first], "heading_rad", "heading_error_rad")
        trace_heading = samples[first]["heading_rad"]
        if fixed_scale:
            predicted = 0j
            uncertainty = a[4] + b[4]
            directions = []
            relative_yaw = 0.0
            for i in range(first, last):
                before, after = samples[i], samples[i + 1]
                yaw0, err0 = numbers(before, "heading_rad", "heading_error_rad")
                yaw1, err1 = numbers(after, "heading_rad", "heading_error_rad")
                if min(err0, err1) < 0:
                    raise ValueError("Negative heading error in the trace")
                half_turn = remainder(yaw1 - yaw0, 2 * pi) / 2
                angle = a[3] + remainder(yaw0 - trace_heading, 2 * pi) + half_turn
                arc = sin(half_turn) / half_turn if half_turn else 1.0
                direction = arc * complex(cos(angle), sin(angle))
                distance = sum(counter_delta(before[f"{side}_count"], after[f"{side}_count"]) * scale * polarity
                               for side, scale, polarity in zip(WHEELS, scales, polarities, strict=True))
                distance /= 2 * config["forward_scale"]
                next_yaw = relative_yaw + 2 * half_turn
                interval_s = elapsed(after["time_ms"], samples[first]["time_ms"]) / 1000
                local_heading_error = (a[5] + config["gyro_rate_error_rad_s"] * interval_s +
                                       config["gyro_scale_error"] * max(abs(relative_yaw), abs(next_yaw)))
                predicted += distance * direction
                uncertainty += abs(distance) * min(2.0, local_heading_error)
                directions.append(direction)
                relative_yaw = next_yaw
            # Bound accumulated count uncertainty by the endpoint interval
            # plus the variation of unit travel directions (summation by parts).
            variation = sum(abs(right - left) for left, right in zip(directions, directions[1:]))
            uncertainty += metres_per_count * count_margin * (1.0 + variation)
            drift = config["residual_drift_mps"] * duration / 1000
            if wheel_travel <= 0 and abs(complex(dx, dy) - predicted) + uncertainty > drift:
                raise ValueError("Unresolved wheel motion exceeds the time-drift allowance")
            segments.append((predicted, complex(dx, dy), uncertainty, wheel_travel, middle))
            moving += int(wheel_travel > 0)
            continue
        span = abs(yaw_delta) / 2
        for i in range(first, last + 1):
            yaw, yaw_error = numbers(samples[i], "heading_rad", "heading_error_rad")
            if yaw_error < 0:
                raise ValueError("Negative heading error in the trace")
            span = max(span, abs(remainder(yaw - trace_heading - yaw_delta / 2, 2 * pi)) + yaw_error + first_yaw_error)
        heading_spread = span + max(a[5], b[5])
        lateral = abs(-sin(middle) * dx + cos(middle) * dy)
        lateral += a[4] + b[4] + min(2.0, heading_spread) * hypot(dx, dy)
        drift = config["residual_drift_mps"] * duration / 1000
        if wheel_travel <= 0:
            if lateral > drift:
                raise ValueError("Unresolved wheel motion exceeds the time-drift allowance")
            continue
        moving += 1
        upper = max(upper, lateral / wheel_travel)
    if not moving:
        raise ValueError("No segment has measurable wheel travel")
    return (segments if fixed_scale else upper), moving


def read_captures(path, config, count_margin, max_segment_ms, fixed_scale=False):
    used_traces = set()
    used_videos = set()
    results = []
    conditions = FIXED_SCALE_CONDITIONS if fixed_scale else CONDITIONS
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError(f"Capture manifest requires {', '.join(FIELDS)}")
        for row in reader:
            try:
                split, condition, dump, video = (row[key] for key in FIELDS)
                if split not in ("fit", "check") or condition not in conditions or not dump or not video or None in row:
                    raise ValueError("Use fit/check, a supported condition, and both capture paths")
                raw = (path.parent / dump).read_bytes()
                video_path = path.parent / video
                trace_digest, video_digest = sha256(raw).digest(), sha256(video_path.read_bytes()).digest()
                if trace_digest in used_traces or video_digest in used_videos:
                    raise ValueError("Each condition and split needs independent trace and video records")
                used_traces.add(trace_digest)
                used_videos.add(video_digest)
                bound, count = measure(config, read_trace(raw), list(rows(video_path, MEASUREMENTS)),
                                       count_margin, max_segment_ms, fixed_scale)
                result_key = "segments" if fixed_scale else "lateral_error_per_m"
                results.append({"split": split, "condition": condition, "trace": dump,
                                result_key: bound, "moving_segments": count})
            except (OSError, TypeError, ValueError) as error:
                raise ValueError(f"Manifest row {reader.line_num}: {error}") from error
    missing = {(split, condition) for split in ("fit", "check") for condition in conditions} - {
        (rec["split"], rec["condition"]) for rec in results}
    if missing:
        raise ValueError(f"Missing split/condition coverage: {sorted(missing)}")
    return results


def fixed_wheel_bounds(captures):
    fit_coefficients = []
    for rec in captures:
        if rec["split"] != "fit" or rec["condition"] not in ("forward", "reverse"):
            continue
        expected = sum(segment[0] for segment in rec["segments"])
        measured = sum(segment[1] for segment in rec["segments"])
        margin = sum(segment[2] for segment in rec["segments"])
        if abs(expected) <= margin:
            raise ValueError(f"{rec['trace']}: straight travel is unresolved")
        value = ((measured - expected) / expected).real
        fit_coefficients.append((value, margin / abs(expected)))
    low = min(center - margin for center, margin in fit_coefficients)
    high = max(center + margin for center, margin in fit_coefficients)
    coefficient = (low + high) / 2
    correction = 1 + coefficient
    if not isfinite(correction) or 1 + low <= 0 or correction <= 0:
        raise ValueError("Straight captures do not establish a positive wheel-to-ground travel ratio")
    scale = max(1e-6, 1.25 * max(coefficient - low, high - coefficient) / correction)

    results = []
    for rec in captures:
        radial = lateral = 0.0
        for expected, measured, margin, wheel_travel, heading in rec["segments"]:
            if not wheel_travel:
                continue
            residual = measured - correction * expected
            margin *= max(1.0, correction)
            corrected_travel = wheel_travel * correction
            radial = max(radial, (abs(residual) + margin) / corrected_travel)
            # Curved or pivoting segments do not bound instantaneous lateral
            # slip by the endpoint projection alone. Use the radial result
            # for the exported model and report the lateral component separately.
            lateral = max(lateral, (abs((residual * complex(cos(heading), -sin(heading))).imag) + margin) / corrected_travel)
        results.append({**{key: val for key, val in rec.items() if key != "segments"},
                        "residual_error_per_m": radial, "observed_lateral_per_m": lateral})
    residual = max(1e-6, 1.25 * max(row["residual_error_per_m"] for row in results if row["split"] == "fit"))
    violations = [row["trace"] for row in results if row["split"] == "check" and row["residual_error_per_m"] > residual]
    return coefficient, scale, residual, violations, results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--base", required=True, type=Path)
    parser.add_argument("--field-profile", type=Path)
    parser.add_argument("--count-margin", type=int, default=1, help="Count uncertainty for each same-direction interval")
    parser.add_argument("--max-segment-ms", required=True, type=int, help="Maximum interval supported by the video and alignment")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--fixed-wheel-scale", action="store_true", help="Check shared scale and changing residual on independent traces")
    parser.add_argument("--scale-target", type=float)
    parser.add_argument("--residual-target", type=float)
    args = parser.parse_args()
    if args.count_margin < 1 or not 5 <= args.max_segment_ms <= 1000:
        parser.error("Use at least one count of uncertainty and a video interval from 5 to 1000 ms")
    if args.fixed_wheel_scale:
        if any(value is None or not 0 < value < 1 for value in (args.scale_target, args.residual_target)):
            parser.error("Fixed wheel scale requires both positive fractional targets below one")
    elif args.scale_target is not None or args.residual_target is not None:
        parser.error("Scale and residual targets require --fixed-wheel-scale")
    try:
        field, margin = read_field_profile(args.field_profile) if args.field_profile else (DEFAULT_FIELD_M, 0.0)
        config = json.loads(args.base.read_text(encoding="utf-8"))
        validate_odometry_profile(config, field, margin)
        if args.fixed_wheel_scale:
            if not config.get("constant_gyro_scale") or "constant_wheel_scale_error" in config:
                raise ValueError("Use the verified fixed-gyro profile before adding fixed wheel scale")
            captures = read_captures(args.manifest, config, args.count_margin, args.max_segment_ms, True)
            coefficient, scale, residual, violations, details = fixed_wheel_bounds(captures)
            passed = not violations and scale <= args.scale_target and residual <= args.residual_target
            corrected_forward_scale = config["forward_scale"] / (1 + coefficient)
            if passed and args.output:
                config["forward_scale"] = corrected_forward_scale
                config["constant_wheel_scale_error"] = scale
                config["distance_error_per_m"] = residual
                config.pop("lateral_error_per_m", None)
                validate_odometry_profile(config, field, margin)
                with args.output.open("x", encoding="utf-8") as stream:
                    json.dump(config, stream, indent=2, allow_nan=False)
                    stream.write("\n")
            print(json.dumps({"pass": passed, "coefficient": coefficient, "forward_scale": corrected_forward_scale,
                              "constant_wheel_scale_error": scale,
                              "residual_error_per_m": residual, "holdout_violations": violations,
                              "captures": details}, indent=2, allow_nan=False))
            return int(not passed)
        captures = read_captures(args.manifest, config, args.count_margin, args.max_segment_ms)
        bound = max(1e-6, 1.25 * max(rec["lateral_error_per_m"] for rec in captures if rec["split"] == "fit"))
        violations = [rec["trace"] for rec in captures
                      if rec["split"] == "check" and rec["lateral_error_per_m"] > bound]
        passed = isfinite(bound) and bound < config["distance_error_per_m"] and not violations
        if passed and args.output:
            config["lateral_error_per_m"] = bound
            validate_odometry_profile(config, field, margin)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(config, stream, indent=2, allow_nan=False)
                stream.write("\n")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({"pass": passed, "candidate_lateral_error_per_m": bound,
                      "radial_error_per_m": config["distance_error_per_m"], "holdout_violations": violations,
                      "captures": captures}, indent=2, allow_nan=False))
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
