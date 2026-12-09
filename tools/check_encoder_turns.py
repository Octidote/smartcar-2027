"""Check manual wheel-turn captures before applying motor power."""

import argparse
import csv
import json
from pathlib import Path

from build_body_bench import wheel_profile_definitions
from read_wheel_loop_bench import counter_delta


FIELDS = (
    "side", "direction", "turns", "left_start", "left_end", "right_start", "right_end",
    "invalid_start", "invalid_end", "count_margin", "source",
)
SIDES = ("left", "right")
DIRECTIONS = {"forward": 1, "reverse": -1}


def read(path):
    groups = {(side, direction): [] for side in SIDES for direction in DIRECTIONS}
    seen = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != FIELDS:
            raise ValueError(f"Expected CSV fields {','.join(FIELDS)}")
        for row in rows:
            try:
                side, direction = row["side"], row["direction"]
                source = (row["source"] or "").strip()
                if (side, direction) not in groups or not source or source in seen or None in row:
                    raise ValueError("invalid side or direction, extra column or reused capture")
                turns, margin = int(row["turns"]), int(row["count_margin"])
                if not 1 <= turns <= 100 or not 1 <= margin <= 100:
                    raise ValueError("use 1–100 whole turns and a count-error bound of 1–100")
                delta = {name: counter_delta(int(row[f"{name}_start"]), int(row[f"{name}_end"])) for name in SIDES}
                invalid = counter_delta(int(row["invalid_start"]), int(row["invalid_end"]))
                other = next(name for name in SIDES if name != side)
                groups[side, direction].append((turns, margin, delta[side], delta[other], invalid, source))
                seen.add(source)
            except (TypeError, ValueError) as error:
                raise ValueError(f"Row {rows.line_num}: {error}") from error
    return groups


def assess(groups, circumference, circumference_error, expected_counts=None):
    result = {}
    for side, length, length_error in zip(SIDES, circumference, circumference_error, strict=True):
        issues, captures, intervals, signs = [], [], [], set()
        for direction, multiplier in DIRECTIONS.items():
            if len(groups[side, direction]) < 2:
                issues.append(f"Need two independent {direction} trials")
            for turns, margin, delta, other_delta, invalid, source in groups[side, direction]:
                captures.append({"source": source, "direction": direction, "turns": turns,
                                 "count_delta": delta, "other_count_delta": other_delta, "invalid_delta": invalid})
                if abs(delta) <= margin:
                    issues.append(f"{source}: too few edges to resolve motion")
                else:
                    signs.add(multiplier if delta > 0 else -multiplier)
                    intervals.append(((abs(delta) - margin) / turns, (abs(delta) + margin) / turns))
                if other_delta:
                    issues.append(f"{source}: the stationary channel counted edges")
                if invalid:
                    issues.append(f"{source}: phase error or reset of the invalid-sample counter")
        if len(signs) != 1:
            issues.append("Forward and reverse captures must imply the same encoder polarity")
        output = {"captures": captures, "issues": issues}
        if intervals:
            low = max(lower for lower, _ in intervals)
            high = min(upper for _, upper in intervals)
            if low > high:
                issues.append("Counts per wheel turn disagree across trials and their stated count uncertainty")
            else:
                output["counts_per_wheel_turn_range"] = [low, high]
                if expected_counts is not None:
                    expected_low, expected_high = expected_counts
                    if high < expected_low or low > expected_high:
                        issues.append("Counts per wheel turn are outside the expected gearbox, belt and decoder range")
                    elif low < expected_low or high > expected_high:
                        issues.append("Measured interval straddles the expected count range; use more complete turns")
                meters_low = (length - length_error) / (1000 * high)
                meters_high = (length + length_error) / (1000 * low)
                if not 1e-7 <= meters_low <= meters_high <= 0.002:
                    issues.append("Wheel scale is outside the supported firmware range")
                if not issues:
                    output.update({"meters_per_count_range": [meters_low, meters_high],
                                   "meters_per_count": length / (500 * (low + high)),
                                   "encoder_polarity": next(iter(signs))})
        result[side] = output
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--circumference-mm", type=float, nargs=2, required=True, metavar=("LEFT", "RIGHT"))
    parser.add_argument("--circumference-error-mm", type=float, nargs=2, required=True, metavar=("LEFT", "RIGHT"))
    parser.add_argument("--expected-counts-per-turn", type=float, nargs=2, metavar=("LOW", "HIGH"),
                        help="Optional common design range for raw decoded counts per drive-wheel revolution")
    parser.add_argument("--base", type=Path, help="Existing wheel-loop JSON with direction pin and controller settings")
    parser.add_argument("--output", type=Path, help="Write a new wheel-loop JSON using the measured encoder scales and polarities")
    args = parser.parse_args()
    if any(not 0 < error < length <= 1000
           for length, error in zip(args.circumference_mm, args.circumference_error_mm, strict=True)):
        parser.error("Provide positive measured circumferences and smaller positive uncertainties in millimetres")
    if args.expected_counts_per_turn is not None:
        low, high = args.expected_counts_per_turn
        if not 0 < low < high < float("inf"):
            parser.error("Provide finite ordered positive expected count limits")
    if (args.base is None) != (args.output is None):
        parser.error("Use --base and --output together")
    try:
        results = assess(read(args.csv), args.circumference_mm, args.circumference_error_mm,
                         args.expected_counts_per_turn)
        passed = all(not wheel["issues"] for wheel in results.values())
        if passed and args.output is not None:
            profile = json.loads(args.base.read_text(encoding="utf-8-sig"))
            wheel_profile_definitions(profile)
            for side in SIDES:
                for key in ("meters_per_count", "encoder_polarity"):
                    profile[side][key] = results[side][key]
            wheel_profile_definitions(profile)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(profile, stream, indent=2, allow_nan=False)
                stream.write("\n")
    except (OSError, csv.Error, ValueError) as error:
        parser.error(str(error))
    report = {"passed": passed, **results}
    if args.expected_counts_per_turn is not None:
        report["expected_counts_per_wheel_turn_range"] = args.expected_counts_per_turn
    print(json.dumps(report, indent=2))
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
