"""Fit the wheel feedforward from steady single-wheel jogs and verify held-out runs."""

import argparse
import csv
import json
from math import fsum, isfinite
from pathlib import Path
from statistics import mean

from build_body_bench import wheel_profile_definitions


FIELDS = ("side", "split", "duty", "duty_margin", "encoder_hz", "encoder_hz_margin", "bus_v", "source")


def read_trials(path, config, min_bus, max_bus):
    groups = {(side, split): [] for side in ("left", "right") for split in ("fit", "check")}
    seen = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != FIELDS:
            raise ValueError(f"CSV must contain {', '.join(FIELDS)}")
        for row in rows:
            try:
                side, split, source = (row[key] for key in ("side", "split", "source"))
                reference = (source or "").strip().casefold()
                if (side, split) not in groups or not reference or reference in seen or None in row:
                    raise ValueError("Use left/right, fit/check and a unique capture reference")
                duty, duty_margin, hz, hz_margin, voltage = map(float, (row[key] for key in FIELDS[2:7]))
                if not all(map(isfinite, (duty, duty_margin, hz, hz_margin, voltage))):
                    raise ValueError("Measurements must be finite")
                if not (0 < duty - duty_margin <= duty + duty_margin <= config["max_effort"] and duty_margin > 0
                        and hz > hz_margin > 0 and min_bus <= voltage <= max_bus):
                    raise ValueError("Check duty/speed uncertainties, effort cap and voltage band")
                scale = 4 * config[side]["meters_per_count"]
                groups[side, split].append((hz * scale, duty, hz_margin * scale, duty_margin, source))
                seen.add(reference)
            except (ValueError, TypeError) as error:
                raise ValueError(f"Row {rows.line_num}: {error}") from error
    return groups


def fit_wheel(fit, check, target, limit, tolerance):
    if len({speed for speed, *_ in fit}) < 3 or len(check) < 2:
        raise ValueError("Each side needs at least three distinct fitting speeds and two independent checks")
    center_speed = mean(sample[0] for sample in fit)
    center_duty = mean(sample[1] for sample in fit)
    slope = fsum((speed - center_speed) * (duty - center_duty) for speed, duty, *_ in fit) / fsum(
        (speed - center_speed) ** 2 for speed, *_ in fit)
    idle = center_duty - slope * center_speed
    if idle < 0.0:
        idle = 0.0
        slope = fsum(speed * duty for speed, duty, *_ in fit) / fsum(speed ** 2 for speed, *_ in fit)

    # Both datasets must bracket the operating point even with speed error.
    speed_ranges = {label: [min(speed + margin for speed, _, margin, _, _ in samples),
                            max(speed - margin for speed, _, margin, _, _ in samples)]
                    for label, samples in (("fit", fit), ("check", check))}
    issues = []
    if not speed_ranges["fit"][0] <= target <= speed_ranges["fit"][1]:
        issues.append("Target is outside the measured fitting speed range")
    if not speed_ranges["check"][0] <= target <= speed_ranges["check"][1]:
        issues.append("Independent checks do not bracket the target speed including measurement error")
    if not 0.001 <= slope <= 10.0 or idle > limit - 0.01 or idle + slope * target + tolerance > limit:
        issues.append("The slope is unsupported or the target leaves insufficient effort headroom")
    checks = []
    for speed, duty, speed_margin, duty_margin, source in check:
        uncertainty = duty_margin + abs(slope) * speed_margin
        worst = abs(idle + slope * speed - duty) + uncertainty
        checks.append({"source": source, "speed_range_mps": [speed - speed_margin, speed + speed_margin],
                       "max_duty_error": worst, "pass": worst <= tolerance})
    return {"static_effort": idle, "speed_feedforward": slope, "checks": checks, "issues": issues,
            "target_mps": target, "bracketed_speed_ranges_mps": speed_ranges,
            "pass": not issues and all(row["pass"] for row in checks)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--base", type=Path, required=True, help="Wheel-loop profile with measured encoder and direction settings")
    parser.add_argument("--bus-v", type=float, nargs=2, required=True, metavar=("MIN", "MAX"))
    parser.add_argument("--duty-error", type=float, required=True, help="Allowed absolute duty error on holdouts")
    parser.add_argument("--output", type=Path, help="Write a fresh wheel-loop profile after independent checks pass")
    args = parser.parse_args()
    low, high = args.bus_v
    if not 0 < low <= high < float("inf") or not 0 < args.duty_error < 0.3:
        parser.error("Use a finite positive voltage band and a duty error between zero and 0.3")
    try:
        config = json.loads(args.base.read_text(encoding="utf-8"))
        wheel_profile_definitions(config)
        groups = read_trials(args.capture, config, low, high)
        results = {side: fit_wheel(groups[side, "fit"], groups[side, "check"], config["target_mps"],
                                   config["max_effort"], args.duty_error) for side in ("left", "right")}
        passed = all(row["pass"] for row in results.values())
        if passed and args.output:
            for side, result in results.items():
                config[side].update({key: result[key] for key in ("static_effort", "speed_feedforward")})
            wheel_profile_definitions(config)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(config, stream, indent=2, allow_nan=False)
                stream.write("\n")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({"pass": passed, "wheels": results}, indent=2, allow_nan=False))
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
