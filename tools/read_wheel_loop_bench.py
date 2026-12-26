"""Decode a WHL1 RAM dump from the FRDM powered fixture into a CSV."""

import argparse
import csv
import json
from math import isfinite
from pathlib import Path
from statistics import median
import struct

from build_body_bench import WHEEL_STEP_SIGNS, wheel_profile_definitions

HEADER = struct.Struct("<4s4I")
SAMPLE = struct.Struct("<III6f")
COLUMNS = ("t_ms", "left_count", "right_count", "left_mps", "right_mps", "left_ref_mps",
           "right_ref_mps", "left_effort", "right_effort")
FAULTS = ("none", "config", "encoder sample", "reverse timeout", "left stall", "right stall",
          "output", "left wrong direction", "right wrong direction")
WHEEL_LOOP_FAULT_GUARD = 1 << 9  # BENCH_WHEEL_LOOP_FAULT in rt1186_bench.c
STALL_FAULT = {"left": 4, "right": 5}  # WheelFault in wheel_drive.h
TIME_MASK = (1 << 32) - 1
COUNT_WINDOW_MS = 250
SAMPLE_MS = 5
STALL_TARGET_MPS = 0.055  # Above this, firmware can also use the high-effort stall detector.
STALL_PROGRESS_COUNTS = 8


def decode(data):
    if len(data) < HEADER.size:
        raise ValueError("Wheel trace header is truncated")
    magic, count, end_ms, guard, wheel_fault = HEADER.unpack_from(data)
    end_offset = HEADER.size + count * SAMPLE.size
    if magic != b"WHL1" or end_offset > len(data):
        raise ValueError("Wheel trace signature or sample count is invalid")
    rows = list(SAMPLE.iter_unpack(memoryview(data)[HEADER.size:end_offset]))
    return rows, end_ms, guard, wheel_fault


def counter_delta(start, end):
    if not 0 <= start <= TIME_MASK or not 0 <= end <= TIME_MASK:
        raise ValueError("encoder endpoints must be unsigned 32-bit counters")
    delta = (end - start) & TIME_MASK
    if delta == 0x80000000:
        raise ValueError("ambiguous encoder delta")
    return delta if delta < 0x80000000 else delta - (TIME_MASK + 1)


def sample_times(rows):
    if len(rows) < 2:
        raise ValueError("Wheel log needs at least two recorded samples")
    start = rows[0][0]
    times = [(row[0] - start) & TIME_MASK for row in rows]
    if any(b - a != SAMPLE_MS for a, b in zip(times, times[1:])):
        raise ValueError("Wheel log needs consecutive 5 ms samples")
    if any(not isfinite(value) for row in rows for value in row[3:]):
        raise ValueError("Wheel log contains non-finite feedback or requests")
    return times


def assess_step(rows, end_ms, guard, wheel_fault, target, motion="forward", calibration=None):
    times = sample_times(rows)

    issues = []
    end_gap = (end_ms - rows[-1][0]) & TIME_MASK
    # Sampling starts on the first 5 ms control tick after PWM starts and
    # the stop handler runs before a sample on the terminal tick.
    if not 1990 <= times[-1] <= 1995 or not 1 <= end_gap <= 5:
        issues.append("No complete 2 s step")
    if guard or wheel_fault:
        issues.append("Trial ended with a guard or wheel fault")
    steady = [row for t, row in zip(times, rows) if t > times[-1] - 400]
    tolerance = 0.1 * target
    # Account for binary32 quantization in the stored control samples.
    roundoff = 1e-7
    onset_threshold = min(0.02, target - tolerance)
    signs = WHEEL_STEP_SIGNS[motion]
    if any(abs(row[column] * sign - target) > 0.0001
           for row in steady for column, sign in zip((5, 6), signs, strict=True)):
        issues.append("Logged references do not hold the supplied target over the final 400 ms")

    report = {"target_mps": target, "motion": motion, "duration_ms": times[-1], "guard": guard,
              "onset_threshold_mps": onset_threshold,
              "wheel_fault": wheel_fault, "wheels": {}, "issues": issues}
    for side, column, sign in zip(("left", "right"), (3, 4), signs, strict=True):
        speeds = [row[column] * sign for row in rows]
        onset = next((times[i] for i in range(len(speeds) - 2)
                      if min(speeds[i:i + 3]) >= onset_threshold - roundoff), None)
        errors = [row[column] * sign - target for row in steady]
        median_error = median(errors)
        in_band = sum(abs(error) <= tolerance + roundoff for error in errors) / len(errors)
        report["wheels"][side] = {
            "onset_ms_from_first_sample": onset,
            "peak_mps": max(speeds), "min_mps": min(speeds),
            "steady_median_error_mps": median_error,
            "steady_in_band_fraction": in_band,
            "max_abs_effort": max(abs(row[column + 4]) for row in rows),
        }
        if calibration is not None:
            report["wheels"][side]["count_windows"] = assess_count_windows(
                rows, times, side, column, sign, target, calibration[side], issues)
            continue
        if onset is None or min(speeds) < -0.02 - roundoff:
            issues.append(f"{side}: no motion in the commanded direction or opposed feedback beyond 0.02 m/s")
        if max(speeds) > 1.2 * target + roundoff or in_band < 0.95:
            issues.append(f"{side}: overshoot exceeds 20% or fewer than 95% of steady samples are within ±10%")
    report["steady_median_right_minus_left_mps"] = median([row[4] - row[3] for row in steady])
    report["steady_median_right_minus_left_along_target_mps"] = median(
        [row[4] * signs[1] - row[3] * signs[0] for row in steady])
    return report


def calibrated_counts(rows, side, column, calibration):
    scale = calibration["meters_per_count"]
    polarity = calibration["encoder_polarity"]
    counts = [0]
    for before, after in zip(rows, rows[1:]):
        delta = polarity * counter_delta(before[column - 2], after[column - 2])
        counts.append(counts[-1] + delta)
        # The firmware's 15 ms filter gives new count speed a weight of 1/4 at 5 ms.
        predicted = 0.75 * before[column] + 0.25 * delta * scale / (SAMPLE_MS / 1000)
        if abs(after[column] - predicted) > 1e-6:
            raise ValueError(f"{side}: raw counts, wheel profile and logged filtered speed disagree")
    return counts


def assess_count_windows(rows, times, side, column, sign, target, calibration, issues):
    scale = calibration["meters_per_count"]
    counts = calibrated_counts(rows, side, column, calibration)
    width = COUNT_WINDOW_MS // SAMPLE_MS
    if len(rows) <= width or times[-1] < 400:
        raise ValueError("Capture too short for encoder count windows")
    count_to_speed = scale / (COUNT_WINDOW_MS / 1000)
    estimates = [sign * (counts[i] - counts[i - width]) * count_to_speed
                 for i in range(width, len(rows))]
    low = [speed - count_to_speed for speed in estimates]
    high = [speed + count_to_speed for speed in estimates]
    roundoff = 1e-9
    steady = [(lo, hi) for time, lo, hi in zip(times[width:], low, high, strict=True)
              if time > times[-1] - 400]
    lower_band, upper_band = 0.9 * target, 1.1 * target
    proven = sum(lo >= lower_band - roundoff and hi <= upper_band + roundoff for lo, hi in steady) / len(steady)
    possible = sum(lo <= upper_band + roundoff and hi >= lower_band - roundoff for lo, hi in steady) / len(steady)

    if max(low) > 1.2 * target + roundoff or min(high) < -0.02 - roundoff or possible < 0.95:
        status = "outside_limits"
        issues.append(f"{side}: encoder windows show overspeed, reverse motion or excessive steady error")
    elif (max(high) > 1.2 * target + roundoff or min(low) < -0.02 - roundoff or proven < 0.95):
        status = "inconclusive"
        issues.append(f"{side}: encoder resolution does not prove the windowed speed limits")
    else:
        status = "within_limits"

    return {"status": status, "window_ms": COUNT_WINDOW_MS, "quantization_margin_mps": count_to_speed,
            "minimum_mps_bounds": [min(low), min(high)], "peak_mps_bounds": [max(low), max(high)],
            "steady_in_band_fraction_bounds": [proven, possible]}


def assess_stall(rows, end_ms, guard, wheel_fault, side, motion="forward", calibration=None):
    times = sample_times(rows)
    issues = []
    if guard != WHEEL_LOOP_FAULT_GUARD or wheel_fault != STALL_FAULT[side]:
        issues.append(f"Expected only a wheel-loop trip with the {side} stall fault")
    if end_ms != rows[-1][0] or times[-1] >= 2000:
        issues.append("Stall must end the run on the recorded cutoff sample")
    if any(rows[-1][index] != 0.0 for index in (5, 6, 7, 8)):
        issues.append("Both wheel references and effort commands must be zero at cutoff")

    wheel = 0 if side == "left" else 1
    sign = WHEEL_STEP_SIGNS[motion][wheel]
    if calibration is not None:
        evidence = assess_stall_progress(rows, times, side, wheel, sign, calibration, issues)
        return {"side": side, "motion": motion, "guard": guard, "wheel_fault": wheel_fault,
                **evidence, "issues": issues}
    count_column = 1 + wheel
    # Look only at the final uninterrupted flat section with effort on the tested wheel.
    first_flat = len(rows) - 1
    for index in range(len(rows) - 2, -1, -1):
        row = rows[index]
        if row[count_column] != rows[-1][count_column] or sign * row[7 + wheel] <= 0.0:
            break
        first_flat = index
    flat_ms = times[-1] - times[first_flat]
    if flat_ms < 250:
        issues.append("Need 250 ms of unchanged counts with effort before cutoff")
    if all(row[count_column] == rows[-1][count_column] for row in rows[:first_flat]):
        issues.append("Need earlier movement on the tested wheel in the same run")
    return {"side": side, "motion": motion, "guard": guard, "wheel_fault": wheel_fault,
            "flat_counts_with_effort_ms": flat_ms, "issues": issues}


def assess_stall_progress(rows, times, side, wheel, sign, calibration, issues):
    counts = [sign * count for count in calibrated_counts(rows, side, 3 + wheel, calibration[side])]
    effort_column, target_column = 7 + wheel, 5 + wheel
    # The cutoff row stores zero effort. Use the preceding command for the
    # last interval, and require a continuous driven section back from it.
    start = 0
    for index, row in enumerate(rows[:-1]):
        if sign * row[effort_column] <= 0.0:
            start = index + 1
    peak = counts[start]
    last_progress = start
    for index in range(start + 1, len(rows)):
        if counts[index] > peak:
            peak = counts[index]
            last_progress = index
    quiet_ms = times[-1] - times[last_progress]
    reference_travel_m = sum(sign * row[target_column] for row in rows[last_progress:-1]) * (SAMPLE_MS / 1000)
    requested_counts = reference_travel_m / calibration[side]["meters_per_count"]
    if last_progress == start:
        issues.append("Need earlier motion in the commanded direction during the driven section")
    if quiet_ms < 250:
        issues.append("Need at least 250 ms without reaching a new count position while driving")
    if any(sign * row[target_column] <= 0.0 for row in rows[start:-1]):
        issues.append("Logged target did not remain in the commanded direction during the driven section")
    if any(abs(row[target_column]) > calibration["target_mps"] + 1e-7 or
           abs(row[effort_column]) > calibration["max_effort"] + 1e-7 for row in rows):
        issues.append("Logged targets or effort exceed the supplied wheel-loop profile")
    # The controller can use a newly increased target on the cutoff tick.
    # A zeroed terminal row only lets us bound that final contribution.
    terminal_target_increase_mps = max(0.0, calibration["target_mps"] - sign * rows[-2][target_column])
    requested_counts_upper = requested_counts + terminal_target_increase_mps * (SAMPLE_MS / 1000) / (
        calibration[side]["meters_per_count"])
    if calibration["target_mps"] < STALL_TARGET_MPS and requested_counts_upper + 1e-5 < STALL_PROGRESS_COUNTS:
        issues.append("Need at least eight requested counts without progress at this low-speed target")
    return {"last_progress_ms_from_first_sample": times[last_progress], "no_progress_with_effort_ms": quiet_ms,
            "final_encoder_span_counts": max(counts[last_progress:]) - min(counts[last_progress:]),
            "requested_counts_without_progress": requested_counts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dump", type=Path, help="RAM dump exported from rt1186_wheel_loop_log")
    parser.add_argument("csv", type=Path, help="Output CSV path")
    assessment = parser.add_mutually_exclusive_group()
    assessment.add_argument("--target-mps", type=float, help="Assess the complete step against its configured target")
    assessment.add_argument("--expect-stall", choices=STALL_FAULT,
                            help="Assess a running wheel that stopped making encoder progress")
    parser.add_argument("--wheel-loop-config", type=Path,
                        help="Verify raw count windows or use calibrated count progress with --expect-stall")
    parser.add_argument("--motion", choices=WHEEL_STEP_SIGNS, default="forward", help="Direction used in the wheel fixture build")
    args = parser.parse_args()
    if args.target_mps is not None and not 0.02 <= args.target_mps <= 0.15:
        parser.error("--target-mps must match a configured target of 0.02 to 0.15 m/s")
    if args.target_mps is not None and args.wheel_loop_config is not None:
        parser.error("Choose --target-mps or --wheel-loop-config for normal speed assessment")
    try:
        rows, end_ms, guard, wheel_fault = decode(args.dump.read_bytes())
        with args.csv.open("w", encoding="utf-8", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(COLUMNS)
            writer.writerows(rows)
    except (OSError, ValueError) as error:
        parser.exit(1, f"Cannot export wheel trace: {error}\n")
    end = f"end_ms={end_ms}" if end_ms else "run has no terminal timestamp"
    fault = FAULTS[wheel_fault] if wheel_fault < len(FAULTS) else "unknown"
    print(f"{len(rows)} samples, {end}, guard=0x{guard:x}, wheel_fault={wheel_fault} ({fault})")
    if args.target_mps is not None or args.wheel_loop_config is not None or args.expect_stall is not None:
        try:
            config = None
            if args.wheel_loop_config is not None:
                config = json.loads(args.wheel_loop_config.read_text(encoding="utf-8"))
                wheel_profile_definitions(config)
            if args.expect_stall is not None:
                report = assess_stall(rows, end_ms, guard, wheel_fault, args.expect_stall, args.motion, config)
            elif config is not None:
                report = assess_step(rows, end_ms, guard, wheel_fault, config["target_mps"], args.motion, config)
            else:
                report = assess_step(rows, end_ms, guard, wheel_fault, args.target_mps, args.motion)
        except (OSError, ValueError) as error:
            parser.exit(2, f"Cannot assess wheel log: {error}\n")
        print(json.dumps(report, indent=2, allow_nan=False))
        return int(bool(report["issues"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
