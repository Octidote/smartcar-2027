"""Screen stationary encoder voltages during a powered single-motor start and stop."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace
from check_encoder_interface import INPUT_LEVELS, OUTPUT_LEVELS
from read_wheel_loop_bench import counter_delta


CHANNELS = ("drive_active_v", "idle_a_in_v", "idle_b_in_v", "idle_a_out_v", "idle_b_out_v")


def assess(args):
    volts, times = read_trace(args.csv, CHANNELS, with_timestamps=True)
    if volts.keys() != set(CHANNELS):
        raise ValueError(f"Use time_s,{','.join(CHANNELS)}")
    error = args.voltage_error_v
    issues = []
    window = volts["drive_active_v"]
    first_high = next((i for i, value in enumerate(window) if value - error >= OUTPUT_LEVELS[1]), None)
    last_high = next((i for i in reversed(range(len(window))) if window[i] - error >= OUTPUT_LEVELS[1]), None)
    if first_high is None or window[0] + error > OUTPUT_LEVELS[0] or window[-1] + error > OUTPUT_LEVELS[0]:
        raise ValueError("Capture one asserted drive marker with stable low samples before and after")
    if any(window[i] + error <= OUTPUT_LEVELS[0] for i in range(first_high, last_high + 1)):
        raise ValueError("The marker must contain one continuous drive pulse")
    before = max(i for i in range(first_high) if window[i] + error <= OUTPUT_LEVELS[0])
    after = next(i for i in range(last_high + 1, len(window)) if window[i] + error <= OUTPUT_LEVELS[0])
    gap_us = max(b-a for a, b in zip(times, times[1:])) * 1e6
    if gap_us > args.max_sample_us + 1e-8:
        issues.append("Sample spacing exceeds the configured limit")
    settle_ms = (times[before] - times[0]) * 1000
    follow_ms = (times[-1] - times[after]) * 1000
    if min(settle_ms, follow_ms) + 1e-8 < args.quiet_ms:
        issues.append("Capture does not cover the required quiet period on both sides of the drive pulse")
    if (times[last_high] - times[first_high]) * 1000 + 1e-8 < args.minimum_active_ms:
        issues.append("Capture does not cover the required active drive duration")
    segments = (("before", 0, before + 1), ("driving", before + 1, after), ("after", after, len(times)))
    levels = {}
    for channel, expected in zip(CHANNELS[1:], (args.idle_state[0], args.idle_state[1]) * 2, strict=True):
        low, high = INPUT_LEVELS if "_in_" in channel else OUTPUT_LEVELS
        upper_limit = 5.50 if "_in_" in channel else 3.60
        levels[channel] = {}
        for segment, start, end in segments:
            readings = volts[channel][start:end]
            lower_v, upper_v = min(readings) - error, max(readings) + error
            valid = -0.30 <= lower_v and upper_v <= upper_limit and (lower_v >= high if expected == "1" else upper_v <= low)
            levels[channel][segment] = {"range_v": [lower_v, upper_v], "stable": valid}
            if not valid:
                issues.append(f"{channel} did not stay at the declared logic level in {segment}")
    active_delta = counter_delta(*args.eqdc_counts[:2])
    idle_delta = counter_delta(*args.eqdc_counts[2:4])
    invalid_delta = counter_delta(*args.eqdc_counts[4:])
    if abs(active_delta) < args.minimum_active_counts:
        issues.append("The driven wheel did not produce the minimum count change")
    if idle_delta:
        issues.append("The stationary wheel count changed")
    if invalid_delta:
        issues.append("The invalid-sample counter changed")
    return {"max_sample_interval_us": gap_us, "quiet_before_ms": settle_ms, "quiet_after_ms": follow_ms,
            "expected_idle_ab": args.idle_state, "stationary_levels": levels, "active_count_delta": active_delta,
            "stationary_count_delta": idle_delta, "invalid_count_delta": invalid_delta, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--voltage-error-v", type=float, required=True)
    parser.add_argument("--max-sample-us", type=float, required=True)
    parser.add_argument("--quiet-ms", type=float, required=True)
    parser.add_argument("--minimum-active-ms", type=float, required=True)
    parser.add_argument("--minimum-active-counts", type=int, required=True)
    parser.add_argument("--idle-state", choices=("00", "01", "10", "11"), required=True)
    parser.add_argument("--eqdc-counts", type=int, nargs=6, required=True,
                        metavar=("ACTIVE_START", "ACTIVE_END", "IDLE_START", "IDLE_END", "INVALID_START", "INVALID_END"))
    args = parser.parse_args()
    if not (0 < args.voltage_error_v < .3 and all(isfinite(value) and value > 0 for value in
            (args.max_sample_us, args.quiet_ms, args.minimum_active_ms)) and 0 < args.minimum_active_counts < 2**31):
        parser.error("Use positive finite capture limits, voltage error below 0.3 V and a valid positive count minimum")
    try:
        result = assess(args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(bool(result["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
