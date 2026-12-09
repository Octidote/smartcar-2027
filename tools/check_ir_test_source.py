"""Check the 850 nm bench emitter's electrical carrier before using it on PCB2."""

import argparse
import json
from math import isfinite
from pathlib import Path
from statistics import median

from check_body_power import read_trace


def measure(path, resistor_ohm, expected_hz, tolerance_hz):
    readings, times = read_trace(path, ("sense_v",), with_timestamps=True)
    current_ma = [1000 * volts / resistor_ohm for volts in readings["sense_v"]]
    peak = max(current_ma)
    if peak < 1:
        raise ValueError("No measurable LED pulses")

    # Use current through the LED series resistor, rather than the PWM command.
    mid = peak / 2
    rises, falls = [], []
    for a, b, t0, t1 in zip(current_ma, current_ma[1:], times, times[1:]):
        rising = a < mid <= b
        if rising or b < mid <= a:
            edge = t0 + (mid - a) / (b - a) * (t1 - t0)
            (rises if rising else falls).append(edge)
    periods = [b - a for a, b in zip(rises, rises[1:])]
    if len(periods) < 20:
        raise ValueError("Capture at least 20 complete LED current cycles")
    if falls and falls[0] < rises[0]:
        falls.pop(0)
    if len(falls) < len(periods):
        raise ValueError("Missing falling edges")
    duties = []
    for a, b, fall in zip(rises, rises[1:], falls):
        if not a < fall < b:
            raise ValueError("Current trace does not show alternating pulse edges")
        duties.append((fall - a) / (b - a))

    freq = [1 / period for period in periods]
    interval_us = max(b - a for a, b in zip(times, times[1:])) * 1e6
    low_samples = [value for value in current_ma if value < mid]
    issues = []
    if interval_us > 0.1 + 1e-9:
        issues.append("A sample interval exceeded 0.1 us; repeat at a faster acquisition rate")
    if any(abs(rate - expected_hz) > tolerance_hz for rate in freq):
        issues.append("A carrier period was outside the configured frequency band")
    if any(not .45 <= duty <= .55 for duty in duties):
        issues.append("A current pulse was outside 45–55% duty")
    if peak > 26 or max(0.0, -min(current_ma)) > 1:
        issues.append("Peak or reverse current is outside the bench-source limits")
    off_ma = median(low_samples)
    if off_ma > 1:
        issues.append("Off-state current exceeded 1 mA")
    return {"frequency_mean_hz": 1 / (sum(periods) / len(periods)),
            "frequency_range_hz": [min(freq), max(freq)],
            "duty_range_percent": [100 * min(duties), 100 * max(duties)],
            "steady_low_current_median_ma": off_ma,
            "peak_current_ma": peak, "cycle_count": len(periods),
            "max_sample_interval_us": interval_us, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="CSV with time_s and resistor voltage sense_v")
    parser.add_argument("--resistor-ohm", required=True, type=float)
    parser.add_argument("--expected-hz", type=float, default=40_000)
    parser.add_argument("--tolerance-hz", type=float, default=250)
    args = parser.parse_args()
    if not all(isfinite(value) and value > 0 for value in
               (args.resistor_ohm, args.expected_hz, args.tolerance_hz)):
        parser.error("Resistor, carrier frequency and tolerance must be finite and positive")
    if not 10_000 <= args.expected_hz <= 41_000 or args.tolerance_hz >= args.expected_hz:
        parser.error("Set a carrier between 10 and 41 kHz and a narrower positive tolerance")
    try:
        report = measure(args.capture, args.resistor_ohm, args.expected_hz, args.tolerance_hz)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
