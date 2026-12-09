"""Check DIR changes against PWM and driver enable on a powered navigation capture."""

import argparse
import csv
import json
from math import isfinite
from pathlib import Path

from check_drive_cutoff import read_logic_samples


SIDES = ("left", "right")
SIGNALS = ("run_req", *(f"{signal}_{side}" for side in SIDES for signal in ("pwm", "dir", "drive_en")))


def assess(times, levels, side, before_ms, after_ms, max_gap_us, wake_ms=3.0):
    longest_gap_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    if longest_gap_us > max_gap_us + 1e-6:
        raise ValueError("Sample interval exceeds the bound required to observe PWM pulses")

    direction = levels[f"dir_{side}"]
    pwm = levels[f"pwm_{side}"]
    changes = [i for i in range(1, len(times)) if direction[i] != direction[i - 1]]
    if len(changes) != 1:
        raise ValueError(f"Crop to one {side} DIR transition with driven PWM on both sides")
    change = changes[0]

    # Require visible pulse trains before and after the transition. The bounds
    # use the samples nearest each edge and allow the edge anywhere between samples.
    rising = [i for i in range(1, len(times)) if pwm[i] and not pwm[i - 1]]
    if sum(i < change for i in rising) < 3 or sum(i > change for i in rising) < 3:
        raise ValueError(f"Need at least three observed {side} PWM pulses before and after DIR changes")
    last_high = max(i for i in range(change) if pwm[i])
    next_high = next(i for i in range(change, len(times)) if pwm[i])
    lead_ms = 1000 * max(0, times[change - 1] - times[last_high + 1])
    lag_ms = 1000 * max(0, times[next_high - 1] - times[change])
    issues = []
    if lead_ms < before_ms or pwm[change - 1] or pwm[change]:
        issues.append("Changed-side PWM was high at DIR or the preceding low interval was too short")
    if lag_ms < after_ms:
        issues.append("Changed-side PWM resumed too soon after DIR")
    wake_intervals = {}
    for wheel in SIDES:
        ready = [enabled and request for enabled, request in
                 zip(levels[f"drive_en_{wheel}"], levels["run_req"], strict=True)]
        if any(high and not permitted for high, permitted in zip(levels[f"pwm_{wheel}"], ready, strict=True)):
            issues.append(f"{wheel} PWM was observed while RUN_REQ or the driver's enable was low")
        ready_since = None
        first_pwm_seen = ready[0]  # An already enabled driver can predate the capture.
        wake_intervals[wheel] = []
        for i in range(1, len(times)):
            if not ready[i]:
                ready_since = None
                first_pwm_seen = False
            elif not ready[i - 1]:
                ready_since = i
            if ready_since is not None and not first_pwm_seen and levels[f"pwm_{wheel}"][i]:
                delay = 1000 * max(0, times[i - 1] - times[ready_since])
                wake_intervals[wheel].append({"ready_s": times[ready_since], "first_pwm_s": times[i],
                                              "ready_to_pwm_min_ms": delay})
                if delay + 1e-9 < wake_ms:
                    issues.append(f"{wheel} PWM resumed before the driver wake interval was verified")
                first_pwm_seen = True
    return {"side": side, "dir_before": direction[change - 1], "dir_after": direction[change],
            "pwm_low_before_min_ms": lead_ms, "pwm_low_after_min_ms": lag_ms,
            "max_sample_gap_us": longest_gap_us, "wake_min_ms": wake_ms,
            "wake_intervals": wake_intervals, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--side", choices=SIDES, required=True)
    parser.add_argument("--before-ms", type=float, default=4.0, help="Minimum PWM-low interval before DIR")
    parser.add_argument("--after-ms", type=float, default=4.0, help="Minimum PWM-low interval after DIR")
    parser.add_argument("--max-gap-us", type=float, required=True, help="Maximum sample gap based on the shortest PWM pulse")
    parser.add_argument("--wake-ms", type=float, default=3.0,
                        help="Minimum time from renewed RUN_REQ and nSLEEP to the first PWM pulse")
    args = parser.parse_args()
    if not all(isfinite(v) and v > 0 for v in (args.before_ms, args.after_ms, args.max_gap_us, args.wake_ms)):
        parser.error("All timing bounds must be finite and positive")
    if args.max_gap_us > 2.0:
        parser.error("Use a sample interval of at most 2 us, and shorter for narrow PWM pulses")
    try:
        times, levels = read_logic_samples(args.csv, SIGNALS)
        result = assess(times, levels, args.side, args.before_ms, args.after_ms, args.max_gap_us, args.wake_ms)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(bool(result["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
