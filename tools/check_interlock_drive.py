"""Review one side of a detached-motor C logic capture. Never drive hardware.

Use a single synchronous eight-channel event export with both endpoints, the first sample
of every new state and optional repeated samples. One wake, one burst or a single reversal.
Times are relative seconds. All limits are project screening targets, not certified margins.
"""
import argparse
import csv
from decimal import Decimal, InvalidOperation
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

from check_interlock_c import require, FOLDER

FIELDS = ("run_req", "sleep", "echo", "pwm", "a", "b", "in1", "in2")
HEADER = ("time_s", *FIELDS)
MODES = ("a", "b", "ab", "ba")
TEMPLATE = FOLDER/"八路换向表头.csv"
END = 2_000_000  # Reject accidental long runs of uniform samples. Use lossless event export.


def series(path, mhz):
    require(math.isfinite(mhz) and 5 <= mhz <= 2000, "Need 5..2000 MS/s on all eight channels")
    frequency = Decimal(str(mhz)) * 1_000_000
    ticks = []
    prev = None
    last = -1
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f, strict=True)
        require(tuple(next(reader, ())) == HEADER, "Use the exact C direction header")
        for n, row in enumerate(reader, 1):
            require(n <= END, "Export the lossless event list instead of repeated logic states")
            require(len(row) == 9 and all(v in ("0", "1") for v in row[1:]),
                    f"Row {n+1}: eight binary channels required")
            try:
                t = Decimal(row[0])
            except InvalidOperation as exc:
                raise ValueError(f"Invalid timestamp on row {n+1}") from exc
            require(t.is_finite() and abs(t) < 3600, "Use relative time in seconds")
            if not ticks:
                start = t
            step = (t-start)*frequency
            k = round(step)
            require(abs(step-k) <= Decimal(".05") and k > last, f"Row {n+1}: timestamp off grid or out of order")
            state = tuple(map(int, row[1:]))
            if state != prev:
                ticks.append((k, state))
            last = k
            prev = state
    require(ticks and 0 < last <= mhz*1_000_000, "Crop to a nonempty interval of at most 1 s")
    return ticks, last


def intervals(samples, field):
    i = FIELDS.index(field)
    rises = []
    pulses = []
    previous = 0
    for k, state in samples:
        bit = state[i]
        if bit != previous:
            if bit:
                rises.append(k)
            else:
                pulses.append((rises[-1], k))
        previous = bit
    require(not previous, f"{field}: crop after a complete pulse and a stable return to low")
    return pulses


def assess(path, side, mode, mhz, skew_us):
    require(side in ("left", "right") and mode in MODES, "Specify the probed side and intended A/B sequence")
    require(math.isfinite(skew_us) and 0 <= skew_us <= .25, "Measure channel skew, at most 0.25 us")
    samples, last = series(path, mhz)
    # All inequalities allow for one acquisition interval and channel-to-channel uncertainty.
    u = 1 / mhz + skew_us
    def lo(dt):
        return dt / mhz - u
    def hi(dt):
        return dt / mhz + u

    for k, state in samples:
        req, sleep, echo, pwm, a, b, left, right = state
        require(not (a and b), f"Tick {k}: simultaneous selectors")
        require(not (left and right), f"Tick {k}: both bridge inputs high")
        if pwm or left or right:
            require(req and sleep and echo, f"Tick {k}: unpermitted PWM or input activity")
            require(a != b and left <= a and right <= b, f"Tick {k}: pulse on wrong leg or open selector")

    # Direction may be prestaged in a jog. Start and end low for PWM and gate, and
    # include the falling edge of every selector so no pulse is silently clipped.
    require(not any(samples[0][1][i] for i in (0, 1, 2, 3, 6, 7)), "Start before the request")
    events = {name: intervals(samples, name) for name in FIELDS}
    for key in ("run_req", "sleep", "echo"):
        require(len(events[key]) == 1, f"{key}: need one uninterrupted enable window")
    gate_on, gate_off = events["run_req"][0]
    require(lo(gate_on) >= 1000 and lo(last-gate_off) >= 1000, "Include 1 ms idle on both ends")
    on, off = [], []
    for key in ("sleep", "echo"):
        t, v = events[key][0]
        require(t >= gate_on and hi(t-gate_on) <= 5, f"{key}: wrong rise sequence or latency")
        require(v >= gate_off and hi(v-gate_off) <= 5, f"{key}: wrong normal stop sequence or latency")
        on.append(t)
        off.append(v)
    require(on[1] >= on[0] and off[1] >= off[0], "Feedback precedes driver command")

    selection = sorted((start, end, key) for key in ("a", "b") for start, end in events[key])
    require("".join(x[2] for x in selection) == mode, "Wrong, missing or bouncing A/B selection")
    require(len(events["pwm"]) == len(events["in1"]) + len(events["in2"]),
            "Mismatch between PWM and driver pulse counts")
    for (_, end, _), (start, _, _) in zip(selection, selection[1:]):
        require(lo(start-end) >= 4000, "Less than 4 ms of measured A=B=0 before changing direction")
    count = 0
    trains = []
    for start, end, key in selection:
        original = [(a, b) for a, b in events["pwm"] if start <= a < end]
        actual = events["in1" if key == "a" else "in2"]
        require(len(original) == len(actual) >= 3, f"{key}: need matching trains of at least three pulses")
        count += len(original)
        first, final = original[0][0], original[-1][1]
        require(lo(first-start) >= 4000 if mode in ("ab", "ba") else lo(first-start) >= 3000,
                f"{key}: PWM too soon after selecting direction")
        require(lo(first-max(on)) >= 3000, "Wake margin less than 3 ms")
        # Cropping is intentionally strict. Take a stop from a neutral output, not a fault cut.
        require(lo(end-actual[-1][1]) >= 0 and lo(gate_off-final) >= 0,
                f"{key}: pulse at the stop boundary, capture normal idle before removal")
        periods, widths, shifts = [], [], []
        for pair in (original, actual):
            for (a, b), (next_a, _) in zip(pair, pair[1:]):
                period = next_a-a
                require(lo(period) >= 48 and hi(period) <= 52, f"{key}: missing or extra 20 kHz cycle")
                periods.append(period/mhz)
            for a, b in pair:
                width = b-a
                require(width >= 3 and lo(width) > 0 and hi(width) <= 16,
                        f"{key}: pulse unresolved or exceeds the 16 us screening limit")
                widths.append(width/mhz)
        for src, dest in zip(original, actual, strict=True):
            for s, d in zip(src, dest, strict=True):
                require(d >= s and hi(d-s) <= 1, f"{key}: logic pulse leads PWM or lags by over 1 us")
                shifts.append(hi(d-s))
        trains.append(dict(selector=key, pulses=len(actual), start_us=first/mhz, stop_us=actual[-1][1]/mhz,
                           width_us=[min(widths), max(widths)], period_us=[min(periods), max(periods)],
                           delay_upper_us=max(shifts), wake_lower_ms=lo(first-max(on))/1000,
                           setup_lower_ms=lo(first-start)/1000))
    require(count == len(events["pwm"]), "Unassigned PWM pulses")
    gap = None
    if len(trains) == 2:
        gap = (trains[1]["start_us"]-trains[0]["stop_us"]-u)/1000
        require(gap >= 29, "Reversal gap below 29 ms, check the 30 ms software reversal guard")
    return dict(revision="C", side=side, sequence=mode, events=len(samples), sample_mhz=mhz, skew_us=skew_us,
                sha256=sha256(path.read_bytes()).hexdigest(), observed_sequence=True, motor_release=False,
                reversal_low_min_ms=gap, trains=trains)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--side", required=True, choices=("left", "right"))
    parser.add_argument("--mode", required=True, choices=MODES)
    parser.add_argument("--sample-mhz", type=float, required=True)
    parser.add_argument("--skew-us", type=float, required=True)
    args = parser.parse_args()
    try:
        result = assess(args.capture, args.side, args.mode, args.sample_mhz, args.skew_us)
        print(json.dumps(result, indent=2, allow_nan=False))
    except (OSError, ValueError, csv.Error, ArithmeticError) as exc:
        sys.exit(f"C direction screen incomplete: {exc}")


if __name__ == "__main__":
    main()
