"""Check paired PCB4 encoder input and output voltages on one timebase."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace
from read_wheel_loop_bench import counter_delta


CHANNELS = ("a_in_v", "b_in_v", "a_out_v", "b_out_v")
POWER_CHANNELS = ("enc_5v_v", "logic_3v3_v", *CHANNELS)
INPUT_LEVELS = (0.70, 3.20)
OUTPUT_LEVELS = (0.40, 2.40)
QUADRATURE = (0, 1, 3, 2)


def decode_edges(values, error, limits, legal_range):
    low, high = limits
    if min(values) - error < legal_range[0] or max(values) + error > legal_range[1]:
        raise ValueError("voltage extrema exceed the screening range including probe error")
    state = None
    initial_index = None
    last_stable = None
    edges = []
    for i, value in enumerate(values):
        if value + error <= low:
            next_state = 0
        elif value - error >= high:
            next_state = 1
        else:
            continue
        if state is None:
            initial_index = i
            state = next_state
        elif next_state != state:
            edges.append((last_stable, i, next_state))
            state = next_state
        last_stable = i
    if initial_index != 0 or last_stable != len(values) - 1 or not edges:
        raise ValueError("need a complete capture starting and ending at a stable level with transitions")
    return 1 - edges[0][2], edges


def quadrature_direction(initial_a, initial_b, a_edges, b_edges):
    # Sort observed transition brackets. Overlap leaves the order ambiguous.
    edges = sorted((lo, hi, new, bit) for bit, events in ((2, a_edges), (1, b_edges))
                   for lo, hi, new in events)
    directions = set()
    state = initial_a * 2 + initial_b
    previous_end = 0
    for lo, hi, new, bit in edges:
        if lo < previous_end:
            raise ValueError("A/B transition brackets overlap; increase sample rate or inspect edges")
        next_state = (state & ~bit) | (bit if new else 0)
        directions.add((QUADRATURE.index(next_state) - QUADRATURE.index(state)) % 4)
        state = next_state
        previous_end = hi
    if len(edges) < 12 or directions not in ({1}, {3}):
        raise ValueError("need at least three cycles of consistent, single-direction quadrature")
    return next(iter(directions))


def timing_coverage(a_edges, b_edges, times):
    edges = sorted((*a_edges, *b_edges))
    spacing = min(times[next_lo] - times[hi] for (_, hi, _), (next_lo, _, _) in zip(edges, edges[1:]))
    channel_coverage = {}
    for name, events in (("a", a_edges), ("b", b_edges)):
        rising = [(lo, hi) for lo, hi, state in events if state == 1]
        periods = [times[next_hi] - times[lo] for (lo, _), (_, next_hi) in zip(rising, rising[1:])]
        channel_coverage[name] = {"observed_rising_periods": len(periods),
                                  "lowest_observed_frequency_lower_hz": 1 / max(periods) if periods else None}
    return {"minimum_ab_transition_spacing_lower_us": spacing * 1e6, "channels": channel_coverage}


def check_eqdc_counts(args, pairs, directions, issues):
    endpoints = args.eqdc_counts
    delta = counter_delta(*endpoints[:2])
    idle_delta = counter_delta(*endpoints[2:4])
    invalid_delta = counter_delta(*endpoints[4:])
    report = {"measured_delta": delta, "idle_channel_delta": idle_delta, "invalid_sample_delta": invalid_delta}
    if idle_delta:
        issues.append("The stationary EQDC channel counted edges during the burst")
    if invalid_delta:
        issues.append("The firmware invalid-sample counter changed during the burst")
    if "out" not in directions or pairs.keys() != {"a", "b"}:
        issues.append("Cannot compare EQDC counts without a decoded PCB4 output burst")
        return report
    observed_edges = sum(channel["output_edges"] for channel in pairs.values())
    expected_delta = observed_edges * (1 if directions["out"] == 1 else -1) * args.eqdc_phase_sign
    report.update(expected_delta=expected_delta, decoded_output_edges=observed_edges,
                  delta_error=delta - expected_delta)
    if delta != expected_delta:
        issues.append("The active EQDC channel did not count the complete PCB4 output burst with the expected polarity")
    return report


def assess(args):
    volts, times = read_trace(args.csv, CHANNELS, with_timestamps=True)
    if volts.keys() != set(CHANNELS):
        raise ValueError("CSV needs time_s and four simultaneous encoder voltage channels")
    issues = []
    gap_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    if gap_us > args.max_sample_us + 1e-8:
        issues.append("Sample spacing exceeds the configured limit")
    pairs = {}
    signals = {}
    for name in CHANNELS:
        source = "_in_" in name
        try:
            signals[name] = decode_edges(volts[name], args.voltage_error_v,
                                         INPUT_LEVELS if source else OUTPUT_LEVELS,
                                         (-0.30, 5.50) if source else (-0.30, 3.60))
        except ValueError as error:
            issues.append(f"{name}: {error}")
    for channel in ("a", "b"):
        source = signals.get(f"{channel}_in_v")
        output = signals.get(f"{channel}_out_v")
        if source is None or output is None:
            continue
        if source[0] != output[0] or len(source[1]) != len(output[1]):
            issues.append(f"{channel.upper()}: input and output have different initial levels or edge counts")
            continue
        delays = []
        for (input_earliest, _, target), (_, output_latest, received) in zip(source[1], output[1], strict=True):
            if target != received or times[output_latest] < times[input_earliest]:
                issues.append(f"{channel.upper()}: output edge precedes the input or has the wrong polarity")
                break
            delays.append((times[output_latest] - times[input_earliest]) * 1e6)
        if delays and max(delays) > args.max_edge_delay_us + 1e-8:
            issues.append(f"{channel.upper()}: input-to-output upper bound exceeds the configured delay")
        pairs[channel] = {"input_edges": len(source[1]), "output_edges": len(output[1]),
                          "worst_edge_delay_upper_us": max(delays, default=None)}
    directions = {}
    coverage = {}
    for location in ("in", "out"):
        pair = [signals.get(f"{channel}_{location}_v") for channel in ("a", "b")]
        if all(pair):
            try:
                directions[location] = quadrature_direction(pair[0][0], pair[1][0], pair[0][1], pair[1][1])
            except ValueError as error:
                issues.append(f"{location}: {error}")
                continue
            timing = timing_coverage(pair[0][1], pair[1][1], times)
            coverage[location] = timing
            if args.min_test_hz is not None and any(
                    channel["observed_rising_periods"] < 2 or
                    channel["lowest_observed_frequency_lower_hz"] < args.min_test_hz
                    for channel in timing["channels"].values()):
                issues.append(f"{location}: both channels need at least two periods covering the minimum test frequency")
            if (args.min_ab_spacing_us is not None and
                    timing["minimum_ab_transition_spacing_lower_us"] + 1e-8 < args.min_ab_spacing_us):
                issues.append(f"{location}: A/B transition spacing lower bound is below the configured minimum")
    if len(directions) == 2 and directions["in"] != directions["out"]:
        issues.append("PCB4 output quadrature direction differs from the input")
    result = {"max_sample_interval_us": gap_us, "channels": pairs, "quadrature_directions": directions,
            "timing_coverage": coverage,
            "voltage_extrema_v": {key: [min(value), max(value)] for key, value in volts.items()}, "issues": issues}
    if args.eqdc_counts is not None:
        result["eqdc_count_check"] = check_eqdc_counts(args, pairs, directions, issues)
    return result


def assess_power_off(args):
    volts, times = read_trace(args.csv, POWER_CHANNELS, with_timestamps=True)
    if volts.keys() != set(POWER_CHANNELS):
        raise ValueError("Power-off CSV needs time_s, enc_5v_v, logic_3v3_v and the four encoder voltage channels")
    error = args.voltage_error_v
    gap_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    logic = volts["logic_3v3_v"]
    off_start = next((i for i, value in enumerate(logic) if value + error <= args.off_max_v), None)
    if off_start is None or off_start == 0:
        raise ValueError("Capture must start powered and reach a measured logic rail below the off threshold")
    if not 3.0 <= logic[0] - error <= logic[0] + error <= 3.6:
        raise ValueError("Capture must start with a valid 3.3 V logic rail")

    issues = []
    if gap_us > args.max_sample_us + 1e-8:
        issues.append("Sample spacing exceeds the configured limit")
    if min(volts["enc_5v_v"]) - error < 4.75 or max(volts["enc_5v_v"]) + error > 5.25:
        issues.append("Encoder 5 V rail must stay within 4.75–5.25 V through the test")
    for name in ("a_in_v", "b_in_v"):
        if min(volts[name]) - error < INPUT_LEVELS[1] or max(volts[name]) + error > 5.5:
            issues.append(f"{name}: hold the loaded input at a valid high level through the test")
    if any(volts[name][0] - error < OUTPUT_LEVELS[1] for name in ("a_out_v", "b_out_v")):
        issues.append("Both loaded outputs must be high before logic power is removed")
    observed = 1000 * (times[-1] - times[off_start])
    if observed + 1e-9 < args.off_hold_ms:
        issues.append("Capture ended before the required powered-input, unpowered-logic hold")
    off_channels = ("logic_3v3_v", "a_out_v", "b_out_v")
    off_maxima = {name: max(abs(value) for value in volts[name][off_start:]) + error for name in off_channels}
    for name, maximum in off_maxima.items():
        if maximum > args.off_max_v:
            issues.append(f"{name}: voltage exceeds the off-state limit with encoder power present")
    return {"max_sample_interval_us": gap_us, "observed_off_hold_ms": observed,
            "off_voltage_upper_v": off_maxima, "off_limit_v": args.off_max_v, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--voltage-error-v", type=float, required=True)
    parser.add_argument("--max-sample-us", type=float)
    parser.add_argument("--max-edge-delay-us", type=float, default=5.0)
    parser.add_argument("--min-test-hz", type=float, help="Minimum demonstrated channel frequency, as a lower bound")
    parser.add_argument("--min-ab-spacing-us", type=float, help="Minimum demonstrated spacing between adjacent A/B edges")
    parser.add_argument("--eqdc-counts", type=int, nargs=6,
                        metavar=("ACTIVE_START", "ACTIVE_END", "IDLE_START", "IDLE_END", "INVALID_START", "INVALID_END"),
                        help="Unsigned 32-bit counts before and after a finite, fully captured burst")
    parser.add_argument("--eqdc-phase-sign", type=int, choices=(-1, 1),
                        help="Calibrated EQDC count sign for the scope's 00 -> 01 -> 11 -> 10 sequence")
    parser.add_argument("--power-off", action="store_true", help="Check static high inputs during loss of 3.3 V")
    parser.add_argument("--off-hold-ms", type=float, default=50.0)
    parser.add_argument("--off-max-v", type=float, default=0.30)
    args = parser.parse_args()
    if args.max_sample_us is None:
        args.max_sample_us = 100.0 if args.power_off else 1.0
    if not all(isfinite(value) and value > 0 for value in (args.voltage_error_v, args.max_sample_us)):
        parser.error("Use positive finite voltage error and sample spacing")
    timing_limits = [value for value in (args.min_test_hz, args.min_ab_spacing_us) if value is not None]
    if timing_limits and (args.power_off or not all(isfinite(value) and value > 0 for value in timing_limits)):
        parser.error("Use positive finite timing limits only for quadrature captures")
    if ((args.eqdc_counts is None) != (args.eqdc_phase_sign is None) or
            (args.eqdc_counts is not None and args.power_off)):
        parser.error("Pair EQDC endpoints and a calibrated phase sign on a quadrature capture")
    if args.power_off:
        if not (isfinite(args.off_max_v) and args.voltage_error_v < args.off_max_v <= 0.5 and
                isfinite(args.off_hold_ms) and args.off_hold_ms > args.max_sample_us * .001):
            parser.error("Use a hold longer than one sample and an off limit above probe error and at most 0.5 V")
    elif not (isfinite(args.max_edge_delay_us) and args.max_sample_us < args.max_edge_delay_us and
              args.voltage_error_v < 0.3):
        parser.error("Use positive error and time limits with sampling faster than the delay limit")
    try:
        report = assess_power_off(args) if args.power_off else assess(args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
