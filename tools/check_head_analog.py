"""Check D1 scope captures and compare single-channel PCB2 filter trials."""

import argparse
from bisect import bisect_left, bisect_right
import csv
import json
from math import cos, hypot, isfinite, log10, sin, sqrt, tau
from pathlib import Path
from statistics import mean

from check_body_power import read_trace


COLUMNS = ("adc0_v", "ref165_v", "supply_v")
WINDOW_CYCLES = 160
RECOVERY_WINDOWS = 3
GLARE_GATE = "glare_gate_v"
INJECTION_DROP = "inject_drop_v"
COMPARISON_BANDS_HZ = {160: (40_000, 120_000, 200_000), 150: (40_000, 110_000, 190_000)}


def load_capture(path, carrier_hz, columns=COLUMNS):
    values, times = read_trace(path, columns, with_timestamps=True)
    missing = set(columns) - values.keys()
    if missing:
        raise ValueError(f"{path}: missing {', '.join(sorted(missing))}")
    max_gap = max(b - a for a, b in zip(times, times[1:]))
    # Analyze 160 cycles, equivalent to one 4 ms head window at 40 kHz.
    duration = WINDOW_CYCLES / carrier_hz
    if times[-1] - times[0] < duration or max_gap > 1 / (20 * carrier_hz) + 1e-12:
        raise ValueError(f"{path}: record at least 160 cycles at 20 or more samples per cycle")
    return values, times


def resample(samples, times, start, first, count, step):
    uniform = []
    cursor = first
    for i in range(count):
        t = start + i * step
        while cursor + 1 < len(times) and times[cursor + 1] < t:
            cursor += 1
        if cursor + 1 >= len(times) or times[cursor] > t:
            raise ValueError("Scope capture does not cover the requested window")
        fraction = (t - times[cursor]) / (times[cursor + 1] - times[cursor])
        uniform.append(samples[cursor] + fraction * (samples[cursor + 1] - samples[cursor]))
    return uniform


def trigger_screen(values, times):
    """Estimate fixed-bin energy at the head's nominal sample rate, independent of the scope fit."""
    if times[-1] - times[0] < 0.004 - 1e-12:
        raise ValueError("Trigger screening requires at least 4 ms of samples")
    samples = resample(values["adc0_v"], times, times[0], 0, 640, 1 / 160_000)
    blocks = []
    for i in range(0, 640, 160):
        window = samples[i:i + 160]
        bias = mean(window)
        ac = [x - bias for x in window]
        variance = mean(x * x for x in ac)

        def peak(period):
            return 2 * hypot(sum(x * cos(tau * j / period) for j, x in enumerate(ac)),
                             sum(x * sin(tau * j / period) for j, x in enumerate(ac))) / len(ac)

        trigger, carrier = peak(16), peak(4)
        energy = carrier * carrier / 2
        discounted = variance - min(0.75 * variance, trigger * trigger / 2)
        blocks.append({"trigger_10khz_peak_v": trigger, "carrier_40khz_peak_v": carrier,
                       "raw_fraction": min(1.0, energy / variance) if variance else 0.0,
                       "candidate_fraction": min(1.0, energy / discounted) if discounted else 0.0})
    return blocks


def measure_tone(samples, times, carrier_hz, start, first):
    count = WINDOW_CYCLES * 32
    uniform = resample(samples, times, start, first, count, 1 / (32 * carrier_hz))

    bias = mean(uniform)
    i_sum = q_sum = ac_energy = 0.0
    for i, sample in enumerate(uniform):
        ac = sample - bias
        phase = tau * (i % 32) / 32
        i_sum += ac * cos(phase)
        q_sum += ac * sin(phase)
        ac_energy += ac * ac
    peak = 2 * hypot(i_sum, q_sum) / count
    fraction = min(1.0, peak * peak * count / (2 * ac_energy)) if ac_energy else 0.0
    return peak, fraction, bias, sqrt(ac_energy / count)


def measure_window(values, times, carrier_hz, start, first, last):
    adc = values["adc0_v"]
    peak, fraction, bias, rms = measure_tone(adc, times, carrier_hz, start, first)
    adc_slice = adc[first:last]
    reference = values["ref165_v"][first:last]
    supply = values["supply_v"][first:last]
    return {
        "carrier_peak_v": peak,
        "carrier_fraction": fraction,
        "adc_mean_v": bias,
        "adc_ac_rms_v": rms,
        "adc_range_v": [min(adc_slice), max(adc_slice)],
        "adc_top_margin_v": min(s - y for s, y in zip(supply, adc_slice, strict=True)),
        "reference_range_v": [min(reference), max(reference)],
        "supply_range_v": [min(supply), max(supply)],
    }


def alias_screen(values, times):
    """Project the same analog trace at three virtual ADC rates and at scope rate.

    One millisecond bins retain detuned tones that cancel across a full 4 ms.
    This is a spectral comparison, not a prediction of DMA detections.
    """
    if times[-1] - times[0] < .004 - 1e-12 or max(b - a for a, b in zip(times, times[1:])) > 1 / 8e6 + 1e-12:
        raise ValueError("Alias screening needs at least 4 ms at 8 MS/s or faster")
    trace = resample(values["adc0_v"], times, times[0], 0, 32000, 1 / 8e6)

    def peaks(samples, count, khz):
        weights = [(cos(tau * khz * i / count), sin(tau * khz * i / count)) for i in range(count)]
        result = []
        for start in range(0, 4*count, count):
            block = samples[start:start + count]
            bias = mean(block)
            x = sum((v - bias) * c for v, (c, _) in zip(block, weights, strict=True))
            y = sum((v - bias) * s for v, (_, s) in zip(block, weights, strict=True))
            result.append(2 * hypot(x, y) / count)
        return result

    # 1160 kHz is the first common image for the 150 and 160 kS/s pair.
    # Fit physical frequencies on the 8 MS/s trace, before interpolation
    # for each ADC. A rounded integer stride would detune the 150 kS/s fit.
    limits = {rate: counts * 3.3 / 4095 for rate, counts in ((100, 3), (150, 1.5), (160, 3))}
    bands = [k for k in range(40, 1161, 10) if any(min(k % rate, -k % rate) == 40 for rate in limits)]
    # Every bin is an integer multiple of 10 kHz. Sum ten 100 us
    # periods inside each millisecond before projecting onto these bins.
    folded = [sum(trace[start+j+800*p] for p in range(10))/10
              for start in range(0, 32000, 8000) for j in range(800)]
    measured = {str(k): peaks(folded, 800, k//10) for k in bands}
    images = {rate: [k for k in bands if k != 40 and min(k % rate, -k % rate) == 40
                     and max(measured[str(k)]) >= limit] for rate, limit in limits.items()}
    virtual = {str(rate): peaks(resample(values["adc0_v"], times, times[0], 0, 4*rate, .001/rate), rate, 40)
               for rate in limits}
    return {"scope_peak_v_by_khz": measured, "image_screen_peak_v": limits[160],
            "image_screen_peak_v_by_ksps": {str(k): v for k, v in limits.items()},
            "suspect_khz_by_ksps": {str(rate): hits for rate, hits in images.items()},
            "adc_40khz_peak_v_by_ksps": virtual}


def measure(path, carrier_hz, trigger=False, alias=False):
    values, times = load_capture(path, carrier_hz)
    result = measure_window(values, times, carrier_hz, times[0], 0, len(times))
    if trigger:
        result["trigger_screen"] = trigger_screen(values, times)
    if alias:
        result["alias_screen"] = alias_screen(values, times)
    return result


def voltage_issues(reading):
    issues = []
    supply_low, supply_high = reading["supply_range_v"]
    ref_low, ref_high = reading["reference_range_v"]
    if supply_low < 3.20 or supply_high > 3.40:
        issues.append("analog supply outside 3.20-3.40 V")
    if ref_low < 1.55 or ref_high > 1.75 or ref_high - ref_low > 0.020:
        issues.append("midpoint outside 1.55-1.75 V or ripple above 20 mV")
    if abs(reading["adc_mean_v"] - (ref_low + ref_high) / 2) > 0.075:
        issues.append("ADC0 bias differs from the midpoint by more than 75 mV")
    if reading["adc_range_v"][0] <= 0.1 or reading["adc_top_margin_v"] <= 0.1:
        issues.append("ADC0 is within 0.1 V of a rail")
    return issues


def assess(dark, lit):
    issues = [f"{name}: {issue}" for name, reading in (("dark", dark), ("lit", lit))
              for issue in voltage_issues(reading)]
    if (lit["carrier_peak_v"] < 0.020 or
            lit["carrier_peak_v"] < 5 * max(dark["carrier_peak_v"], dark["adc_ac_rms_v"]) or
            lit["carrier_fraction"] < 0.54):
        issues.append("D1 carrier is weak, has less than 5x dark margin or is below 54% of AC energy")
    return issues


def stable_lit_issues(reading, lit_peak):
    issues = voltage_issues(reading)
    if (reading["carrier_fraction"] < 0.54 or reading["carrier_peak_v"] < 0.020 or
            not 0.8 * lit_peak <= reading["carrier_peak_v"] <= 1.2 * lit_peak):
        issues.append("carrier has not returned to the stable-lit range")
    return issues


def assess_recovery(path, carrier_hz, lit, limit_ms):
    values, times = load_capture(path, carrier_hz, (*COLUMNS, GLARE_GATE))
    gate = values[GLARE_GATE]
    states = [voltage >= 1.65 for voltage in gate]
    transitions = [i for i, (before, after) in enumerate(zip(states, states[1:]), 1) if before != after]
    if (not states[0] or len(transitions) != 1 or gate[0] < 2.4 or gate[-1] > 0.4):
        raise ValueError(f"{path}: glare_gate_v must show one clean 3.3 V falling edge")
    edge = transitions[0]
    last_high = next(i for i in range(edge - 1, -1, -1) if gate[i] >= 2.4)
    first_low = next(i for i in range(edge, len(gate)) if gate[i] <= 0.4)
    if min(gate[:last_high + 1]) < 2.4 or max(gate[first_low:]) > 0.4:
        raise ValueError(f"{path}: glare_gate_v must hold valid high and low levels around the falling edge")
    edge_before, edge_after = times[last_high], times[first_low]
    duration = WINDOW_CYCLES / carrier_hz
    if edge_before - times[0] < duration:
        raise ValueError(f"{path}: record one full carrier window before glare removal")
    minimum_tail = limit_ms / 1000 + RECOVERY_WINDOWS * duration
    if times[-1] - edge_after + 1e-12 < minimum_tail:
        raise ValueError(f"{path}: record at least {1000 * minimum_tail:.2f} ms after glare removal")

    glare_start = edge_before - duration
    glare_first = bisect_right(times, glare_start, hi=last_high + 1) - 1
    glare_reading = measure_window(values, times, carrier_hz, glare_start, glare_first, last_high + 1)
    lit_peak = lit["carrier_peak_v"]
    glare_reading["issues"] = stable_lit_issues(glare_reading, lit_peak)
    windows = []
    for index in range(int((times[-1] - edge_after + 1e-12) / duration)):
        start = edge_after + index * duration
        end = edge_after + (index + 1) * duration
        first = bisect_right(times, start, lo=first_low) - 1
        last = bisect_right(times, end, lo=first + 1)
        reading = measure_window(values, times, carrier_hz, start, first, last)
        issues = stable_lit_issues(reading, lit_peak)
        windows.append({"end_ms": 1000 * (end - edge_before), "issues": issues, **reading})

    healthy_start = max((i + 1 for i, window in enumerate(windows) if window["issues"]), default=0)
    ready = len(windows) - healthy_start >= RECOVERY_WINDOWS
    challenged = bool(glare_reading["issues"])
    recovered_by_ms = windows[healthy_start]["end_ms"] if ready and challenged else None
    issues = []
    if not challenged:
        issues.append("recovery: no measured loss of normal D1 response before glare removal")
    elif not ready:
        issues.append("recovery: fewer than three consecutive healthy windows at the end of the capture")
    elif recovered_by_ms > limit_ms:
        issues.append("recovery: first window in the final healthy run ends after the limit")
    return {"limit_ms": limit_ms, "recovered_by_ms": recovered_by_ms,
            "glare_removal_interval_s": [edge_before, edge_after],
            "confirmed_windows": len(windows) - healthy_start, "glare_on": glare_reading,
            "windows": windows}, issues


def measure_injection(path, frequency_hz, args):
    values, times = load_capture(path, frequency_hz, (*COLUMNS, INJECTION_DROP))
    reading = measure_window(values, times, frequency_hz, times[0], 0, len(times))
    source_peak, source_fraction, _, _ = measure_tone(values[INJECTION_DROP], times, frequency_hz, times[0], 0)
    if source_peak < 5 * args.injection_peak_error_v or source_fraction < 0.90:
        raise ValueError(f"{path.name}: injection must exceed 5x its peak error and 90% tone energy")
    peak = reading["carrier_peak_v"]
    adc_error, source_error = args.adc_peak_error_v, args.injection_peak_error_v
    resistor = args.injection_resistor_ohm
    return {"capture": str(path), "injection_drop_peak_v": source_peak, "injection_tone_fraction": source_fraction,
            "adc_peak_v": peak, "transimpedance_ohm": resistor * peak / source_peak,
            "transimpedance_bounds_ohm": [resistor * max(0.0, peak - adc_error) / (source_peak + source_error),
                                          resistor * (peak + adc_error) / (source_peak - source_error)]}, voltage_issues(reading)


def compare_filters(args):
    results, issues = {}, []
    rate = args.compare_rate or 160
    bands = COMPARISON_BANDS_HZ[rate]
    required = ", ".join(str(k // 1000) for k in bands)
    captures = set()
    with args.compare_filters.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != ["frequency_hz", "baseline", "candidate"]:
            raise ValueError("Filter comparison needs frequency_hz,baseline,candidate")
        for row in reader:
            if None in row or any(not value or not value.strip() for value in row.values()):
                raise ValueError(f"Manifest row {reader.line_num} needs a frequency and two capture files")
            frequency = float(row["frequency_hz"])
            band = next((band for band in bands if abs(band - frequency) <= 250), None)
            if band is None or band in results:
                raise ValueError(f"Manifest row {reader.line_num} needs a distinct band from {required} kHz")
            pair = {}
            for trial in ("baseline", "candidate"):
                path = (args.compare_filters.parent / row[trial].strip()).resolve()
                if path in captures:
                    raise ValueError(f"Manifest row {reader.line_num} reuses a capture path")
                captures.add(path)
                pair[trial], rail_issues = measure_injection(path, frequency, args)
                issues.extend(f"{path.name}: {issue}" for issue in rail_issues)
            base_low, base_high = pair["baseline"]["transimpedance_bounds_ohm"]
            trial_low, trial_high = pair["candidate"]["transimpedance_bounds_ohm"]
            lower = trial_low / base_high
            upper = trial_high / base_low if base_low > 0 else None
            if band == 40_000 and lower < args.min_carrier_retention:
                issues.append(f"{frequency:g} Hz: carrier retention is below the limit including peak measurement error")
            if band != 40_000 and (upper is None or upper > 10 ** (-args.min_alias_reduction_db / 20)):
                issues.append(f"{frequency:g} Hz: interference reduction is unverified at the requested limit")
            ratios_db = [20 * log10(ratio) if ratio else None for ratio in (lower, upper)]
            results[band] = {"frequency_hz": frequency, **pair, "candidate_to_baseline_bounds": [lower, upper],
                             "candidate_to_baseline_bounds_db": ratios_db}
    if results.keys() != set(bands):
        raise ValueError(f"Filter comparison needs all three bands: {required} kHz")
    return {"sample_rate_ksps": rate, "comparison": list(results.values()), "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dark", type=Path, nargs="?")
    parser.add_argument("lit", type=Path, nargs="?")
    parser.add_argument("--carrier-hz", type=float, default=40_000,
                        help="Measured LED carrier frequency from the same bench setting")
    parser.add_argument("--trigger-screen", action="store_true",
                        help="Report 1 ms 10/40 kHz projections without changing the raw acceptance limits")
    parser.add_argument("--alias-screen", action="store_true",
                        help="Compare a single 8 MS/s scope trace at virtual 100, 150 and 160 kS/s")
    parser.add_argument("--recovery", type=Path, help="Capture with beacon on and an independent glare source turned off")
    parser.add_argument("--recovery-limit-ms", type=float, default=20.0,
                        help="Bench limit for the end of the first healthy window after glare removal")
    parser.add_argument("--compare-filters", type=Path, help="Manifest of paired PCB2 sine-injection captures")
    parser.add_argument("--compare-rate", type=int, choices=tuple(COMPARISON_BANDS_HZ),
                        help="Filter comparison rate in kS/s, default 160")
    parser.add_argument("--injection-resistor-ohm", type=float, help="Same measured resistor for all paired captures")
    parser.add_argument("--adc-peak-error-v", type=float, help="Absolute uncertainty in the fitted ADC peak")
    parser.add_argument("--injection-peak-error-v", type=float, help="Absolute uncertainty in the fitted injection peak")
    parser.add_argument("--min-carrier-retention", type=float, help="Required candidate/baseline 40 kHz gain fraction")
    parser.add_argument("--min-alias-reduction-db", type=float, help="Required reduction at both first image frequencies")
    args = parser.parse_args()
    comparison_options = (args.injection_resistor_ohm, args.adc_peak_error_v, args.injection_peak_error_v,
                          args.min_carrier_retention, args.min_alias_reduction_db)
    if args.compare_filters:
        if (args.dark or args.lit or args.recovery or args.trigger_screen or args.alias_screen or
                args.carrier_hz != 40_000 or args.recovery_limit_ms != 20.0):
            parser.error("Filter comparison uses its own captures and limits")
        if not all(value is not None and isfinite(value) and value > 0 for value in comparison_options):
            parser.error("Filter comparison needs a positive resistor, both peak errors, and both comparison limits")
        if args.min_carrier_retention > 1 or args.min_alias_reduction_db > 120:
            parser.error("Use a carrier retention fraction of at most 1 and alias reduction of at most 120 dB")
        try:
            report = compare_filters(args)
        except (OSError, ValueError, csv.Error) as error:
            parser.error(str(error))
        print(json.dumps(report, indent=2, allow_nan=False))
        return int(bool(report["issues"]))
    if args.dark is None or args.lit is None or args.compare_rate or any(value is not None for value in comparison_options):
        parser.error("Supply dark and lit captures, or select --compare-filters with its measurement arguments")
    if not 39_750 <= args.carrier_hz <= 40_250:
        parser.error("Use a measured carrier between 39750 and 40250 Hz for this screen")
    if not isfinite(args.recovery_limit_ms) or args.recovery_limit_ms < 1000 * WINDOW_CYCLES / args.carrier_hz:
        parser.error("The recovery limit must be finite and at least one full carrier window")
    report = {"carrier_hz": args.carrier_hz}
    try:
        dark = measure(args.dark, args.carrier_hz, args.trigger_screen, args.alias_screen)
        lit = measure(args.lit, args.carrier_hz, args.trigger_screen, args.alias_screen)
        issues = assess(dark, lit)
        if args.alias_screen:
            for label, reading in (("dark", dark), ("lit", lit)):
                for rate, bands in reading["alias_screen"]["suspect_khz_by_ksps"].items():
                    if bands:
                        issues.append(f"{label}: {bands} kHz may alias to 40 kHz at {rate} kS/s; review before weak detection")
        report.update(dark=dark, lit=lit)
        if args.recovery is not None:
            recovery, recovery_issues = assess_recovery(args.recovery, args.carrier_hz, lit, args.recovery_limit_ms)
            report["recovery"] = recovery
            issues.extend(recovery_issues)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps({**report, "issues": issues}, indent=2, allow_nan=False))
    return int(bool(issues))


if __name__ == "__main__":
    raise SystemExit(main())
