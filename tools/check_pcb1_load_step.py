"""Screen external load steps on the PCB1 logic rails before connecting PCB3."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace


RAILS = {'logic_5v_v': (4.75, 5.25), 'logic_3v3_v': (3.135, 3.465)}
CHANNELS = ('logic_vin_v', *RAILS, 'fault_n_v', 'load_ma')


def coverage(times, start, stop):
    return (times[stop - 1] - times[start]) * 1000 if stop - start > 1 else 0.0


def assess(data, times, args):
    error = args.voltage_error_v
    current_error = args.current_error_ma
    current = data['load_ma']
    low = [value + current_error <= args.off_max_ma for value in current]
    high = [value - current_error >= args.on_min_ma for value in current]
    if not low[0] or not low[-1] or not any(high):
        raise ValueError('Capture needs baseline, an assured loaded interval and a return to the baseline')
    first = high.index(True)
    last = len(high) - 1 - high[::-1].index(True)
    pre = next(i for i, state in enumerate(low) if not state)
    post = len(low) - next(i for i, state in enumerate(reversed(low)) if not state)
    if not all(high[first:last + 1]) or any(low[pre:post]):
        raise ValueError('Use one continuous load step, with no current dropout or intermediate baseline')

    issues = []
    sample_us = max(b - a for a, b in zip(times, times[1:])) * 1e6
    if sample_us > args.max_sample_us + 1e-8:
        issues.append('Sample interval exceeds the configured limit')
    durations = {'before': coverage(times, 0, pre), 'loaded': coverage(times, first, last + 1),
                 'after': coverage(times, post, len(times))}
    for period, minimum in (('before', args.quiet_ms), ('loaded', args.loaded_ms), ('after', args.quiet_ms)):
        if durations[period] + 1e-8 < minimum:
            issues.append(f'The {period} interval is too short')
    if min(data['logic_vin_v']) - error < args.vin_min_v:
        issues.append('The protected input voltage fell below the configured floor')
    if max(current) + current_error > args.on_max_ma:
        issues.append('External current exceeded the configured load ceiling')
    if min(data['fault_n_v']) - error < 2:
        issues.append('FAULT_N did not stay high through the load and its release')

    rails = {}
    for name, (minimum, maximum) in RAILS.items():
        values = data[name]
        periods = {}
        for stage, start, end in (('before', 0, pre), ('step_and_release', pre, post), ('after', post, len(times))):
            lower = min(range(start, end), key=values.__getitem__)
            upper = max(range(start, end), key=values.__getitem__)
            observed = [values[lower] - error, values[upper] + error]
            periods[stage] = {'range_v': observed, 'minimum_s': times[lower], 'maximum_s': times[upper]}
            if not minimum <= observed[0] <= observed[1] <= maximum:
                issues.append(f'{name} exceeded its voltage window in {stage}')
        rails[name] = periods
    return {'max_sample_interval_us': sample_us, 'durations_ms': durations,
            'loaded_current_lower_ma': min(current[first:last + 1]) - current_error,
            'peak_external_current_upper_ma': max(current) + current_error,
            'protected_vin_lower_v': min(data['logic_vin_v']) - error,
            'fault_n_lower_v': min(data['fault_n_v']) - error, 'rails': rails, 'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--current-error-ma', type=float, required=True)
    parser.add_argument('--off-max-ma', type=float, required=True)
    parser.add_argument('--on-min-ma', type=float, required=True)
    parser.add_argument('--on-max-ma', type=float, required=True)
    parser.add_argument('--vin-min-v', type=float, required=True)
    parser.add_argument('--quiet-ms', type=float, default=5.)
    parser.add_argument('--loaded-ms', type=float, default=20.)
    parser.add_argument('--max-sample-us', type=float, required=True)
    args = parser.parse_args()
    if (not all(isfinite(value) and value > 0 for key, value in vars(args).items() if key != 'csv') or
            not args.current_error_ma < args.off_max_ma < args.on_min_ma < args.on_max_ma or
            args.voltage_error_v >= .15 or min(args.quiet_ms, args.loaded_ms) * 1000 <= args.max_sample_us):
        parser.error('Use ordered positive current limits and sample faster than both observation windows')
    try:
        data, times = read_trace(args.csv, CHANNELS, with_timestamps=True)
        if data.keys() != set(CHANNELS):
            raise ValueError(f'Capture needs time_s,{",".join(CHANNELS)}')
        report = assess(data, times, args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
