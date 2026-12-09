"""Check a current-limited reverse-input hold and a separate forward startup."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace
from check_pcb1_hotplug import CHANNELS, RAILS


AFTER_DIODE = ('logic_vin_v', *RAILS)


def assess(reverse, forward, args):
    data, times = reverse
    recovered, recovery_times = forward
    if max(abs(values[0]) for key, values in data.items() if key != 'input_i_a') + args.voltage_error_v > args.off_max_v:
        raise ValueError('Start the reverse capture with PCB1 discharged and unpowered')
    if max(abs(values[0]) for key, values in recovered.items() if key != 'input_i_a') + args.voltage_error_v > args.off_max_v:
        raise ValueError('Start the forward recovery capture with PCB1 discharged and unpowered')
    error = args.voltage_error_v
    issues = []
    intervals = {}
    for label, signals, time, sign, minimum in (
            ('reverse', data, times, -1, args.reverse_min_v),
            ('forward', recovered, recovery_times, 1, args.forward_min_v)):
        settled = next((i for i in range(1, len(time)) if all(
            sign * signals[name][i] - error >= minimum for name in ('jack_v', 'vbat_fused_v'))), None)
        if settled is None:
            raise ValueError(f'{label}: neither input connection nor F201 continuity has been demonstrated')
        span = (time[-1] - time[settled]) * 1000
        if span + 1e-8 < args.hold_ms:
            issues.append(f'{label}: held voltage was observed for too short a time')
        if any(min(sign * value for value in signals[name][settled:]) - error < minimum
               for name in ('jack_v', 'vbat_fused_v')):
            issues.append(f'{label}: input or the F201 downstream node did not remain at the test voltage')
        sample_us = max(b - a for a, b in zip(time, time[1:])) * 1e6
        if sample_us > args.max_sample_us + 1e-8:
            issues.append(f'{label}: capture exceeds the configured sample interval')
        if any(min(sign * value for value in signals[name]) < -args.off_max_v + error
               for name in ('jack_v', 'vbat_fused_v')):
            issues.append(f'{label}: unexpected polarity occurred during the capture')
        intervals[label] = {'settled_index': settled, 'hold_ms': span, 'max_sample_interval_us': sample_us}

    reverse_voltage = {name: max(abs(value) for value in data[name]) + error for name in AFTER_DIODE}
    for name, upper in reverse_voltage.items():
        if upper > args.off_max_v:
            issues.append(f'reverse: {name} did not stay near zero')
    reverse_peak_ma = 1000 * max(abs(value) for value in data['input_i_a']) + args.current_error_ma
    held = intervals['reverse']['settled_index']
    reverse_held_ma = 1000 * max(abs(value) for value in data['input_i_a'][held:]) + args.current_error_ma
    if reverse_peak_ma > args.reverse_peak_ma or reverse_held_ma > args.reverse_hold_ma:
        issues.append('reverse: input current exceeded the peak or held limit')

    in_range = [all(lower + error <= recovered[name][i] <= upper - error for name, (lower, upper) in RAILS.items())
                for i in range(len(recovery_times))]
    regulation = max((i for i, valid in enumerate(in_range) if not valid), default=-1) + 1
    regulated_ms = (recovery_times[-1] - recovery_times[regulation]) * 1000 if regulation < len(recovery_times) else 0.
    if regulated_ms + 1e-8 < args.hold_ms:
        issues.append('forward: no full observation window with both outputs in regulation')
    if any(max(recovered[name]) + error > high for name, (_, high) in RAILS.items()):
        issues.append('forward: a logic output exceeded its upper voltage limit')
    return {'reverse': {**intervals['reverse'], 'protected_nodes_absolute_upper_v': reverse_voltage,
                        'peak_current_upper_ma': reverse_peak_ma, 'held_current_upper_ma': reverse_held_ma},
            'forward': {**intervals['forward'], 'regulated_hold_ms': regulated_ms}, 'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reverse', type=Path)
    parser.add_argument('forward', type=Path)
    parser.add_argument('--reverse-min-v', type=float, required=True)
    parser.add_argument('--forward-min-v', type=float, required=True)
    parser.add_argument('--reverse-hold-ma', type=float, required=True)
    parser.add_argument('--reverse-peak-ma', type=float, required=True)
    parser.add_argument('--current-error-ma', type=float, required=True)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--off-max-v', type=float, default=.25)
    parser.add_argument('--hold-ms', type=float, default=50.)
    parser.add_argument('--max-sample-us', type=float, required=True)
    args = parser.parse_args()
    if (not all(isfinite(v) and v > 0 for v in vars(args).values() if isinstance(v, float)) or
            not args.current_error_ma < args.reverse_hold_ma <= args.reverse_peak_ma or
            not args.voltage_error_v < args.off_max_v <= .3 or
            not args.off_max_v < args.reverse_min_v <= 12.6 or not 5 < args.forward_min_v <= 12.6 or
            args.max_sample_us >= 1000 * args.hold_ms):
        parser.error('Use positive staged current limits and valid 3S bench voltage and time bounds')
    try:
        if args.reverse.samefile(args.forward):
            raise ValueError('Provide two separate captures')
        reverse, forward = (read_trace(path, CHANNELS, with_timestamps=True) for path in (args.reverse, args.forward))
        if any(data.keys() != set(CHANNELS) for data, _ in (reverse, forward)):
            raise ValueError(f'Each capture needs time_s,{",".join(CHANNELS)}')
        report = assess(reverse, forward, args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
