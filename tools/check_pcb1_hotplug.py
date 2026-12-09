"""Check one cold PCB1 bench hot-plug waveform against supplied transient limits."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace


RAILS = {'logic_5v_v': (4.75, 5.25), 'logic_3v3_v': (3.135, 3.465)}
CHANNELS = ('jack_v', 'vbat_fused_v', 'logic_vin_v', *RAILS, 'input_i_a')


def assess(data, times, args):
    error = args.voltage_error_v
    first_energized = next((i for i, readings in enumerate(zip(*(data[key] for key in CHANNELS[:-1]), strict=True))
                            if max(map(abs, readings)) + error > .3), len(times))
    if first_energized < 2 or times[first_energized - 1] - times[0] + 1e-14 < args.pre_us * 1e-6:
        raise ValueError('Capture needs the configured unpowered interval with all PCB1 voltage channels below 0.3 V')
    contact = next((i for i, value in enumerate(data['jack_v']) if value - error >= args.contact_v), None)
    if contact is None or contact < 2:
        raise ValueError('Capture needs pre-contact samples and a measured input connection')
    gap_us = max(b - a for a, b in zip(times, times[1:])) * 1e6
    before_contact = max(i for i in range(contact) if data['jack_v'][i] + error < args.contact_v)
    issues = []
    if any(max(data[name][:before_contact + 1]) + error >= lower for name, (lower, _) in RAILS.items()):
        issues.append('An output could already be in regulation before the measured input connection')
    if gap_us > args.max_sample_us + 1e-8:
        issues.append('Sample interval exceeded the configured limit')
    peak_ranges = {}
    limit_by_channel = {'jack_v': args.jack_range_v, 'vbat_fused_v': args.fused_range_v,
                        'logic_vin_v': args.vin_range_v,
                        **{name: (-.3, limits[1]) for name, limits in RAILS.items()}}
    for name, bounds in limit_by_channel.items():
        values = data[name]
        low = min(range(len(times)), key=values.__getitem__)
        high = max(range(len(times)), key=values.__getitem__)
        observed = [values[low] - error, values[high] + error]
        peak_ranges[name] = {'range_v': observed, 'lower_at_s': times[low], 'upper_at_s': times[high]}
        if not bounds[0] <= observed[0] <= observed[1] <= bounds[1]:
            issues.append(f'{name} exceeded the configured transient range')

    current = data['input_i_a']
    peak = max(range(len(times)), key=current.__getitem__)
    current_upper = current[peak] + args.current_error_a
    if current_upper > args.peak_limit_a or min(current) - args.current_error_a < -args.reverse_limit_a:
        issues.append('Input current exceeded the forward peak or reverse current limit')
    if current[peak] - args.current_error_a <= max(abs(value) for value in current[:before_contact + 1]) + args.current_error_a:
        issues.append('The measured input current rise was not distinguishable from the baseline')

    # Find the final uninterrupted interval where both outputs were in regulation.
    last_bad = max((i for i in range(contact, len(times)) if any(
        not lower + error <= data[name][i] <= upper - error for name, (lower, upper) in RAILS.items())), default=contact-1)
    stable = last_bad + 1
    hold_ms = (times[-1] - times[stable]) * 1000 if stable < len(times) else 0.0
    startup_ms = (times[stable] - times[before_contact]) * 1000 if stable < len(times) else None
    if startup_ms is None or startup_ms > args.startup_limit_ms:
        issues.append('The two rails did not settle within the configured limit')
    if hold_ms + 1e-8 < args.hold_ms:
        issues.append('Insufficient observation after both outputs reached regulation')
    supply_floor = {'jack_v': args.hold_input_min_v or args.contact_v,
                    'vbat_fused_v': args.hold_input_min_v or args.contact_v,
                    'logic_vin_v': args.hold_vin_min_v}
    sustained_input = {}
    if stable < len(times):
        for name, floor in supply_floor.items():
            sustained_input[name] = min(data[name][stable:]) - error
            if sustained_input[name] < floor:
                issues.append(f'{name} did not sustain the configured voltage after the outputs settled')
    return {'contact_s': times[contact], 'max_sample_interval_us': gap_us, 'sampled_extrema': peak_ranges,
            'inrush_peak_upper_a': current_upper, 'inrush_peak_s': times[peak],
            'startup_upper_ms': startup_ms, 'regulated_hold_ms': hold_ms,
            'settled_input_lower_v': sustained_input, 'settled_input_floor_v': supply_floor, 'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--current-error-a', type=float, required=True)
    parser.add_argument('--contact-v', type=float, required=True)
    parser.add_argument('--jack-range-v', type=float, nargs=2, required=True)
    parser.add_argument('--fused-range-v', type=float, nargs=2, required=True)
    parser.add_argument('--vin-range-v', type=float, nargs=2, required=True)
    parser.add_argument('--peak-limit-a', type=float, required=True)
    parser.add_argument('--reverse-limit-a', type=float, required=True)
    parser.add_argument('--pre-us', type=float, required=True)
    parser.add_argument('--max-sample-us', type=float, required=True)
    parser.add_argument('--startup-limit-ms', type=float, required=True)
    parser.add_argument('--hold-ms', type=float, required=True)
    parser.add_argument('--hold-input-min-v', type=float,
                        help='Minimum settled J1 and post-F201 voltage; defaults to contact-v')
    parser.add_argument('--hold-vin-min-v', type=float, default=5.0,
                        help='Minimum settled voltage after D201 at TP201')
    args = parser.parse_args()
    if not all(isfinite(v) and v > 0 for v in vars(args).values() if isinstance(v, float)):
        parser.error('Use positive finite scalar limits')
    hold_input = args.hold_input_min_v or args.contact_v
    if not (args.voltage_error_v < .15 and .3 < args.contact_v <= hold_input <= 12.6 and
            hold_input < min(args.jack_range_v[1], args.fused_range_v[1]) and
            5.0 <= args.hold_vin_min_v < args.vin_range_v[1] and args.max_sample_us < args.pre_us and
            all(isfinite(low) and isfinite(high) and low < 0 < high
                for low, high in (args.jack_range_v, args.fused_range_v, args.vin_range_v)) and args.vin_range_v[1] <= 28):
        parser.error('Use ordered transient limits, VIN ceiling at most 28 V, and sample faster than the pre-contact window')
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
