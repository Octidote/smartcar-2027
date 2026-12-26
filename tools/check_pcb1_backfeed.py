"""Screen an isolated PCB1 input adapter for backfeed before a power-loss test."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace


DRIVE = 'adapter_supply_v'
BOARD_NODES = ('jack_v', 'logic_5v_v', 'logic_3v3_v', 'run_req_v', 'permit_v', 'heartbeat_v')
CHANNELS = (DRIVE, *BOARD_NODES)
REQUEST_GATE, PERMIT_GATE, HEARTBEAT_GATE = GATES = ('run_gate_v', 'permit_gate_v', 'heartbeat_gate_v')
# The AO3400A's minimum threshold is 0.65 V and its on-resistance is specified at 2.5 V.
GATE_LOW_V, GATE_HIGH_V = 0.40, 2.50
HEARTBEAT_HALF_PERIOD_MS, HEARTBEAT_TOLERANCE_MS = 5.0, 0.5


def verify_controls(data, times, start, args, issues):
    error = args.voltage_error_v
    expected = {'released': (0, 0, 0), 'held-low': (1, 1, 1), 'heartbeat': (0, 0, None)}[args.mode]
    result = {'mode': args.mode, 'gate_ranges_v': {}}
    for name, state in zip(GATES, expected, strict=True):
        waveform = data[name][start:]
        bounds = [min(waveform) - error, max(waveform) + error]
        result['gate_ranges_v'][name] = bounds
        if (state == 0 and bounds[1] > GATE_LOW_V) or (state == 1 and bounds[0] < GATE_HIGH_V):
            issues.append(f'{name} did not maintain the commanded gate level')

    if args.mode == 'heartbeat':
        edges = []
        last_state = last_sample = None
        for index in range(start, len(times)):
            value = data[HEARTBEAT_GATE][index]
            state = 0 if value + error <= GATE_LOW_V else 1 if value - error >= GATE_HIGH_V else None
            if state is None:
                continue
            if last_state is not None and state != last_state:
                edges.append((times[last_sample], times[index]))
            last_state, last_sample = state, index
        intervals = [[(b[0] - a[1]) * 1000, (b[1] - a[0]) * 1000] for a, b in zip(edges, edges[1:])]
        result['half_period_bounds_ms'] = intervals
        minimum = HEARTBEAT_HALF_PERIOD_MS - HEARTBEAT_TOLERANCE_MS
        maximum = HEARTBEAT_HALF_PERIOD_MS + HEARTBEAT_TOLERANCE_MS
        if len(intervals) < 8:
            issues.append('Record at least four complete heartbeat cycles while the adapter is powered')
        if edges and max(edges[0][1] - times[start], times[-1] - edges[-1][0]) * 1000 > maximum + 1e-8:
            issues.append('Heartbeat did not continue across the powered capture')
        if any(low < minimum - 1e-8 or high > maximum + 1e-8 for low, high in intervals):
            issues.append('Heartbeat gate pulse widths do not verify the 100 Hz, 50% duty stimulus')
    return result


def assess(data, times, args):
    error = args.voltage_error_v
    board_upper = {name: max(map(abs, data[name])) + error for name in BOARD_NODES}
    first_adapter_on = next((i for i, voltage in enumerate(data[DRIVE])
                             if voltage - error >= args.adapter_min_v), None)
    issues = []
    if abs(data[DRIVE][0]) + error > args.off_max_v:
        issues.append('Capture must start before the adapter is powered')
    for name, value in board_upper.items():
        if value > args.off_max_v:
            issues.append(f'{name} rose above the unpowered threshold')
    gap_us = max(b - a for a, b in zip(times, times[1:])) * 1e6
    if gap_us > args.max_sample_us + 1e-8:
        issues.append('Capture exceeds the configured sample interval')
    held_ms = 0.0
    control = None
    if first_adapter_on is None:
        issues.append('Capture does not show the adapter supply reaching its test voltage')
    else:
        held_ms = (times[-1] - times[first_adapter_on]) * 1000
        if held_ms + 1e-8 < args.hold_ms:
            issues.append('Powered adapter was observed for too short a time')
        if min(data[DRIVE][first_adapter_on:]) - error < args.adapter_min_v:
            issues.append('Adapter supply did not stay above its test voltage')
        if args.mode is not None:
            control = verify_controls(data, times, first_adapter_on, args, issues)
    return {'adapter_on_s': times[first_adapter_on] if first_adapter_on is not None else None,
            'powered_hold_ms': held_ms, 'max_sample_interval_us': gap_us,
            'unpowered_node_absolute_upper_v': board_upper, 'gate_stimulus': control, 'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--adapter-min-v', type=float, required=True)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--max-sample-us', type=float, required=True)
    parser.add_argument('--off-max-v', type=float, default=0.25)
    parser.add_argument('--hold-ms', type=float, default=50.0)
    parser.add_argument('--mode', choices=('released', 'held-low', 'heartbeat'),
                        help='Require measured gates and verify the requested open-drain stimulus')
    args = parser.parse_args()
    if (not all(isfinite(value) and value > 0 for value in (args.hold_ms, args.max_sample_us)) or
            not 0 < args.voltage_error_v < args.off_max_v <= 0.3 or
            not args.off_max_v < args.adapter_min_v < float('inf') or args.max_sample_us >= args.hold_ms * 1000):
        parser.error('Use finite voltage thresholds and a sample interval shorter than the observation hold')
    try:
        channels = (*CHANNELS, *GATES) if args.mode else CHANNELS
        data, times = read_trace(args.capture, channels, with_timestamps=True)
        if data.keys() != set(channels):
            raise ValueError(f'Capture needs time_s, {", ".join(channels)}')
        report = assess(data, times, args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
