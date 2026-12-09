"""Screen an isolated PCB1 input adapter for backfeed before a power-loss test."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace


DRIVE = 'adapter_supply_v'
BOARD_NODES = ('jack_v', 'logic_5v_v', 'logic_3v3_v', 'run_req_v', 'permit_v', 'heartbeat_v')
CHANNELS = (DRIVE, *BOARD_NODES)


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
    if first_adapter_on is None:
        issues.append('Capture does not show the adapter supply reaching its test voltage')
    else:
        held_ms = (times[-1] - times[first_adapter_on]) * 1000
        if held_ms + 1e-8 < args.hold_ms:
            issues.append('Powered adapter was observed for too short a time')
        if min(data[DRIVE][first_adapter_on:]) - error < args.adapter_min_v:
            issues.append('Adapter supply did not stay above its test voltage')
    return {'adapter_on_s': times[first_adapter_on] if first_adapter_on is not None else None,
            'powered_hold_ms': held_ms, 'max_sample_interval_us': gap_us,
            'unpowered_node_absolute_upper_v': board_upper, 'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--adapter-min-v', type=float, required=True)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--max-sample-us', type=float, required=True)
    parser.add_argument('--off-max-v', type=float, default=0.25)
    parser.add_argument('--hold-ms', type=float, default=50.0)
    args = parser.parse_args()
    if (not all(isfinite(value) and value > 0 for value in (args.hold_ms, args.max_sample_us)) or
            not 0 < args.voltage_error_v < args.off_max_v <= 0.3 or
            not args.off_max_v < args.adapter_min_v < float('inf') or args.max_sample_us >= args.hold_ms * 1000):
        parser.error('Use finite voltage thresholds and a sample interval shorter than the observation hold')
    try:
        data, times = read_trace(args.capture, CHANNELS, with_timestamps=True)
        if data.keys() != set(CHANNELS):
            raise ValueError(f'Capture needs time_s, {", ".join(CHANNELS)}')
        report = assess(data, times, args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
