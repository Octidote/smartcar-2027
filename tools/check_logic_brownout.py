"""Verify two nSLEEP inputs across a measured PCB1 brownout and recovery."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace


LOGIC = 'logic_3v3_v'
POWER = 'driver_v'
DUAL_VM = ('driver_left_v', 'driver_right_v')
ENABLES = ('sleep_left_v', 'sleep_right_v')
SIGNALS = (LOGIC, POWER, *ENABLES)
LATCH_SIGNALS = ('fault_n_v', 'armed_q_v', 'run_req_v')
ARM_CLOCK = 'arm_clk_v'
ARM_CLOCK_SCREEN_V = .55  # Below 0.35 × 1.65 V, the lowest specified clock low limit.


def first_after(values, offset, predicate):
    return next((index for index in range(offset, len(values)) if predicate(values[index])), None)


def logic_off_interval(times, data, args, start, stop):
    """Find the longest sampled discharge interval with both driver inputs low."""
    signals = {LOGIC: args.off_max_v, **dict.fromkeys(ENABLES, args.sleep_low_v)}
    if args.fault_reference:
        signals.update(fault_n_v=.8, armed_q_v=.8)
    first = None
    best = None
    for index in range(start, stop):
        if any(abs(data[name][index]) + args.voltage_error_v > limit for name, limit in signals.items()):
            first = None
            continue
        if first is None:
            first = index
        span = times[index] - times[first]
        if best is None or span > best[0]:
            best = (span, times[first], times[index])
    return {'off_max_v': args.off_max_v, 'required_ms': args.off_hold_ms,
            'observed_ms': 0.0 if best is None else 1000 * best[0],
            'interval_s': None if best is None else [best[1], best[2]]}


def assess(times, data, args):
    error = args.voltage_error_v
    logic = data[LOGIC]
    if logic[0] - error < args.recovered_v or any(data[key][0] - error < 1.5 for key in ENABLES):
        raise ValueError('Start with a healthy logic rail and both nSLEEP inputs demonstrably high')

    # Bound the onset by the last definitely-above sample and the first definitely-below sample.
    shutdown = first_after(logic, 1, lambda value: value + error < args.trip_v)
    if shutdown is None:
        raise ValueError('Capture does not show the PCB1 logic rail crossing below the configured trip level')
    last_above = max(i for i in range(shutdown) if logic[i] - error >= args.trip_v)
    recovered = first_after(logic, shutdown + 1, lambda value: value - error >= args.recovered_v)

    issues = []
    driver_channels = DUAL_VM if args.dual_vm else (POWER,)
    driver_bounds = {name: [min(data[name]) - error, max(data[name]) + error] for name in driver_channels}
    for name, (lower, upper) in driver_bounds.items():
        if lower < args.driver_min_v:
            issues.append(f'{name} fell below its test floor, so it did not stay powered through the test')
        if upper > 37:
            issues.append(f'{name} exceeded the DRV8874 37 V recommended supply ceiling')
    if recovered is None:
        issues.append('Capture does not show the logic rail recovering')
    hold_ms = (times[-1] - times[recovered]) * 1000 if recovered is not None else None
    if recovered is not None and min(logic[recovered:]) - error < args.recovered_v:
        issues.append('Logic rail did not stay above the configured recovery level')
    if hold_ms is not None and hold_ms < args.hold_ms:
        issues.append('Post-recovery observation was too short')
    max_sample_us = max(b - a for a, b in zip(times, times[1:])) * 1e6
    if max_sample_us > args.max_sample_us + 1e-8:
        issues.append('Capture sampling interval exceeded the configured limit')
    if args.require_arm_clock and max(data[ARM_CLOCK]) + error > ARM_CLOCK_SCREEN_V:
        issues.append('ARM_CLK exceeded the low-level screening ceiling')

    timing_start, timing_end = last_above, shutdown
    latch = None
    if args.fault_reference:
        fault, armed, request = (data[key] for key in LATCH_SIGNALS)
        if min(fault[0], armed[0], request[0]) - error < 2.0:
            raise ValueError('Start with FAULT_N, ARMED_Q and RUN_REQ all high')
        timing_end = first_after(fault, 1, lambda value: value + error <= .8)
        if timing_end is None:
            raise ValueError('The measured FAULT_N signal never reached a guaranteed low')
        timing_start = max(i for i in range(timing_end) if fault[i] - error >= 2.0)
        if recovered is not None and timing_end >= recovered:
            issues.append('FAULT_N did not assert before logic power recovered')
        request_windows = [(0, timing_start + 1)]
        if min(armed[:timing_start + 1]) - error < 2.0:
            issues.append('ARMED_Q was not continuously high up to the FAULT_N timing window')
        armed_low = first_after(armed, timing_start, lambda value: value + error <= .8)
        armed_delay = (times[armed_low] - times[timing_start]) * 1000 if armed_low is not None else None
        if armed_low is None or (recovered is not None and armed_low >= recovered):
            issues.append('ARMED_Q did not clear before logic recovery')
        else:
            if armed_delay > args.limit_ms:
                issues.append('ARMED_Q clear missed the configured limit')
            if max(armed[armed_low:]) + error > .8:
                issues.append('ARMED_Q left the guaranteed low region after losing readiness')
        released = first_after(fault, recovered, lambda value: value - error >= 2.0) if recovered is not None else None
        release_hold = (times[-1] - times[released]) * 1000 if released is not None else None
        if released is not None:
            request_windows.append((recovered if args.off_max_v is not None else released, len(times)))
        if any(min(request[start:end]) - error < 2.0 for start, end in request_windows):
            issues.append('RUN_REQ was not held high before the fault and after its release')
        if released is None or release_hold + 1e-8 < args.hold_ms:
            issues.append('Need the full observation hold after FAULT_N releases while logic is powered')
        elif min(fault[released:]) - error < 2.0:
            issues.append('FAULT_N did not stay released during the recovery hold')
        latch = {'fault_transition_s': [times[timing_start], times[timing_end]],
                 'logic_v_at_fault_transition_samples': [logic[timing_start], logic[timing_end]],
                 'armed_clear_seen': armed_low is not None, 'armed_clear_upper_ms': armed_delay,
                 'fault_release_observation_ms': release_hold}
        if args.require_arm_clock:
            latch['arm_clock_upper_v'] = max(data[ARM_CLOCK]) + error

    enables = {}
    for key in ENABLES:
        trace = data[key]
        # The allowed low level is measured at nSLEEP, independently of the collapsing PCB1 rail.
        if min(trace[:timing_start + 1]) - error < 1.5:
            issues.append(f'{key} was not continuously high up to the cutoff timing window')
        off = first_after(trace, 1, lambda value: value + error <= args.sleep_low_v)
        delay = None if off is None else max(0.0, (times[off] - times[timing_start]) * 1000)
        if off is None:
            issues.append(f'{key} never reached a guaranteed low level')
        else:
            if off < timing_start:
                issues.append(f'{key} went low before the timing window; repeat with a faster rail fall or record FAULT_N')
            if delay > args.limit_ms:
                issues.append(f'{key} cutoff missed the configured limit')
            if recovered is not None and off >= recovered:
                issues.append(f'{key} did not reach low while the logic rail was down')
            if max(trace[off:]) + error > args.sleep_low_v:
                issues.append(f'{key} left the guaranteed low region after cutoff')
        enables[key] = {'cutoff_upper_ms': delay,
                        'max_voltage_after_cutoff_v': max(trace[off:]) + error if off is not None else None}
    discharge = None
    if args.off_max_v is not None:
        discharge = logic_off_interval(times, data, args, shutdown, recovered if recovered is not None else len(times))
        if discharge['observed_ms'] + 1e-8 < args.off_hold_ms:
            issues.append('Capture did not show a sustained logic discharge with the monitored outputs low')
    return {'samples': len(times), 'max_sample_interval_us': max_sample_us, 'logic_min_v': min(logic),
            'driver_lower_v': min(bounds[0] for bounds in driver_bounds.values()),
            'driver_voltage_bounds_v': driver_bounds, 'observed_after_recovery_ms': hold_ms,
            **({'logic_discharge': discharge} if discharge is not None else {}),
            **({'fault_reference': latch} if latch is not None else {}),
            'enables': enables, 'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--trip-v', type=float, default=3.07, help='Target logic-rail crossing for the timing measurement')
    parser.add_argument('--recovered-v', type=float, default=3.2)
    parser.add_argument('--driver-min-v', type=float, required=True)
    parser.add_argument('--dual-vm', action='store_true', help='Measure VM at both DRV8874 chips')
    parser.add_argument('--sleep-low-v', type=float, default=0.8)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--limit-ms', type=float, default=1.)
    parser.add_argument('--hold-ms', type=float, default=50.)
    parser.add_argument('--max-sample-us', type=float, required=True)
    parser.add_argument('--fault-reference', action='store_true', help='Time from FAULT_N and verify powered latch recovery')
    parser.add_argument('--require-arm-clock', action='store_true',
                        help='Require arm_clk_v to show no preparation edge throughout a fault-reference test')
    parser.add_argument('--off-max-v', type=float, help='Prove a sustained logic discharge below this voltage')
    parser.add_argument('--off-hold-ms', type=float, default=5., help='Minimum discharge plateau with the outputs low')
    args = parser.parse_args()
    if args.require_arm_clock and not args.fault_reference:
        parser.error('--require-arm-clock needs --fault-reference')
    if (not all(isfinite(value) and value > 0 for name, value in vars(args).items()
                if name not in ('capture', 'fault_reference', 'require_arm_clock', 'dual_vm', 'off_max_v')) or
            not 0 < args.trip_v < args.recovered_v or not 5 <= args.driver_min_v <= 37 or args.sleep_low_v > .8):
        parser.error('Use positive finite limits, an ordered logic recovery level and a 5–37 V driver floor')
    if args.off_max_v is not None and (not args.voltage_error_v < args.off_max_v <= .3 or
                                       args.off_hold_ms * 1000 <= args.max_sample_us):
        parser.error('Use a discharge threshold above measurement error and at most 0.30 V, with a resolvable hold')
    try:
        channels = (LOGIC, *DUAL_VM, *ENABLES) if args.dual_vm else SIGNALS
        if args.fault_reference:
            channels = (*channels, *LATCH_SIGNALS)
        if args.require_arm_clock:
            channels = (*channels, ARM_CLOCK)
        data, times = read_trace(args.capture, channels, with_timestamps=True)
        if any(key not in data for key in channels):
            raise ValueError(f'Capture needs {", ".join(channels)}')
        report = assess(times, data, args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
