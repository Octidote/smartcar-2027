"""Verify that a cold or slow power-up requires a new prepare edge and request."""

import argparse
import json
from math import isfinite
from pathlib import Path

from check_body_power import read_trace


LOGIC = 'logic_3v3_v'
PACK = 'pack_v'
FAULT, PERMIT, CLOCK, REQUEST, ARMED = 'fault_n_v', 'permit_v', 'arm_clk_v', 'run_req_v', 'armed_q_v'
ENABLES = ('drive_en_left_v', 'drive_en_right_v')
CHANNELS = (LOGIC, FAULT, PERMIT, CLOCK, REQUEST, ARMED, *ENABLES)


def first_level(values, start, threshold, high):
    return next((index for index in range(start, len(values))
                 if (values[index] >= threshold if high else values[index] <= threshold)), None)


def first_unconfirmed_low(values, times, stop, error):
    index = next((i for i, value in enumerate(values[:stop]) if value + error > .8), None)
    if index is None:
        return None
    return {'sample_s': times[index], 'voltage_v': values[index], 'voltage_upper_v': values[index] + error}


def measure_input_rise(data, times, error, minimum_ms, issues):
    pack = data[PACK]
    if pack[0] + error >= 9.0 or max(pack) - error < 11.0:
        raise ValueError('Record J1 from below 9 V until it reaches at least 11 V, including error')
    upper_possible = first_level(pack, 1, 11.0 - error, True)
    last_below_or_uncertain = max(index for index in range(upper_possible) if pack[index] < 9.0 + error)
    lower_confirmed = last_below_or_uncertain + 1
    rail_ready = first_level(data[LOGIC], 1, 3.2 + error, True)
    if rail_ready < lower_confirmed:
        issues.append('The logic rail was already up before J1 was confirmed above 9 V')
    # The 9 V crossing could be as late as its confirmed sample. The 11 V
    # crossing could be immediately after the last definitely lower sample.
    lower_bound_ms = max(0.0, (times[upper_possible - 1] - times[lower_confirmed]) * 1000)
    if lower_bound_ms + 1e-8 < minimum_ms:
        issues.append('The measured J1 input rise did not verify the required 9–11 V duration')
    return {'rise_9_to_11_v_lower_bound_ms': lower_bound_ms, 'required_minimum_ms': minimum_ms}


def preparation_edges(data, times, args, ready, low, high):
    clock, request = data[CLOCK], data[REQUEST]
    released = first_level(clock, ready + 1, low, False)
    if released is None:
        raise ValueError('Capture must show the initial preparation being released')
    first_release = released
    blocked_edge = None
    if args.press_with_request_high:
        blocked_edge = first_level(clock, released + 1, high, True)
        if blocked_edge is None:
            raise ValueError('Capture must show a preparation press while the initial RUN_REQ is still high')
        released = first_level(clock, blocked_edge + 1, low, False)
        if (released is None or min(clock[blocked_edge:released]) < high or
                (times[released - 1] - times[blocked_edge]) * 1000 + 1e-8 < args.hold_ms or
                min(request[ready:released + 1]) < high):
            raise ValueError('Hold the challenged preparation for the full duration, then release it with RUN_REQ still high')
    request_low = first_level(request, ready + 1, low, False)
    prepare_again = first_level(clock, released + 1, high, True)
    if request_low is None or prepare_again is None:
        raise ValueError('Capture needs a low RUN_REQ and a new preparation edge')
    clock_before = max(i for i in range(released, prepare_again) if clock[i] <= low)
    if request_low > clock_before or max(request[request_low:prepare_again + 1]) > low:
        raise ValueError('RUN_REQ must be demonstrably low before and throughout the first new preparation edge')
    return first_release, blocked_edge, request_low, clock_before, prepare_again


def assess(data, times, args):
    error = args.voltage_error_v
    low, high = .8 - error, 2.0 + error
    if data[LOGIC][0] + error > .3:
        raise ValueError('Start with PCB1 discharged below 0.3 V including measurement error')
    power = first_level(data[LOGIC], 1, 3.2 + error, True)
    if power is None:
        raise ValueError('Capture must show the logic rail reaching normal voltage')
    ready = first_level(data[FAULT], power, high, True)
    if ready is None or max(data[FAULT][:power]) > low:
        raise ValueError('Capture must show FAULT_N low during power-up and then released')
    if min(data[PERMIT][ready], data[REQUEST][ready], data[CLOCK][ready]) < high:
        raise ValueError('Keep permission, the initial request and the preparation clock high through fault release')
    old_prepare_released, blocked_edge, request_low, clock_before, prepare_again = preparation_edges(
        data, times, args, ready, low, high)
    request_again = first_level(data[REQUEST], prepare_again + 1, high, True)
    if request_again is None:
        raise ValueError('Capture needs a new drive request after preparation')
    if (min(data[PERMIT][ready:]) < high or min(data[REQUEST][ready:request_low]) < high or
            min(data[CLOCK][ready:old_prepare_released]) < high):
        raise ValueError('Keep permission, the initial request and the preparation clock high through fault release')
    issues = []
    gap_us = max(b - a for a, b in zip(times, times[1:])) * 1e6
    if gap_us > args.max_sample_us + 1e-8:
        issues.append('Sampling interval exceeds the configured limit')
    if min(data[FAULT][ready:]) < high or min(data[LOGIC][power:]) < 3.2 + error:
        issues.append('The logic rail and FAULT_N must remain healthy after release')
    if max(data[LOGIC]) + error > 3.465:
        issues.append('The logic rail exceeded its +5% voltage limit')
    if (min(data[CLOCK][power:ready + 1]) < high or min(data[REQUEST][power:ready + 1]) < high or
            min(data[PERMIT][power:ready + 1]) < high):
        issues.append('Held inputs must already be high before FAULT_N releases')
    if (times[min(request_low, old_prepare_released) - 1] - times[ready]) * 1000 + 1e-8 < args.hold_ms:
        issues.append('Observe the initial powered, held-input state for the full hold duration')
    request_before = max(i for i in range(request_low, request_again) if data[REQUEST][i] <= low)
    early = {ARMED: first_unconfirmed_low(data[ARMED], times, prepare_again, error)}
    if early[ARMED] is not None:
        issues.append('ARMED_Q was not confirmed low until the new preparation clock was high')
    armed_high = first_level(data[ARMED], prepare_again, high, True)
    if armed_high is None or armed_high > request_before:
        issues.append('The new preparation did not arm the board before the new request')
    elif (times[armed_high] - times[clock_before]) * 1000 > args.limit_ms or min(data[ARMED][armed_high:]) < high:
        issues.append('ARMED_Q was late or did not remain high')
    if min(data[REQUEST][request_again:]) < high:
        issues.append('The final request must stay high for the recovery check')
    if (times[-1] - times[request_again]) * 1000 + 1e-8 < args.hold_ms:
        issues.append('Observe the final request for the full hold duration')
    delays = {}
    for name in ENABLES:
        signal = data[name]
        early[name] = first_unconfirmed_low(signal, times, request_again, error)
        if early[name] is not None:
            issues.append(f'{name} was not confirmed low until the new drive request was high')
        enabled = first_level(signal, request_again, high, True)
        delay = None if enabled is None else 1000 * (times[enabled] - times[request_before])
        if delay is None or delay > args.limit_ms or min(signal[enabled:]) < high:
            issues.append(f'{name} did not assert in time and stay high after the new request')
        delays[name] = delay
    return {'max_sample_interval_us': gap_us, 'initial_fault_release_s': times[ready],
            **({'prepare_with_request_high_s': times[blocked_edge]} if blocked_edge is not None else {}),
            'new_prepare_s': times[prepare_again], 'new_request_s': times[request_again],
            'enable_delay_upper_ms': delays,
            'first_sample_not_confirmed_low': {name: sample for name, sample in early.items() if sample is not None},
            'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--voltage-error-v', type=float, required=True)
    parser.add_argument('--max-sample-us', type=float, required=True)
    parser.add_argument('--hold-ms', type=float, default=50.)
    parser.add_argument('--limit-ms', type=float, default=5.)
    parser.add_argument('--press-with-request-high', action='store_true',
                        help='Require an extra preparation press and release while the initial RUN_REQ is still high')
    parser.add_argument('--min-input-rise-ms', type=float,
                        help='Verify at least this long for the measured J1 input to rise from 9 to 11 V')
    args = parser.parse_args()
    if (not 0 < args.voltage_error_v < .3 or
            not all(isfinite(value) and value > 0 for value in (args.max_sample_us, args.hold_ms, args.limit_ms)) or
            args.limit_ms * 1000 <= args.max_sample_us):
        parser.error('Use positive finite limits and sample faster than the response deadline')
    try:
        channels = CHANNELS
        if args.min_input_rise_ms is not None:
            if not isfinite(args.min_input_rise_ms) or args.min_input_rise_ms <= args.max_sample_us / 1000:
                raise ValueError('The slow input rise duration must be finite and longer than the sampling limit')
            channels = (*channels, PACK)
        data, times = read_trace(args.csv, channels, with_timestamps=True)
        if data.keys() != set(channels):
            raise ValueError(f'Capture needs time_s, {", ".join(channels)}')
        report = assess(data, times, args)
        if args.min_input_rise_ms is not None:
            report['j1_input_rise'] = measure_input_rise(data, times, args.voltage_error_v,
                                                        args.min_input_rise_ms, report['issues'])
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
