"""Check a dual-driver cutoff capture, including whether the drive stays off."""

import argparse
import csv
from hashlib import file_digest
import json
from math import isclose, isfinite
from pathlib import Path

from check_body_power import read_trace


SIGNALS = ("trigger", "run_req", "drive_en_left", "drive_en_right")
LATCH_SIGNALS = ("armed_q", "arm_clk")
PWM_SIGNALS = ("pwm_left", "pwm_right")
SOFTWARE_TRIGGERS = ("power-good", "permission", "reset", "link-cut")
RESET_SIGNALS = ("heartbeat", "arm_clk")
WATCHDOG_RECOVERY_SIGNALS = ("fault_n", *LATCH_SIGNALS)
CURRENT_SIGNALS = ("motor_left_i_a", "motor_right_i_a")


def read_capture(path, prove_latch=False, check_pwm=False, check_reset=False, check_watchdog_recovery=False):
    signals = (*SIGNALS, *LATCH_SIGNALS) if prove_latch else SIGNALS
    if check_pwm:
        signals = (*signals, *PWM_SIGNALS)
    if check_reset:
        signals = (*signals, *RESET_SIGNALS)
    if check_watchdog_recovery:
        signals = (*signals, *WATCHDOG_RECOVERY_SIGNALS)
    return read_logic_samples(path, signals)


def read_logic_samples(path, signals):
    times = []
    levels = {signal: [] for signal in signals}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if not rows.fieldnames or not {"time_s", *signals}.issubset(rows.fieldnames):
            raise ValueError(f"CSV needs time_s, {', '.join(signals)}")
        if len(set(rows.fieldnames)) != len(rows.fieldnames):
            raise ValueError("CSV channel names must be unique")
        for row in rows:
            try:
                time = float(row["time_s"])
                states = [int(row[name]) for name in signals]
            except (ValueError, TypeError) as error:
                raise ValueError(f"Row {rows.line_num} has a missing or invalid sample") from error
            if not isfinite(time) or (times and time <= times[-1]) or not set(states) <= {0, 1}:
                raise ValueError(f"Row {rows.line_num} needs increasing time and 0/1 logic levels")
            times.append(time)
            for name, state in zip(signals, states, strict=True):
                levels[name].append(state)
    if len(times) < 3:
        raise ValueError("Capture needs at least three samples including a pre-trigger sample")
    return times, levels


def measure_latch(times, levels, event, last_off, limit_ms, hold_ms):
    armed = levels["armed_q"]
    trigger = levels["trigger"]
    arm_clk = levels["arm_clk"]
    issues = []
    armed_off = next((i for i, state in enumerate(armed) if not state), None)
    armed_delay = None
    if armed_off is None or armed_off < event:
        issues.append("ARMED_Q must be high before the trigger and must clear after it")
    else:
        armed_delay = 1000 * (times[armed_off] - times[event - 1])
        if armed_delay > limit_ms:
            issues.append("ARMED_Q clear upper bound exceeded the specified limit")
        if any(armed[armed_off:]):
            issues.append("ARMED_Q went high again without a new test session")

    if not all(levels["run_req"][event - 1:]):
        issues.append("RUN_REQ must stay high during fault injection and after release")
    if any(not old and new for old, new in zip(arm_clk[event - 1:], arm_clk[event:])):
        issues.append("A new ARM_CLK rising edge invalidates the latch test")

    recovered = next((i for i in range(event + 1, len(times)) if trigger[i]), None)
    recovered_hold = None
    if recovered is None:
        issues.append("Capture does not show the stop or fault input being released")
    else:
        if not all(trigger[recovered:]):
            issues.append("Stop or fault input fell again during the post-release check")
        if recovered <= max(last_off, armed_off if armed_off is not None else last_off):
            issues.append("Capture must show both drives and ARMED_Q low before fault release")
        recovered_hold = 1000 * (times[-1] - times[recovered])
        if recovered_hold < hold_ms:
            issues.append("Capture ended before the required time after fault release")
    return {"armed_clear_max_ms": armed_delay, "hold_after_release_ms": recovered_hold}, issues


def measure_rearm(times, levels, limit_ms, hold_ms):
    trigger, request, armed, clock = (levels[name] for name in ("trigger", "run_req", "armed_q", "arm_clk"))
    enables = [levels["drive_en_left"], levels["drive_en_right"]]
    falls = [i for i in range(1, len(times)) if trigger[i - 1] and not trigger[i]]
    if len(falls) != 1 or not trigger[0]:
        raise ValueError("Rearm capture needs one low fault pulse after a healthy start")
    fault = falls[0]
    release = next((i for i in range(fault + 1, len(times)) if trigger[i]), None)
    if release is None:
        raise ValueError("Rearm capture needs fault release")
    edges = [i for i in range(fault, len(times)) if not clock[i - 1] and clock[i]]
    if len(edges) != 2:
        raise ValueError("Rearm capture needs two preparation edges after the fault")
    denied, allowed = edges
    request_low = next((i for i in range(release + 1, len(times)) if not request[i]), None)
    if request_low is None:
        raise ValueError("Rearm capture needs RUN_REQ to go low after fault release")
    request_high = next((i for i in range(request_low + 1, len(times)) if request[i]), None)
    if request_high is None:
        raise ValueError("Rearm capture needs a new RUN_REQ after the second preparation edge")
    if not release < denied < request_low < allowed < request_high:
        raise ValueError("Order must be fault release, denied prepare, request low, allowed prepare, new request")
    report = measure(times[:denied], {name: values[:denied] for name, values in levels.items()},
                     "edge", limit_ms, hold_ms, prove_latch=True)
    issues = report["issues"]
    if 1000 * (times[request_low - 1] - times[denied]) < limit_ms:
        issues.append("Keep RUN_REQ high long enough to observe the denied preparation")
    if 1000 * (times[allowed - 1] - times[request_low]) < limit_ms:
        issues.append("Keep RUN_REQ low before the allowed preparation to prove there was no automatic rearm")
    if not all(request[fault - 1:request_low]) or not all(request[request_high:]):
        issues.append("RUN_REQ did not hold its intended level through the rearm sequence")
    if any(armed[denied:request_low]):
        issues.append("Preparation edge with RUN_REQ high incorrectly armed the drive")
    if any(armed[request_low:allowed]):
        issues.append("ARMED_Q rose after RUN_REQ fell and before a new preparation edge")
    armed_on = next((i for i in range(allowed, request_high) if armed[i]), None)
    if armed_on is None or not all(armed[armed_on:]):
        issues.append("The allowed edge must set and hold ARMED_Q before the new request")
    armed_set_ms = None if armed_on is None else 1000 * (times[armed_on] - times[allowed - 1])
    if armed_set_ms is not None and armed_set_ms > limit_ms:
        issues.append("ARMED_Q set upper bound exceeded the specified limit")
    enabled = {}
    for side, wave in zip(("left", "right"), enables, strict=True):
        if any(wave[denied:request_high]):
            issues.append(f"{side} drive enabled before the new request")
        on = next((i for i in range(request_high, len(times)) if wave[i]), None)
        enabled[side] = None if on is None else 1000 * (times[on] - times[request_high - 1])
        if on is None or not all(wave[on:]) or 1000 * (times[-1] - times[on]) < hold_ms:
            issues.append(f"{side} drive did not stay enabled for the required time after the new request")
        elif enabled[side] > limit_ms:
            issues.append(f"{side} re-enable upper bound exceeded the specified limit")
    report.update(max_sample_interval_ms=1000 * max(b - a for a, b in zip(times, times[1:])),
                  denied_edge_s=times[denied], allowed_edge_s=times[allowed],
                  armed_set_max_ms=armed_set_ms, reenable_max_ms=enabled)
    return report


def falling_edges(signal):
    return [i for i, (before, after) in enumerate(zip(signal, signal[1:]), 1) if before and not after]


def heartbeat_periods(times, falls):
    return [edge_interval_ms(times, a, b) for a, b in zip(falls, falls[1:])]


def edge_interval_ms(times, start, end):
    return {"min": 1000 * max(0.0, times[end - 1] - times[start]),
            "max": 1000 * (times[end] - times[start - 1])}


def valid_heartbeat_periods(periods, period_ms, tolerance_ms):
    return all(bounds["min"] >= period_ms - tolerance_ms and bounds["max"] <= period_ms + tolerance_ms
               for bounds in periods)


def measure_watchdog_heartbeat(times, heartbeat, event, off_indices, period_ms, tolerance_ms):
    preceding = [index for index in falling_edges(heartbeat) if index <= event]
    periods = heartbeat_periods(times, preceding[-4:]) if len(preceding) >= 4 else []
    issues = []
    if len(periods) != 3:
        issues.append("Record at least four falling heartbeats before watchdog cutoff")
    if not valid_heartbeat_periods(periods, period_ms, tolerance_ms):
        issues.append("Pre-cutoff falling heartbeat periods are outside the configured bounds")
    if not all(heartbeat[i] == 0 for i in range(event, max(off_indices) + 1)):
        issues.append("Hold the heartbeat low through both cutoff edges for this test")
    return {"last_three_period_bounds_ms": periods, "period_target_ms": period_ms}, issues


def measure_watchdog_recovery(times, levels, event, fault, last_off, args):
    fault_n = levels["fault_n"]
    heartbeat = levels["trigger"]
    latch, issues = measure_latch(times, {**levels, "trigger": fault_n}, fault, last_off,
                                  args.limit_ms, args.hold_ms)
    release = next((i for i in range(fault + 1, len(times)) if fault_n[i]), None)
    resumed = []
    if release is not None:
        if any(heartbeat[event:release + 1]):
            issues.append("Keep WDI low through FAULT_N release before resuming heartbeat")
        resumed = [i for i in falling_edges(heartbeat) if i > release]
    periods = heartbeat_periods(times, resumed)
    quiet_ms = 1000 * (times[-1] - times[resumed[0]]) if resumed else None
    if len(periods) < 3 or quiet_ms is None or quiet_ms + 1e-8 < args.hold_ms:
        issues.append("Record at least four resumed falling heartbeats and the full quiet hold after the first")
    if not valid_heartbeat_periods(periods, args.heartbeat_period_ms, args.heartbeat_tolerance_ms):
        issues.append("Resumed falling heartbeat periods are outside the configured bounds")
    if resumed and 1000 * (times[-1] - times[resumed[-1] - 1]) > args.heartbeat_period_ms + args.heartbeat_tolerance_ms + 1e-8:
        issues.append("Heartbeat did not continue through the end of the recovery capture")
    timeout_ms = edge_interval_ms(times, event, fault)
    fault_low_ms = edge_interval_ms(times, fault, release) if release is not None else None
    if args.watchdog_timing_ms is not None:
        timeout_min, timeout_max, reset_min, reset_max = args.watchdog_timing_ms
        if timeout_ms["min"] < timeout_min or timeout_ms["max"] > timeout_max:
            issues.append("WDI-to-FAULT_N timeout interval is outside the configured component window")
        if fault_low_ms is not None and (fault_low_ms["min"] < reset_min or fault_low_ms["max"] > reset_max):
            issues.append("FAULT_N low pulse interval is outside the configured watchdog reset window")
    return {**latch, "fault_asserted_s": times[fault],
            "fault_released_s": times[release] if release is not None else None,
            "watchdog_timeout_ms": timeout_ms, "fault_low_ms": fault_low_ms,
            "resumed_heartbeat_period_bounds_ms": periods, "hold_after_heartbeat_returns_ms": quiet_ms}, issues


def measure_reset_recovery(times, levels, hold_ms):
    reset, heartbeat, clock = (levels[name] for name in ("trigger", "heartbeat", "arm_clk"))
    fall = reset.index(0)
    release = next((i for i in range(fall + 1, len(times)) if reset[i]), None)
    issues = []
    if not any(heartbeat[i - 1] and not heartbeat[i] for i in range(1, fall)):
        issues.append("Capture needs a working heartbeat before reset")
    if any(not clock[i - 1] and clock[i] for i in range(fall, len(times))):
        issues.append("A new ARM_CLK rising edge invalidates the restart test")

    restart = None
    observed_hold_ms = None
    if release is not None:
        if not all(any(not level for level in levels[name][fall:release])
                   for name in ("run_req", "drive_en_left", "drive_en_right")):
            issues.append("RUN_REQ and both driver enables must go low before reset is released")
        falls = [i for i in range(release + 1, len(times)) if heartbeat[i - 1] and not heartbeat[i]]
        if len(falls) < 2:
            issues.append("Capture must show at least two falling heartbeats after reset release")
        else:
            restart = 1000 * (times[falls[0]] - times[release])
            observed_hold_ms = 1000 * (times[-1] - times[falls[1]])
            if observed_hold_ms < hold_ms:
                issues.append("Capture ended before the required hold time after heartbeat recovery")
    return {"first_returned_heartbeat_after_release_ms": restart,
            "quiet_hold_after_second_heartbeat_ms": observed_hold_ms}, issues


def measure(times, levels, source, limit_ms, hold_ms, prove_latch=False, check_pwm=False,
            max_low_pulse_ms=None, pwm_limit_ms=None, *, watchdog_event=None):
    enables = {side: levels[f"drive_en_{side}"] for side in ("left", "right")}
    if not all(wave[0] for wave in enables.values()):
        raise ValueError("Both enables must be high in the first sample")
    off = {side: next((i for i, state in enumerate(wave) if not state), None)
           for side, wave in enables.items()}
    if None in off.values():
        raise ValueError("Both enables must fall during the capture")
    first_off, last_off = min(off.values()), max(off.values())
    trigger_falls = falling_edges(levels["trigger"])
    if not trigger_falls or trigger_falls[0] > first_off:
        raise ValueError("No observed trigger falling edge before the first enable fell")
    event = trigger_falls[-1] if source == "watchdog" else trigger_falls[0]
    if watchdog_event is not None:
        event = watchdog_event
    if event > first_off:
        raise ValueError("Watchdog heartbeat has a later falling edge after the first cutoff")
    if source != "watchdog" and not all(levels["trigger"][:event]):
        raise ValueError("A falling-input test needs a continuously high trigger before the event")

    issues = []
    run_req_upper_ms = None
    pulse_ms = None
    hold_start = last_off
    request = levels["run_req"]
    if source in SOFTWARE_TRIGGERS:
        if not all(request[:event]):
            issues.append("RUN_REQ must be high before the trigger falls")
        req_off = next((i for i in range(event, len(request)) if not request[i]), None)
        if req_off is None:
            issues.append("RUN_REQ did not drop during the capture")
        else:
            run_req_upper_ms = 1000 * (times[req_off] - times[event - 1])
            if run_req_upper_ms > limit_ms:
                issues.append("RUN_REQ cutoff upper bound exceeded the specified limit")
            if any(request[req_off:]):
                issues.append("RUN_REQ went high again during the capture")
        recovered = next((i for i in range(event + 1, len(request)) if levels["trigger"][i]), None)
        if source == "link-cut":
            if recovered is not None:
                issues.append("Keep the link interruption asserted through the entire cutoff capture")
        elif recovered is None:
            issues.append("Capture does not show the trigger returning high")
        else:
            pulse_ms = {"min": 1000 * (times[recovered - 1] - times[event]),
                        "max": 1000 * (times[recovered] - times[event - 1])}
            if max_low_pulse_ms is not None and pulse_ms["max"] > max_low_pulse_ms:
                issues.append("Trigger low pulse upper bound exceeded the specified limit")
            if not all(levels["trigger"][recovered:]):
                issues.append("Trigger did not stay high after recovery")
        hold_start = max(last_off, recovered or event, req_off or event)
    elif not all(request[event - 1:last_off + 1]):
        issues.append("RUN_REQ did not remain high through both cutoff edges")
    cutoff_ms = {}
    for side, index in off.items():
        # The true edges fall between adjacent samples. Use the widest compatible interval.
        lower = 1000 * max(0.0, times[index - 1] - times[event])
        upper = 1000 * (times[index] - times[event - 1])
        cutoff_ms[side] = {"min": lower, "max": upper}
        if upper > limit_ms:
            issues.append(f"{side} cutoff upper bound exceeded the specified limit")
        if any(enables[side][index:]):
            issues.append(f"{side} enable went high again during the capture")
    observed_hold_ms = 1000 * (times[-1] - times[last_off])
    if observed_hold_ms < hold_ms:
        issues.append("Capture ended before the required time with both enables low")
    pwm_report = {}
    if check_pwm:
        pwm_limit_ms = limit_ms if pwm_limit_ms is None else pwm_limit_ms
        if not any(any(levels[name][:event]) for name in PWM_SIGNALS):
            issues.append("Capture must show at least one active PWM output before the trigger")
        for name in PWM_SIGNALS:
            last_high = next((i for i in range(len(times) - 1, event - 1, -1) if levels[name][i]), None)
            if last_high == len(times) - 1:
                issues.append(f"{name} remained high at the end of the capture")
                pwm_report[name] = None
                continue
            first_low_after = last_high + 1 if last_high is not None else event
            pwm_report[name] = 1000 * (times[first_low_after] - times[event - 1])
            if pwm_report[name] > pwm_limit_ms:
                issues.append(f"{name} cutoff upper bound exceeded the specified limit")
            hold_start = max(hold_start, first_low_after)
    if (check_pwm or source in SOFTWARE_TRIGGERS) and 1000 * (times[-1] - times[hold_start]) < hold_ms:
        issues.append("Capture ended before the required quiet time after cutoff and input recovery")
    latch = {}
    if prove_latch:
        latch, latch_issues = measure_latch(times, levels, event, last_off, limit_ms, hold_ms)
        issues.extend(latch_issues)
    return {
        "trigger": source,
        "max_sample_interval_ms": 1000 * max(b - a for a, b in zip(times, times[1:])),
        "cutoff_delay_ms": cutoff_ms,
        "cutoff_limit_ms": limit_ms,
        "observed_hold_ms": observed_hold_ms,
        **({"run_req_cutoff_max_ms": run_req_upper_ms, f"{source.replace('-', '_')}_low_pulse_ms": pulse_ms}
           if source in SOFTWARE_TRIGGERS else {}),
        **({"pwm_cutoff_max_ms": pwm_report, "pwm_cutoff_limit_ms": pwm_limit_ms} if check_pwm else {}),
        **latch,
        "issues": issues,
    }


def measure_loaded_current(path, times, levels, args):
    currents, analog_times = read_trace(path, CURRENT_SIGNALS, with_timestamps=True)
    if currents.keys() != set(CURRENT_SIGNALS) or analog_times != times:
        raise ValueError("Record both signed motor winding currents on the same rows as the cutoff signals")
    trigger = levels["trigger"]
    falls = [i for i in range(1, len(times)) if trigger[i - 1] and not trigger[i]]
    event = falls[-1] if args.trigger == "watchdog" else falls[0]
    error = args.current_error_a
    report, issues = {}, []
    for index, channel in enumerate(CURRENT_SIGNALS):
        pwm = levels[PWM_SIGNALS[index]]
        active = [i for i in range(event) if pwm[i]]
        if not active:
            issues.append(f"{channel} needs PWM activity before the trigger")
        bounds = [abs(value) + error for value in currents[channel]]
        peak_before = max((abs(currents[channel][i]) - error for i in active), default=0.0)
        if peak_before < args.loaded_min_a:
            issues.append(f"{channel} did not verify the test current during pre-trigger PWM")
        last_above = next((i for i in range(len(times) - 1, -1, -1) if bounds[i] > args.current_off_a), None)
        last_pwm = next((i for i in range(len(times) - 1, -1, -1) if pwm[i]), -1)
        cutoff = max(event, (last_above if last_above is not None else -1) + 1, last_pwm + 1)
        enable = levels[SIGNALS[index + 2]]
        disabled = next((i for i in range(len(times) - 1, -1, -1) if enable[i]), -1) + 1
        torque_evidence = max(cutoff, disabled)
        delay = low_from = tail = None
        if cutoff < len(times):
            low_from = times[cutoff]
            delay = (low_from - times[event - 1]) * 1000
        if torque_evidence < len(times):
            tail = (times[-1] - times[torque_evidence]) * 1000
        if delay is None or delay > args.current_limit_ms + 1e-8:
            issues.append(f"{channel} did not settle within the current cutoff deadline")
        if tail is None or tail + 1e-8 < args.hold_ms:
            issues.append(f"{channel} needs the full quiet observation after current decay and PWM cutoff")
        report[channel] = {"pretrigger_loaded_current_lower_a": max(0.0, peak_before),
                           "low_current_and_pwm_off_by_s": low_from, "cutoff_upper_ms": delay,
                           "all_cutoff_evidence_by_s": times[torque_evidence] if torque_evidence < len(times) else None,
                           "all_cutoff_evidence_interval_s": [times[torque_evidence - 1], times[torque_evidence]]
                           if torque_evidence < len(times) else None,
                           "observed_after_cutoff_ms": tail}
    return report, [times[event - 1], times[event]], issues


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--trigger", choices=("edge", "watchdog", *SOFTWARE_TRIGGERS), required=True,
                        help="Independent hardware, watchdog, power-good dropout, permission withdrawal, MCU reset or sustained link interruption")
    parser.add_argument("--limit-ms", type=float, required=True)
    parser.add_argument("--hold-ms", type=float, default=20.0)
    latch = parser.add_mutually_exclusive_group()
    latch.add_argument("--prove-latch", action="store_true",
                       help="For a low-active stop/fault input, verify ARMED_Q and both drivers stay low after release")
    latch.add_argument("--prove-rearm", action="store_true",
                       help="Also prove a denied prepare while RUN_REQ is high and an allowed rearm when low")
    parser.add_argument("--max-sample-us", type=float, help="Maximum gap between adjacent recorded samples")
    parser.add_argument("--check-pwm", action="store_true",
                        help="Also check sampled pwm_left and pwm_right for shutdown and late pulses")
    parser.add_argument("--pwm-limit-ms", type=float,
                        help="Separate PWM cutoff limit, defaults to the enable cutoff limit")
    parser.add_argument("--max-low-pulse-ms", type=float,
                        help="Maximum allowed upper bound on the captured power-good low injection pulse")
    parser.add_argument("--heartbeat-period-ms", type=float,
                        help="For watchdog tests, require three healthy periods before the final falling edge")
    parser.add_argument("--heartbeat-tolerance-ms", type=float, default=0.2)
    parser.add_argument("--prove-watchdog-recovery", action="store_true",
                        help="Verify FAULT_N release and restored WDI with the latch and both drives still off")
    parser.add_argument("--watchdog-timing-ms", nargs=4, type=float,
                        metavar=("TIMEOUT_MIN", "TIMEOUT_MAX", "RESET_MIN", "RESET_MAX"),
                        help="Check watchdog timeout and FAULT_N low duration against two measured timing windows")
    parser.add_argument("--check-current", action="store_true", help="Verify signed winding currents with both PWM traces")
    parser.add_argument("--current-error-a", type=float)
    parser.add_argument("--current-off-a", type=float, help="Bound on absolute residual winding current")
    parser.add_argument("--loaded-min-a", type=float, help="Minimum verified pre-trigger winding current on each side")
    parser.add_argument("--current-limit-ms", type=float, help="Deadline for winding current to settle after the trigger")
    args = parser.parse_args()
    if not all(isfinite(value) and value > 0 for value in (args.limit_ms, args.hold_ms)):
        parser.error("Cutoff limit and hold interval must be finite and positive")
    if (args.prove_latch or args.prove_rearm) and args.trigger != "edge":
        parser.error("Latch and rearm checks need a low-active stop or fault level (--trigger edge)")
    if args.prove_rearm and (args.check_pwm or args.max_sample_us is None):
        parser.error("--prove-rearm needs --max-sample-us and checks the independent hardware latch")
    if args.trigger == "reset" and (args.max_sample_us is None or not args.check_pwm):
        parser.error("Reset recovery needs --check-pwm and --max-sample-us")
    if args.max_sample_us is not None and (not isfinite(args.max_sample_us) or args.max_sample_us <= 0):
        parser.error("Maximum sample interval must be finite and positive")
    if args.check_pwm and args.max_sample_us is None:
        parser.error("--check-pwm needs a sample spacing limit suited to the narrowest expected PWM pulse")
    if args.pwm_limit_ms is not None and (not args.check_pwm or
                                        not isfinite(args.pwm_limit_ms) or args.pwm_limit_ms <= 0):
        parser.error("--pwm-limit-ms needs --check-pwm and a positive finite interval")
    if args.max_low_pulse_ms is not None and (args.trigger != "power-good" or
                                             not isfinite(args.max_low_pulse_ms) or args.max_low_pulse_ms <= 0):
        parser.error("--max-low-pulse-ms needs --trigger power-good and a positive finite interval")
    if args.heartbeat_period_ms is not None and (args.trigger != "watchdog" or args.max_sample_us is None or
            not isfinite(args.heartbeat_period_ms) or
            not 0 < args.heartbeat_tolerance_ms < args.heartbeat_period_ms):
        parser.error("Heartbeat verification needs watchdog mode, a sampling limit and a positive period and tolerance")
    if args.prove_watchdog_recovery and (args.heartbeat_period_ms is None or args.check_current):
        parser.error("Watchdog recovery needs --heartbeat-period-ms and checks the independent latch without winding current")
    if args.watchdog_timing_ms is not None:
        timeout_min, timeout_max, reset_min, reset_max = args.watchdog_timing_ms
        if (not args.prove_watchdog_recovery or not all(isfinite(value) for value in args.watchdog_timing_ms)
                or not 0 < timeout_min < timeout_max <= args.limit_ms or not 0 < reset_min < reset_max):
            parser.error("Watchdog timing needs recovery mode and ordered positive limits within the cutoff deadline")
    current_options = (args.current_error_a, args.current_off_a, args.loaded_min_a, args.current_limit_ms)
    if args.check_current:
        if (not args.check_pwm or not all(value is not None and isfinite(value) and value > 0 for value in current_options)
                or not args.current_error_a < args.current_off_a < args.loaded_min_a
                or args.max_sample_us >= args.current_limit_ms * 1000):
            parser.error("Current verification needs --check-pwm, measurable current limits in order, and a resolvable deadline")
    elif any(value is not None for value in current_options):
        parser.error("Current limits require --check-current")
    try:
        times, levels = read_capture(args.capture, args.prove_latch or args.prove_rearm, args.check_pwm,
                                     check_reset=args.trigger == "reset",
                                     check_watchdog_recovery=args.prove_watchdog_recovery)
        event = fault = None
        if args.prove_watchdog_recovery:
            fault_n = levels["fault_n"]
            if not fault_n[0] or not falling_edges(fault_n):
                raise ValueError("Record FAULT_N starting high and asserting when the watchdog times out")
            fault = falling_edges(fault_n)[0]
            preceding = [index for index in falling_edges(levels["trigger"]) if index < fault]
            if not preceding:
                raise ValueError("Record the last WDI falling edge before FAULT_N asserts")
            event = preceding[-1]
            if any(0 in levels[side][:fault] for side in SIGNALS[2:]):
                raise ValueError("Both enables must stay high until FAULT_N asserts")
        if args.prove_rearm:
            report = measure_rearm(times, levels, args.limit_ms, args.hold_ms)
        else:
            report = measure(times, levels, args.trigger, args.limit_ms, args.hold_ms, args.prove_latch,
                             args.check_pwm, args.max_low_pulse_ms, args.pwm_limit_ms, watchdog_event=event)
        if args.heartbeat_period_ms is not None:
            heartbeat = levels["trigger"]
            event = falling_edges(heartbeat)[-1] if event is None else event
            off_indices = [levels[signal].index(0) for signal in SIGNALS[2:]]
            report["heartbeat"], issues = measure_watchdog_heartbeat(
                times, heartbeat, event, off_indices, args.heartbeat_period_ms, args.heartbeat_tolerance_ms)
            report["issues"].extend(issues)
        if args.prove_watchdog_recovery:
            report["watchdog_recovery"], issues = measure_watchdog_recovery(times, levels, event, fault,
                                                                          max(off_indices), args)
            report["issues"].extend(issues)
        if args.trigger == "reset":
            report["reset_recovery"], issues = measure_reset_recovery(times, levels, args.hold_ms)
            report["issues"].extend(issues)
        if args.check_current:
            report["winding_current"], report["trigger_interval_s"], issues = measure_loaded_current(
                args.capture, times, levels, args)
            report["issues"].extend(issues)
            with args.capture.open("rb") as capture:
                report["capture_sha256"] = file_digest(capture, "sha256").hexdigest()
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if args.max_sample_us is not None:
        max_gap_us = report["max_sample_interval_ms"] * 1000
        if max_gap_us > args.max_sample_us and not isclose(max_gap_us, args.max_sample_us, abs_tol=1e-8):
            report["issues"].append("Longest sample interval exceeds the specified limit")
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(bool(report["issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
