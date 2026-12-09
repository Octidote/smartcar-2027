"""Check a dual-driver cutoff capture, including whether the drive stays off."""

import argparse
import csv
import json
from math import isclose, isfinite
from pathlib import Path


SIGNALS = ("trigger", "run_req", "drive_en_left", "drive_en_right")
LATCH_SIGNALS = ("armed_q", "arm_clk")
PWM_SIGNALS = ("pwm_left", "pwm_right")
SOFTWARE_TRIGGERS = ("power-good", "permission", "reset")
RESET_SIGNALS = ("heartbeat", "arm_clk")


def read_capture(path, prove_latch=False, check_pwm=False, check_reset=False):
    signals = (*SIGNALS, *LATCH_SIGNALS) if prove_latch else SIGNALS
    if check_pwm:
        signals = (*signals, *PWM_SIGNALS)
    if check_reset:
        signals = (*signals, *RESET_SIGNALS)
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


def measure_watchdog_heartbeat(times, heartbeat, event, off_indices, period_ms, tolerance_ms):
    falls = [i for i, (a, b) in enumerate(zip(heartbeat, heartbeat[1:]), 1) if a and not b]
    preceding = [index for index in falls if index <= event]
    periods = [{"min": 1000 * (times[b - 1] - times[a]), "max": 1000 * (times[b] - times[a - 1])}
               for a, b in zip(preceding[-4:], preceding[-3:])] if len(preceding) >= 4 else []
    issues = []
    if len(periods) != 3:
        issues.append("Record at least four falling heartbeats before watchdog cutoff")
    if any(bounds["min"] < period_ms - tolerance_ms or bounds["max"] > period_ms + tolerance_ms
           for bounds in periods):
        issues.append("Pre-cutoff falling heartbeat periods are outside the configured bounds")
    if not all(heartbeat[i] == 0 for i in range(event, max(off_indices) + 1)):
        issues.append("Hold the heartbeat low through both cutoff edges for this test")
    return {"last_three_period_bounds_ms": periods, "period_target_ms": period_ms}, issues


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
            max_low_pulse_ms=None, pwm_limit_ms=None):
    enables = {side: levels[f"drive_en_{side}"] for side in ("left", "right")}
    if not all(wave[0] for wave in enables.values()):
        raise ValueError("Both enables must be high in the first sample")
    off = {side: next((i for i, state in enumerate(wave) if not state), None)
           for side, wave in enables.items()}
    if None in off.values():
        raise ValueError("Both enables must fall during the capture")
    first_off, last_off = min(off.values()), max(off.values())
    trigger_falls = [i for i, (a, b) in enumerate(zip(levels["trigger"], levels["trigger"][1:]), 1) if a and not b]
    if not trigger_falls or trigger_falls[0] > first_off:
        raise ValueError("No observed trigger falling edge before the first enable fell")
    event = trigger_falls[-1] if source == "watchdog" else trigger_falls[0]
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
        if recovered is None:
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--trigger", choices=("edge", "watchdog", *SOFTWARE_TRIGGERS), required=True,
                        help="Independent hardware, watchdog, power-good dropout, permission withdrawal or MCU reset")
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
    try:
        times, levels = read_capture(args.capture, args.prove_latch or args.prove_rearm, args.check_pwm,
                                     check_reset=args.trigger == "reset")
        if args.prove_rearm:
            report = measure_rearm(times, levels, args.limit_ms, args.hold_ms)
        else:
            report = measure(times, levels, args.trigger, args.limit_ms, args.hold_ms, args.prove_latch,
                             args.check_pwm, args.max_low_pulse_ms, args.pwm_limit_ms)
        if args.heartbeat_period_ms is not None:
            heartbeat = levels["trigger"]
            event = max(i for i, (old, now) in enumerate(zip(heartbeat, heartbeat[1:]), 1) if old and not now)
            off_indices = [levels[signal].index(0) for signal in SIGNALS[2:]]
            report["heartbeat"], issues = measure_watchdog_heartbeat(
                times, heartbeat, event, off_indices, args.heartbeat_period_ms, args.heartbeat_tolerance_ms)
            report["issues"].extend(issues)
        if args.trigger == "reset":
            report["reset_recovery"], issues = measure_reset_recovery(times, levels, args.hold_ms)
            report["issues"].extend(issues)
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
