"""Estimate PCB1 input margin or check PCB1, PCB2 and PCB3 power captures."""

import argparse
from bisect import bisect_right
import csv
from itertools import product
import json
from math import fsum, isfinite, sqrt
from pathlib import Path


# PCB1 R4/R5 and TPS54202 datasheet SLVSD26C section 6.3.5, at typical EN currents.
R4_OHM = 511_000
R5_OHM = 68_000
RESISTOR_TOLERANCE = 0.01
EN_RISE_V = 1.21
EN_FALL_V = 1.19
EN_PULLUP_A = 0.7e-6
EN_HYSTERESIS_A = 1.55e-6
TRACE_COLUMNS = ("pack_v", "split_v", "logic_vin_v", "logic_5v_v", "logic_3v3_v", "driver_v", "driver_i_a")
HEAD_COLUMNS = ("head_bat_v", "head_vin_v", "head_digital_v", "head_analog_v", "head_radio_v", "head_bias_v")
LOAD_SIGNALS = ("fault_n", "drv_pwr_good", "run_req", "drive_en_left", "drive_en_right")
MOTOR_TERMINALS = {"left": ("motor_left_v", "motor_left_on"), "right": ("motor_right_v", "motor_right_on")}
PCB1_INPUT_PATH = ("pack_v", "split_v", "logic_in_v", "logic_vin_v")
UVLO_COLUMNS = ("pack_v", "logic_vin_v", "logic_5v_v", "logic_3v3_v")
HARNESS_COLUMNS = ("pack_v", "split_v", "pack_i_a", "logic_in_v", "logic_i_a", "drive_in_v", "driver_i_a")
FUSE_COLUMNS = {"logic_fuse_drop_v": ("logic_branch", "logic_i_a"),
                "drive_fuse_drop_v": ("drive_branch", "driver_i_a")}
REGEN_COLUMNS = ("trigger", "driver_v", "driver_i_a", "pack_v", "pack_i_a")
CELL_COLUMNS = ("cell1_v", "cell2_v", "cell3_v")


def enable_threshold(r4, r5, threshold, pullup):
    return threshold * (1 + r4 / r5) - pullup * r4


def threshold_estimates(threshold, pullup):
    resistor_corners = (1 - RESISTOR_TOLERANCE, 1 + RESISTOR_TOLERANCE)
    corners = [enable_threshold(R4_OHM * a, R5_OHM * b, threshold, pullup)
               for a, b in product(resistor_corners, repeat=2)]
    return {"typical_v": round(enable_threshold(R4_OHM, R5_OHM, threshold, pullup), 3),
            "resistor_corners_at_typical_en_v": [round(min(corners), 3), round(max(corners), 3)]}


def logic_voltage(source_v, resistance_ohm, load_w):
    # On the regulated branch, I=P/V and V=source-I*R. The larger root is the operating point.
    discriminant = source_v ** 2 - 4 * resistance_ohm * load_w
    return 0.5 * (source_v + sqrt(discriminant)) if source_v > 0 and discriminant >= 0 else None


def motor_supply_estimate(args, shared, loaded_v, running_target):
    logic_branch = args.logic_path_mohm / 1000
    drive_branch = args.drive_path_mohm / 1000
    load_w = args.logic_power_w
    drive_drop = args.motor_current_a * drive_branch
    split_target = max(args.motor_terminal_floor_v + args.motor_output_drop_v + drive_drop,
                       args.series_drop_v + running_target + logic_branch * load_w / running_target)
    vin_target = logic_voltage(split_target - args.series_drop_v, logic_branch, load_w)
    required_pack = split_target + shared * (args.motor_current_a + load_w / vin_target)
    split_v = loaded_v + args.series_drop_v + logic_branch * load_w / loaded_v if loaded_v else None
    bus_v = split_v - drive_drop if split_v is not None else None
    terminal_v = bus_v - args.motor_output_drop_v if bus_v is not None else None
    return {"branch_split_v_with_motor_load": split_v, "driver_bus_v_under_load": bus_v,
            "motor_terminal_v_under_load": terminal_v, "motor_terminal_floor_v": args.motor_terminal_floor_v,
            "motor_terminal_margin_v": terminal_v - args.motor_terminal_floor_v if terminal_v is not None else None,
            "minimum_pack_open_v_for_running_with_motor_floor": required_pack}


def estimate(args):
    shared = args.shared_mohm / 1000
    resistance = shared + args.logic_path_mohm / 1000
    source_v = args.pack_open_v - args.series_drop_v
    start = threshold_estimates(EN_RISE_V, EN_PULLUP_A)
    stop = threshold_estimates(EN_FALL_V, EN_PULLUP_A + EN_HYSTERESIS_A)
    start_floor = args.logic_vin_start_floor_v
    floor = args.logic_vin_floor_v
    start_source = "provided" if start_floor is not None else "typical_en"
    running_source = "provided" if floor is not None else "typical_en"
    evidence = {}
    if args.uvlo_sweep:
        sweeps = validated_uvlo_sweeps(args)
        start_floor = max(sweep["turn_on_TP201_v"][1] for sweep in sweeps) + args.uvlo_margin_v
        floor = max(sweep["turn_off_TP201_v"][1] for sweep in sweeps) + args.uvlo_margin_v
        start_source = running_source = "measured_uvlo"
        evidence = {"uvlo_sweeps": sweeps, "uvlo_voltage_error_v": args.uvlo_voltage_error_v,
                    "uvlo_margin_v": args.uvlo_margin_v}
    if start_floor is None:
        start_floor = enable_threshold(R4_OHM, R5_OHM, EN_RISE_V, EN_PULLUP_A)
    if floor is None:
        floor = enable_threshold(R4_OHM, R5_OHM, EN_FALL_V, EN_PULLUP_A + EN_HYSTERESIS_A)
    startup_power_w = args.logic_start_power_w or args.logic_power_w
    starting_v = logic_voltage(source_v, resistance, startup_power_w)
    before_v = logic_voltage(source_v, resistance, args.logic_power_w)
    loaded_v = logic_voltage(source_v - args.motor_current_a * shared, resistance, args.logic_power_w)
    # The regulated root cannot be below the double root, even if the requested floor is lower.
    fold_v = sqrt(resistance * args.logic_power_w)
    running_target = max(floor, fold_v)
    running_source_v = running_target + resistance * args.logic_power_w / running_target
    start_target = max(start_floor, sqrt(resistance * startup_power_w))
    startup_pack = args.series_drop_v + start_target + resistance * startup_power_w / start_target
    running_pack = args.series_drop_v + args.motor_current_a * shared + running_source_v
    motor_evidence = {}
    if getattr(args, "motor_terminal_floor_v", None) is not None:
        motor_evidence = motor_supply_estimate(args, shared, loaded_v, running_target)
        motor_evidence["minimum_pack_open_v_for_start_and_motor_floor"] = max(
            startup_pack, motor_evidence["minimum_pack_open_v_for_running_with_motor_floor"])
    ceiling_a = (source_v - running_source_v) / shared if shared else None
    energy_voltage = max(0.0, before_v ** 2 - floor ** 2) if before_v is not None else 0.0
    return {
        "pcb1_protected_input_turn_on": start,
        "pcb1_protected_input_turn_off": stop,
        "protected_input_without_motor_load_v": before_v,
        "protected_input_with_motor_load_v": loaded_v,
        "protected_input_during_cold_start_v": starting_v,
        "protected_input_floor_v": floor,
        "cold_start_protected_input_floor_v": start_floor,
        "cold_start_logic_power_w": startup_power_w,
        "cold_start_margin_to_floor_v": starting_v - start_floor if starting_v is not None else None,
        "margin_to_floor_v": loaded_v - floor if loaded_v is not None else None,
        "motor_total_current_at_floor_a": max(0.0, ceiling_a) if ceiling_a is not None else None,
        "minimum_pack_open_v_for_cold_start": startup_pack,
        "minimum_pack_open_v_for_running_load": running_pack,
        "minimum_pack_open_v_for_both": max(startup_pack, running_pack),
        "cold_start_floor_source": start_source,
        "running_floor_source": running_source,
        "ideal_cap_only_hold_up_ms": args.input_cap_uf * 0.0005 * energy_voltage / args.logic_power_w,
        "ideal_cap_only_uf_for_requested_dip": (2000 * args.logic_power_w * args.dip_ms / energy_voltage
                                              if energy_voltage else None),
        **evidence,
        **motor_evidence,
    }


def positive_integral(a, b, dt):
    # Integrate only the positive portion of a linearly interpolated segment.
    if min(a, b) >= 0:
        return 0.5 * (a + b) * dt
    high = max(a, b)
    return 0.5 * high * dt * high / abs(a - b) if high > 0 else 0.0


def time_below(a, b, floor, dt):
    low, high = sorted((a, b))
    if high < floor:
        return dt
    if low >= floor:
        return 0.0
    return dt * (floor - low) / (high - low)


def read_trace(path, available_columns, *, with_timestamps=False):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        headers = reader.fieldnames or []
        channels = [column for column in available_columns if column in headers]
        if "time_s" not in headers or not channels or len(set(headers)) != len(headers):
            raise ValueError("Use one time_s column and at least one named voltage or current channel")
        times = []
        readings = {column: [] for column in channels}
        for row in reader:
            try:
                time_s = float(row["time_s"])
                values = [float(row[column]) for column in channels]
            except (ValueError, TypeError) as error:
                raise ValueError(f"Row {reader.line_num} has a missing or invalid reading") from error
            if not all(isfinite(value) for value in (time_s, *values)) or (times and time_s <= times[-1]):
                raise ValueError(f"Row {reader.line_num} requires finite values and increasing time")
            times.append(time_s)
            for column, value in zip(channels, values):
                readings[column].append(value)
    if len(times) < 2:
        raise ValueError("Use at least two samples")
    dt = [b - a for a, b in zip(times, times[1:])]
    return readings, times if with_timestamps else dt


def uvlo_trace(args):
    return assess_uvlo(args.file, args.voltage_error_v, args.max_step_v, args.min_hysteresis_v,
                       start_by_j1_v=args.start_by_j1_v)


def assess_uvlo(path, error, max_step_v=0.30, min_hysteresis_v=0.50, *, start_by_j1_v=None):
    readings, _ = read_trace(path, UVLO_COLUMNS)
    if readings.keys() != set(UVLO_COLUMNS):
        raise ValueError("UVLO capture needs pack_v, logic_vin_v, logic_5v_v and logic_3v3_v")
    input_v = readings["pack_v"]
    protected = readings["logic_vin_v"]
    peak = input_v.index(max(input_v))
    if not 0 < peak < len(input_v) - 1:
        raise ValueError("Sweep needs both an ascending and a descending input ramp")
    if (any(a >= b for a, b in zip(input_v[:peak], input_v[1:peak + 1])) or
            any(a <= b for a, b in zip(input_v[peak:], input_v[peak + 1:]))):
        raise ValueError("Use strictly increasing voltage before the peak and strictly decreasing voltage after it")

    issues = []
    if max(input_v) + error > 12.6 or max(input_v) - error < 11.1:
        issues.append("Sweep peak must be within 11.1–12.6 V including error")
    if max(input_v[0], input_v[-1]) + error > 8.0:
        issues.append("Begin and end the sweep below 8 V including error")
    if max(abs(b - a) for a, b in zip(input_v, input_v[1:])) + 2 * error > max_step_v + 1e-9:
        issues.append("Input sweep contains a step larger than the configured resolution")
    if any(vin < -error or vin > pack + 2 * error for pack, vin in zip(input_v, protected, strict=True)):
        issues.append("Protected input is negative or exceeds the upstream input beyond measurement error")

    states = []
    for v5, v3 in zip(readings["logic_5v_v"], readings["logic_3v3_v"], strict=True):
        if max(abs(v5), abs(v3)) + error <= 0.20:
            states.append("off")
        elif abs(v5 - 5.0) + error <= 0.25 and abs(v3 - 3.3) + error <= 0.165:
            states.append("on")
        else:
            states.append("unsettled")
    if "unsettled" in states:
        issues.append("At least one settled step has an intermediate or mismatched rail voltage")

    def bracket(values, index):
        a, b = values[index - 1:index + 1]
        return [min(a, b) - error, max(a, b) + error]

    transitions = {}
    edges = [index for index, (a, b) in enumerate(zip(states, states[1:]), 1) if a != b]
    if (len(edges) == 2 and states[0] == states[-1] == "off" and states[peak] == "on" and
            edges[0] <= peak < edges[1] and "unsettled" not in states):
        for name, index in zip(("turn_on", "turn_off"), edges, strict=True):
            transitions[name] = {"J1_v": bracket(input_v, index), "TP201_v": bracket(protected, index)}
        if start_by_j1_v is not None and transitions["turn_on"]["J1_v"][1] > start_by_j1_v:
            issues.append("Cold-start voltage at J1 was not verified at or below the configured ceiling")
        low_on, high_on = transitions["turn_on"]["TP201_v"]
        low_off, high_off = transitions["turn_off"]["TP201_v"]
        hysteresis = [low_on - high_off, high_on - low_off]
        if hysteresis[0] < min_hysteresis_v:
            issues.append("Protected-input sweep does not verify the requested minimum hysteresis")
    else:
        hysteresis = None
        issues.append("Expected exactly one clean transition on each side of the sweep peak")

    return {"settled_samples": len(states), "transitions": transitions,
            **({"start_by_j1_v": start_by_j1_v} if start_by_j1_v is not None else {}),
            "bracketed_protected_input_hysteresis_v": hysteresis, "issues": issues}


def thermal_trace(args):
    temperatures = ("ambient_c", "u405_c", "u406_c")
    currents = ("left_rms_a", "right_rms_a")
    signals = ("fault_n", "drv_pwr_good", "drive_en_left", "drive_en_right")
    columns = (*temperatures, *currents, *signals)
    data, times = read_trace(args.file, columns, with_timestamps=True)
    missing = set(columns) - data.keys()
    if missing:
        raise ValueError("Missing thermal capture columns: " + ", ".join(sorted(missing)))
    if any(value not in (0, 1) for signal in signals for value in data[signal]):
        raise ValueError("Fault, power-good and enable readings must be 0 or 1")
    if any(value < 0 for channel in currents for value in data[channel]):
        raise ValueError("Motor RMS current readings must be nonnegative")

    duration = times[-1] - times[0]
    interval = max(b - a for a, b in zip(times, times[1:]))
    issues = []
    if duration < args.min_duration_s:
        issues.append("Loaded capture is shorter than the specified duration")
    if interval > args.max_sample_s:
        issues.append("Longest sample interval exceeds the configured limit")
    for signal in signals:
        if not all(data[signal]):
            issues.append(f"{signal}: low during the loaded capture")
    for channel, required in zip(currents, args.min_motor_rms_a, strict=True):
        if min(data[channel]) - args.current_error_a < required:
            issues.append(f"{channel}: lower bound did not sustain the specified test load")

    # Include the sample just before the window boundary so a late sample
    # cannot shorten the stability check.
    tail_start = max((i for i, time in enumerate(times) if time <= times[-1] - args.tail_s), default=0)
    tail_indices = range(tail_start, len(times))
    if len(tail_indices) < 2 or duration < args.tail_s:
        issues.append("Capture does not cover the final stability window")
    channels = {}
    for channel, limit in zip(temperatures[1:], args.case_limit_c, strict=True):
        observed = data[channel]
        rise = [case - ambient for case, ambient in zip(observed, data["ambient_c"], strict=True)]
        case_upper = max(observed) + args.temperature_error_c
        rise_upper = max(rise) + 2 * args.temperature_error_c
        tail_upper_span = max(rise[i] for i in tail_indices) - min(rise[i] for i in tail_indices)
        tail_upper_span += 4 * args.temperature_error_c
        channels[channel] = {"case_peak_upper_c": case_upper, "rise_peak_upper_c": rise_upper,
                             "tail_rise_span_upper_c": tail_upper_span}
        if case_upper > limit:
            issues.append(f"{channel}: case temperature exceeds the configured limit")
        if tail_upper_span > args.max_tail_span_c:
            issues.append(f"{channel}: temperature rise has not stabilized within the final window")
    return {"duration_s": duration, "max_sample_interval_s": interval, "cases": channels,
            "motor_rms_lower_a": {channel: min(data[channel]) - args.current_error_a for channel in currents},
            "issues": issues}


def driver_trip_estimate(args):
    vref_low, vref_high = args.vref_range_v
    if not 0 < vref_low <= vref_high <= 3.6 or not 0 <= args.resistor_tolerance_pct < 100:
        raise ValueError("VREF must be within (0, 3.6] V and resistor tolerance below 100%")
    tolerance = args.resistor_tolerance_pct / 100
    # TI specifies different sense errors by output current. The largest
    # relative error over 0.4–4 A is 7.5 percent.
    mirror = 450e-6
    sense_error = 0.075
    comparing = args.required_peak_a is not None or args.max_static_trip_a is not None
    if comparing and not (args.required_peak_a is not None and args.max_static_trip_a is not None and
                          0 < args.required_peak_a < args.max_static_trip_a):
        raise ValueError("Provide both a positive required motor peak and a higher static trip ceiling")
    candidates = []
    for resistance in args.resistor_ohm:
        if not isfinite(resistance) or resistance <= 0:
            raise ValueError("Each IPROPI resistance must be finite and positive")
        low = vref_low / (resistance * (1 + tolerance) * mirror * (1 + sense_error))
        high = vref_high / (resistance * (1 - tolerance) * mirror * (1 - sense_error))
        if not 0.4 <= low <= high <= 4.0:
            raise ValueError(f"{resistance:g} ohm yields a trip estimate outside the covered 0.4–4 A range")
        candidate = {
            "resistor_ohm": resistance,
            "nominal_trip_a": (vref_low + vref_high) / (2 * resistance * mirror),
            "static_trip_range_a": [low, high],
            "ipropi_resistor_power_upper_w": vref_high**2 / (resistance * (1 - tolerance)),
        }
        if comparing:
            startup_margin_a = low - args.required_peak_a
            ceiling_margin_a = args.max_static_trip_a - high
            candidate.update(startup_margin_a=startup_margin_a, ceiling_margin_a=ceiling_margin_a,
                             fits_static_window=startup_margin_a > 0 and ceiling_margin_a >= 0)
        candidates.append(candidate)
    result = {"vref_range_v": args.vref_range_v, "resistor_tolerance_pct": args.resistor_tolerance_pct,
              "sense_error_fraction": sense_error, "candidates": candidates}
    if comparing:
        result.update(required_peak_a=args.required_peak_a, max_static_trip_a=args.max_static_trip_a)
        if not any(candidate["fits_static_window"] for candidate in candidates):
            result["issues"] = ["No candidate covers the requested motor peak and the static trip ceiling"]
    return result


def driver_chop_trace(args):
    logic = ("pwm", "drive_en", "fault_n")
    columns = (*logic, "drive_out_v", "return_out_v", "motor_a", "ipropi_v", "vref_v")
    data, times = read_trace(args.file, columns, with_timestamps=True)
    missing = set(columns) - data.keys()
    if missing:
        raise ValueError("Missing chopping capture columns: " + ", ".join(sorted(missing)))
    if any(value not in (0, 1) for name in logic for value in data[name]):
        raise ValueError("PWM, driver enable and fault readings must be 0 or 1")
    interval = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    if interval > args.max_sample_us + 1e-6:
        raise ValueError("Sample interval exceeds the configured limit")
    if any(not all(data[name]) for name in logic[1:]):
        raise ValueError("Capture includes disabled driver or asserted fault")

    current_floor, current_ceiling = args.trip_range_a
    drive = [high - low >= args.drive_threshold_v for high, low in
             zip(data["drive_out_v"], data["return_out_v"], strict=True)]
    pwm = data["pwm"]
    findings, issues = [], []
    for edge in range(1, len(times)):
        # A drop at the command's falling edge is an ordinary PWM transition.
        if not (drive[edge - 1] and not drive[edge] and pwm[edge - 1] and pwm[edge]):
            continue
        end = edge
        while end < len(times) and not drive[end] and pwm[end]:
            end += 1
        off_low = (times[end - 1] - times[edge]) * 1e6
        resumed = end < len(times) and bool(pwm[end])
        off_upper = (times[end] - times[edge - 1]) * 1e6 if resumed else None
        edge_current = data["motor_a"][edge - 1:edge + 1]
        lower = min(edge_current) - args.current_error_a
        upper = max(edge_current) + args.current_error_a
        ipropi_delta = min(abs(data["ipropi_v"][i] - data["vref_v"][i]) for i in (edge - 1, edge))
        if lower < current_floor or upper > current_ceiling:
            issues.append(f"Sample {edge + 1}: current bracket falls outside the specified threshold range")
        if ipropi_delta > args.ipropi_margin_v:
            issues.append(f"Sample {edge + 1}: IPROPI is too far from VREF at the output drop")
        if any(abs(data[name][i]) > args.low_output_max_v
               for name in ("drive_out_v", "return_out_v") for i in range(edge, end)):
            issues.append(f"Sample {edge + 1}: both outputs did not remain low throughout the observed off interval")
        if off_low > args.off_window_us[1] or (off_upper is not None and off_upper < args.off_window_us[0]):
            issues.append(f"Sample {edge + 1}: observed off interval differs from the configured range")
        if end == len(times):
            issues.append(f"Sample {edge + 1}: recording ends before the PWM pulse ends or output resumes")
        elif not resumed and off_low < args.min_censored_off_us:
            issues.append(f"Sample {edge + 1}: PWM falls too soon to distinguish a held output drop from a transient")
        findings.append({"sample": edge + 1, "current_range_a": [lower, upper],
                         "ipropi_to_vref_v": ipropi_delta, "off_min_us": off_low,
                         "off_max_us": off_upper, "resumed_before_pwm_fall": resumed})
    if len(findings) < 3:
        issues.append("Need at least three driven-to-low transitions while the PWM command remains high")
    if findings and not any(event["resumed_before_pwm_fall"] for event in findings):
        issues.append("No full off interval captured before a PWM falling edge")
    return {"events": findings, "motor_sampled_peak_upper_a": max(map(abs, data["motor_a"])) + args.current_error_a,
            "max_sample_interval_us": interval, "complete_off_intervals": sum(
        event["resumed_before_pwm_fall"] for event in findings), "issues": issues}


def driver_load_peak(args):
    columns = ("pwm", "drive_en", "fault_n", "motor_a", "driver_v")
    data, times = read_trace(args.file, columns, with_timestamps=True)
    if set(columns) - data.keys():
        raise ValueError("Motor capture requires " + ", ".join(columns))
    if any(value not in (0, 1) for channel in columns[:3] for value in data[channel]):
        raise ValueError("PWM, driver enable and fault readings must be 0 or 1")
    interval = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    if interval > args.max_sample_us + 1e-6:
        raise ValueError("Sample interval exceeds the configured limit")

    pwm = data["pwm"]
    first_on = next((i for i, active in enumerate(pwm) if active), None)
    if first_on is None or first_on == 0 or sum(b and not a for a, b in zip(pwm, pwm[1:])) < 3:
        raise ValueError("Capture must start before the motor command and show at least three PWM rises")
    if any(not all(data[channel]) for channel in ("drive_en", "fault_n")):
        raise ValueError("Capture includes disabled driver or asserted fault")
    current = list(map(abs, data["motor_a"]))
    peak_at = max(range(first_on, len(times)), key=current.__getitem__)
    duration_ms = 1000 * (times[-1] - times[first_on])
    issues = []
    if duration_ms < args.min_active_ms:
        issues.append("Capture is too short after the first PWM pulse")
    if max(current[:first_on]) > args.current_error_a:
        issues.append("Current is not near zero before the first PWM pulse")
    if current[peak_at] <= args.current_error_a:
        issues.append("Capture shows no measurable driven motor current")
    lower_bus = min(data["driver_v"]) - args.voltage_error_v
    if lower_bus < args.min_driver_v:
        issues.append("Driver supply fell below the specified lower bound")
    return {"sampled_peak_a": current[peak_at], "motor_sampled_peak_upper_a": current[peak_at] + args.current_error_a,
            "peak_from_first_pwm_ms": 1000 * (times[peak_at] - times[first_on]),
            "active_capture_ms": duration_ms, "max_sample_interval_us": interval,
            "driver_voltage_lower_v": lower_bus, "issues": issues}


def trace(args):
    readings, dt = read_trace(args.file, TRACE_COLUMNS)
    result = {"sample_count": len(dt) + 1, "max_sample_interval_s": max(dt),
              "extrema": {channel: {"min": min(values), "max": max(values)} for channel, values in readings.items()}}
    if args.logic_vin_floor_v is not None:
        if "logic_vin_v" not in readings:
            raise ValueError("The input threshold needs the logic_vin_v channel")
        voltage = readings["logic_vin_v"]
        result["logic_vin_margin_v"] = min(voltage) - args.logic_vin_floor_v
        result["logic_vin_below_floor_ms"] = 1000 * sum(time_below(a, b, args.logic_vin_floor_v, time)
                                                      for a, b, time in zip(voltage, voltage[1:], dt))
    if args.driver_limit_v is not None:
        if "driver_v" not in readings:
            raise ValueError("The driver limit needs the driver_v channel")
        result["driver_margin_to_limit_v"] = args.driver_limit_v - max(readings["driver_v"])
    if "driver_v" in readings and "driver_i_a" in readings:
        power = [-v * i for v, i in zip(readings["driver_v"], readings["driver_i_a"])]
        result["driver_returned_energy_j"] = sum(positive_integral(a, b, time)
                                                for a, b, time in zip(power, power[1:], dt))
    return result


def regen_trace(args):
    data, times = read_trace(args.file, (*REGEN_COLUMNS, *CELL_COLUMNS), with_timestamps=True)
    if not set(REGEN_COLUMNS) <= data.keys():
        raise ValueError("Braking capture needs " + ", ".join(REGEN_COLUMNS))
    cell_channels = set(CELL_COLUMNS) & data.keys()
    if (cell_channels or args.cell_limit_v is not None) and cell_channels != set(CELL_COLUMNS):
        raise ValueError("Cell verification needs all three differential cell channels")
    trigger = data["trigger"]
    if trigger[0] != 0 or trigger[-1] != 1 or any((a, b) not in ((0, 0), (0, 1), (1, 1))
                                                for a, b in zip(trigger, trigger[1:])):
        raise ValueError("Trigger must go from 0 to 1 exactly once and remain high")
    event = trigger.index(1)
    if min((*data["driver_v"], *data["pack_v"])) <= args.voltage_error_v:
        raise ValueError("Voltage probes must show positive powered rails including measurement error")
    gap_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    issues = []
    if gap_us > args.max_sample_us + 1e-8:
        issues.append("Sample spacing exceeds the specified limit")
    capture_after_ms = 1000 * (times[-1] - times[event])
    if capture_after_ms + 1e-9 < args.min_capture_ms:
        issues.append("Capture ends before the required time after the trigger")
    ports = {}
    for label, current_limit, voltage_limit in (
            ("driver", args.driver_return_limit_a, args.driver_limit_v),
            ("pack", args.pack_charge_limit_a, args.pack_limit_v)):
        voltage, current = data[f"{label}_v"], data[f"{label}_i_a"]
        if min(current[:event]) <= args.current_error_a:
            issues.append(f"{label}: capture needs forward current before the trigger")
        future_v = voltage[event - 1:]
        future_i = current[event - 1:]
        duration = [b - a for a, b in zip(times[event - 1:], times[event:])]
        peak_v = max(future_v) + args.voltage_error_v
        peak_reverse = max(0., args.current_error_a - min(future_i))
        net_reverse_power = [-v * i for v, i in zip(future_v, future_i, strict=True)]
        returned_energy = fsum(positive_integral(a, b, dt)
                               for a, b, dt in zip(net_reverse_power, net_reverse_power[1:], duration))
        if peak_v > voltage_limit + 1e-9:
            issues.append(f"{label}: bus voltage upper bound exceeds the configured limit")
        if peak_reverse > current_limit + 1e-9:
            issues.append(f"{label}: reverse current upper bound exceeds the configured limit")
        if future_i[-1] < -args.current_error_a:
            issues.append(f"{label}: reverse current still present at the end of the capture")
        ports[label] = {"bus_peak_upper_v": peak_v, "reverse_current_peak_upper_a": peak_reverse,
                        "returned_energy_sampled_j": returned_energy}
    result = {"capture_after_trigger_ms": capture_after_ms, "max_sample_interval_us": gap_us,
              "ports": ports, "issues": issues}
    if cell_channels:
        error = args.cell_voltage_error_v or args.voltage_error_v
        cells = {name: data[name] for name in CELL_COLUMNS}
        mismatch = max(abs(pack - sum(samples)) for pack, samples in
                       zip(data["pack_v"], zip(*cells.values(), strict=True), strict=True))
        consistency_bound = args.voltage_error_v + 3 * error + args.cell_sum_extra_v
        if mismatch > consistency_bound + 1e-9:
            issues.append("Cell voltages do not sum to the simultaneous pack voltage within measurement bounds")
        output = {}
        for name, samples in cells.items():
            lo = min(samples) - error
            hi = max(samples) + error
            if lo <= 0:
                issues.append(f"{name}: nonpositive cell voltage including measurement error")
            if args.cell_limit_v is not None and hi > args.cell_limit_v + 1e-9:
                issues.append(f"{name}: cell voltage upper bound exceeds the configured limit")
            output[name] = {"minimum_lower_v": lo, "peak_upper_v": hi}
        result["cells"] = {"voltages": output, "limit_v": args.cell_limit_v,
                           "max_pack_sum_mismatch_v": mismatch, "pack_sum_bound_v": consistency_bound}
    return result


def head_trace(args):
    readings, dt = read_trace(args.file, HEAD_COLUMNS)
    floors = {"head_bat_v": args.battery_floor_v, "head_digital_v": args.digital_floor_v,
              "head_analog_v": args.analog_floor_v, "head_radio_v": args.radio_floor_v}
    required = {"head_bat_v", "head_bias_v", *(key for key, floor in floors.items() if floor is not None)}
    missing = required - readings.keys()
    if missing:
        raise ValueError(f"Missing measured channels: {', '.join(sorted(missing))}")
    channels = {}
    issues = []
    for channel, values in readings.items():
        lo, hi = min(values), max(values)
        stats = {"min_v": lo, "max_v": hi, "peak_to_peak_v": hi - lo}
        floor = floors.get(channel)
        if floor is not None:
            stats["margin_v"] = lo - args.voltage_error_v - floor
            stats["below_floor_ms"] = 1000 * sum(time_below(a, b, floor + args.voltage_error_v, step)
                                                  for a, b, step in zip(values, values[1:], dt))
            if stats["margin_v"] < 0:
                issues.append(f"{channel} dropped below its configured floor")
        channels[channel] = stats
    if channels["head_bias_v"]["peak_to_peak_v"] + 2 * args.voltage_error_v > args.bias_ripple_max_v:
        issues.append("Head 1.65 V bias exceeded the ripple ceiling")
    if max(dt) > args.max_sample_us * 1e-6:
        issues.append("Longest sample interval exceeds the configured limit")
    drops = {}
    for name, upstream, downstream in (("input_switch", "head_bat_v", "head_vin_v"),
                                       ("radio_feed", "head_digital_v", "head_radio_v")):
        if upstream in readings and downstream in readings:
            drops[name] = max(a - b for a, b in zip(readings[upstream], readings[downstream], strict=True))
    return {"sample_count": len(dt) + 1, "max_sample_interval_us": max(dt) * 1e6,
            "waveforms": channels, "max_simultaneous_path_drop_v": drops, "issues": issues}


def validated_uvlo_sweeps(args):
    sweeps = []
    for path in args.uvlo_sweep:
        try:
            result = assess_uvlo(path, args.uvlo_voltage_error_v)
        except (OSError, ValueError, csv.Error) as error:
            raise ValueError(f"UVLO sweep {path}: {error}") from error
        if result["issues"]:
            raise ValueError(f"UVLO sweep {path}: " + "; ".join(result["issues"]))
        sweeps.append({"file": str(path),
                       "turn_on_TP201_v": result["transitions"]["turn_on"]["TP201_v"],
                       "turn_off_TP201_v": result["transitions"]["turn_off"]["TP201_v"]})
    return sweeps


def load_vin_floor(args):
    if args.logic_vin_floor_v is not None:
        return {"source": "manual", "floor_v": args.logic_vin_floor_v}

    sweeps = [{"file": sweep["file"], "turn_off_TP201_v": sweep["turn_off_TP201_v"]}
              for sweep in validated_uvlo_sweeps(args)]
    highest_turn_off = max(sweep["turn_off_TP201_v"][1] for sweep in sweeps)
    return {"source": "measured_uvlo", "floor_v": highest_turn_off + args.uvlo_margin_v,
            "sweep_voltage_error_v": args.uvlo_voltage_error_v, "additional_margin_v": args.uvlo_margin_v,
            "sweeps": sweeps}


def window_mean(times, values, start, end):
    first = max(0, bisect_right(times, start) - 1)
    last = min(len(times) - 1, bisect_right(times, end))
    areas = []
    for i in range(first, last):
        a, b = times[i:i + 2]
        left, right = max(a, start), min(b, end)
        if right > left:
            fraction = ((left - a) + (right - a)) / (2 * (b - a))
            midpoint = (1 - fraction) * values[i] + fraction * values[i + 1]
            areas.append(midpoint * (right - left))
    return fsum(areas) / (end - start)


def harness_drop(args):
    data, times = read_trace(args.file, (*HARNESS_COLUMNS, *FUSE_COLUMNS), with_timestamps=True)
    if not set(HARNESS_COLUMNS) <= data.keys():
        raise ValueError("Harness capture needs " + ", ".join(HARNESS_COLUMNS))
    if args.max_fuse_drop_v is not None and not FUSE_COLUMNS.keys() <= data.keys():
        raise ValueError("Fuse drop limits need both direct holder voltage channels")
    width = args.window_ms * 0.001
    if times[-1] - times[0] <= 2 * width:
        raise ValueError("Capture needs nonoverlapping baseline and loaded windows")
    windows = ((times[0], times[0] + width), (times[-1] - width, times[-1]))
    means = {name: [window_mean(times, values, start, end) for start, end in windows]
             for name, values in data.items()}
    gap_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    voltage_error, current_error = args.voltage_error_v, args.current_error_a
    issues = []
    if gap_us > args.max_sample_us + 1e-8:
        issues.append("Sample spacing exceeds the specified limit")
    for label, index in (("baseline", 0), ("loaded", 1)):
        total = means["pack_i_a"][index]
        branches = means["logic_i_a"][index] + means["driver_i_a"][index]
        if abs(total - branches) > 3 * current_error + 1e-9:
            issues.append(f"{label}: measured pack current does not match the two branch currents")

    def ohms(drop, current, drop_error, current_uncertainty):
        if current - current_uncertainty <= 0 or drop + drop_error < 0:
            return None
        return [1000 * max(0., drop - drop_error) / (current + current_uncertainty),
                1000 * (drop + drop_error) / (current - current_uncertainty)]

    delta_i = means["pack_i_a"][1] - means["pack_i_a"][0]
    if delta_i - 2 * current_error < args.min_pack_step_a:
        issues.append("Pack current step is too small including measurement error")
    pack_droop = means["pack_v"][0] - means["pack_v"][1]
    pack_resistance = ohms(pack_droop, delta_i, 2 * voltage_error, 2 * current_error)
    if pack_resistance is None:
        issues.append("Battery droop cannot be resolved as a forward load step")
    paths = {}
    for label, upstream, downstream, current_name in (
            ("common_harness", "pack_v", "split_v", "pack_i_a"),
            ("logic_branch", "split_v", "logic_in_v", "logic_i_a"),
            ("drive_branch", "split_v", "drive_in_v", "driver_i_a")):
        drop = means[upstream][1] - means[downstream][1]
        current = means[current_name][1]
        resistance = ohms(drop, current, 2 * voltage_error, current_error)
        if resistance is None:
            issues.append(f"{label}: unresolved drive current or negative voltage drop")
        paths[label] = {"loaded_current_a": current, "loaded_voltage_drop_v": drop, "resistance_bounds_mohm": resistance}
    holder_results = {}
    limits = dict(zip(FUSE_COLUMNS, args.max_fuse_drop_v, strict=True)) if args.max_fuse_drop_v else {}
    direct_error = args.fuse_voltage_error_v if args.fuse_voltage_error_v is not None else voltage_error
    for channel, (path, current_name) in FUSE_COLUMNS.items():
        if channel not in means:
            continue
        drop = means[channel][1]
        current = means[current_name][1]
        resistance = ohms(drop, current, direct_error, current_error)
        if resistance is None:
            issues.append(f"{channel}: unresolved forward current or reversed voltage polarity")
        if drop - direct_error > paths[path]["loaded_voltage_drop_v"] + 2 * voltage_error + 1e-9:
            issues.append(f"{channel}: holder drop exceeds its entire branch drop")
        limit = limits.get(channel)
        if limit is not None and drop + direct_error > limit + 1e-9:
            issues.append(f"{channel}: upper bound exceeds the configured holder drop limit")
        holder_results[channel] = {"loaded_voltage_drop_v": drop, "drop_upper_v": drop + direct_error,
                                   "loaded_current_a": current, "resistance_bounds_mohm": resistance,
                                   "limit_v": limit}
    shared = None
    if pack_resistance is not None and paths["common_harness"]["resistance_bounds_mohm"] is not None:
        shared = pack_resistance[1] + paths["common_harness"]["resistance_bounds_mohm"][1]
    return {"window_ms": args.window_ms, "max_sample_interval_us": gap_us,
            "pack_current_step_a": delta_i, "battery_droop_v": pack_droop,
            "battery_step_resistance_bounds_mohm": pack_resistance,
            "loaded_paths": paths, "fuse_holders": holder_results,
            "shared_resistance_upper_mohm": shared, "issues": issues}


def measure_current_step(times, current, args):
    baseline_end = times[0] + args.baseline_current_ms * 0.001
    loaded_start = times[-1] - args.loaded_current_ms * 0.001
    if baseline_end >= loaded_start:
        raise ValueError("Capture needs separate baseline and loaded current windows with time between them")

    baseline_a = window_mean(times, current, times[0], baseline_end)
    third_s = (times[-1] - loaded_start) / 3
    edges = (loaded_start, loaded_start + third_s, loaded_start + 2 * third_s, times[-1])
    loaded_a = [window_mean(times, current, start, end) for start, end in zip(edges, edges[1:])]
    return {"baseline_mean_a": baseline_a, "baseline_window_ms": args.baseline_current_ms,
            "loaded_window_ms": args.loaded_current_ms, "loaded_segment_means_a": loaded_a,
            "minimum_sustained_rise_a": min(loaded_a) - baseline_a,
            "minimum_sustained_rise_lower_bound_a": min(loaded_a) - baseline_a - 2 * args.current_error_a,
            "required_rise_a": args.min_current_step_a}


def measure_pcb1_input_drop(readings, times, baseline_ms, voltage_error):
    """Account for the TP201 dip from synchronized upstream and downstream probes."""
    baseline_end = times[0] + baseline_ms * 0.001
    start = bisect_right(times, baseline_end)
    index = min(range(start, len(times)), key=readings["logic_vin_v"].__getitem__)
    baseline = {name: window_mean(times, readings[name], times[0], baseline_end) for name in PCB1_INPUT_PATH}
    measured = {name: readings[name][index] for name in PCB1_INPUT_PATH}
    pack_droop = baseline["pack_v"] - measured["pack_v"]
    contributions = {"pack_droop_v": [pack_droop - 2 * voltage_error, pack_droop + 2 * voltage_error]}
    for name, upstream, downstream in zip(("common_harness", "logic_branch", "pcb1_input"),
                                           PCB1_INPUT_PATH[:-1], PCB1_INPUT_PATH[1:], strict=True):
        rise = (measured[upstream] - measured[downstream]) - (baseline[upstream] - baseline[downstream])
        contributions[f"{name}_extra_drop_v"] = [rise - 4 * voltage_error, rise + 4 * voltage_error]
    total = baseline["logic_vin_v"] - measured["logic_vin_v"]
    return {"sample_time_s": times[index], "baseline_mean_v": baseline, "voltage_at_sample_v": measured,
            "tp201_drop_v": [total - 2 * voltage_error, total + 2 * voltage_error],
            "contributions_v": contributions}


def motor_voltage_checks(readings, times, args):
    error = args.voltage_error_v
    loaded_start = times[-1] - args.loaded_current_ms * 0.001
    step = (times[-1] - loaded_start) / 3
    edges = [bisect_right(times, loaded_start + step * offset) for offset in range(3)] + [len(times)]
    report, issues = {}, []
    for (side, (voltage, active)), floor in zip(MOTOR_TERMINALS.items(), args.motor_terminal_min_v, strict=True):
        if any(value not in (0, 1) for value in readings[active]):
            raise ValueError(f"{active} must contain 0 or 1")
        indices = [[i for i in range(start, end) if readings[active][i]]
                   for start, end in zip(edges, edges[1:])]
        samples = [i for segment in indices for i in segment]
        if any(not segment for segment in indices):
            issues.append(f"{side} motor: settled driven samples are missing in part of the final load window")
        entry = {"floor_v": floor, "driven_samples_by_segment": [len(segment) for segment in indices],
                 "minimum_at_sample": None, "first_low_sample_ms": None}
        if samples:
            index = min(samples, key=readings[voltage].__getitem__)
            pack, split, bus, terminal = (readings[key][index] for key in ("pack_v", "split_v", "driver_v", voltage))
            entry["minimum_at_sample"] = {
                "time_ms": 1000 * (times[index] - times[0]), "motor_terminal_lower_v": terminal - error,
                "margin_v": terminal - error - floor,
                "voltage_at_sample_v": {"pack": pack, "split": split, "driver_bus": bus, "motor_terminal": terminal},
                "path_drop_bounds_v": {name: [drop - 2 * error, drop + 2 * error] for name, drop in (
                    ("common_harness", pack - split), ("drive_branch", split - bus), ("bridge_and_motor_lead", bus - terminal))},
            }
            first_low = next((i for i in samples if readings[voltage][i] - error < floor), None)
            if first_low is not None:
                entry["first_low_sample_ms"] = 1000 * (times[first_low] - times[0])
                issues.append(f"{side} motor: driven terminal voltage fell below its floor")
        report[side] = entry
    return report, issues


def motor_pwm_means(readings, times, args):
    loaded_start = times[-1] - args.loaded_current_ms * 0.001
    sample_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    required_sample_us = min(args.max_sample_us, 0.5)
    issues = []
    report = {"max_sample_interval_us": sample_us, "sample_interval_limit_us": required_sample_us, "sides": {}}
    if sample_us > required_sample_us + 1e-8:
        issues.append("Motor PWM averages need finer sampling")
        return report, issues

    for side, floor in zip(MOTOR_TERMINALS, args.motor_pwm_mean_min_v, strict=True):
        voltage, _ = MOTOR_TERMINALS[side]
        key = f"motor_{side}_pwm"
        pwm = readings[key]
        if any(value not in (0, 1) for value in pwm):
            raise ValueError(f"{key} must contain 0 or 1")
        first = max(1, bisect_right(times, loaded_start))
        edges = [i for i in range(first, len(times)) if pwm[i - 1] == 0 and pwm[i] == 1]
        readings_by_cycle = []
        for start, end in zip(edges, edges[1:]):
            period_us = (times[end] - times[start]) * 1e6
            if not 45 <= period_us <= 55:
                issues.append(f"{side} motor: PWM period outside 45–55 us or edge missing")
                break
            mean_v = window_mean(times, readings[voltage], times[start], times[end])
            readings_by_cycle.append((mean_v, start, end))
        if len(readings_by_cycle) < 10:
            issues.append(f"{side} motor: need at least ten complete 20 kHz PWM cycles")
        elif times[edges[0]] - loaded_start > 55e-6 or times[-1] - times[edges[-1]] > 55e-6:
            issues.append(f"{side} motor: recorded PWM cycles do not cover the final loaded window")
        weakest = min(readings_by_cycle) if readings_by_cycle else None
        lower_v = weakest[0] - args.voltage_error_v if weakest else None
        if lower_v is not None and lower_v < floor:
            issues.append(f"{side} motor: average signed terminal voltage below the configured limit")
        report["sides"][side] = {"complete_pwm_cycles": len(readings_by_cycle), "minimum_cycle_mean_lower_v": lower_v,
                                 "weakest_cycle_ms": [1000 * (times[i] - times[0]) for i in weakest[1:]] if weakest else None,
                                 "floor_v": floor}
    return report, issues


def load_trace(args):
    vin_floor = load_vin_floor(args)
    motor_channels = tuple(key for pair in MOTOR_TERMINALS.values() for key in pair)
    pwm_channels = tuple(f"motor_{side}_pwm" for side in MOTOR_TERMINALS)
    readings, times = read_trace(args.file, (*TRACE_COLUMNS, *LOAD_SIGNALS, "logic_in_v", *motor_channels, *pwm_channels),
                                 with_timestamps=True)
    floors = {"logic_vin_v": vin_floor["floor_v"], "logic_5v_v": args.logic_5v_floor_v,
              "logic_3v3_v": args.logic_3v3_floor_v}
    missing = {*floors, "driver_v", "driver_i_a", *LOAD_SIGNALS} - readings.keys()
    if args.check_input_path:
        missing.update(set(PCB1_INPUT_PATH) - readings.keys())
    if args.motor_terminal_min_v:
        missing.update({"pack_v", "split_v", *motor_channels} - readings.keys())
    if args.motor_pwm_mean_min_v:
        missing.update({*pwm_channels, *(pair[0] for pair in MOTOR_TERMINALS.values())} - readings.keys())
    if missing:
        raise ValueError(f"Missing measured channels: {', '.join(sorted(missing))}")
    if any(value not in (0, 1) for channel in LOAD_SIGNALS for value in readings[channel]):
        raise ValueError("Interlock channels must contain 0 or 1")

    voltage_error = args.voltage_error_v
    extrema = {channel: {"min": min(values), "max": max(values)}
               for channel, values in readings.items() if channel in TRACE_COLUMNS}
    margins = {channel: extrema[channel]["min"] - voltage_error - floor for channel, floor in floors.items()}
    margins["driver_v"] = args.driver_limit_v - voltage_error - extrema["driver_v"]["max"]
    if args.driver_min_v is not None:
        margins["driver_v"] = min(margins["driver_v"], extrema["driver_v"]["min"] - voltage_error - args.driver_min_v)
    outside = {channel: [value - voltage_error < floor for value in readings[channel]]
               for channel, floor in floors.items()}
    outside["driver_v"] = [value + voltage_error > args.driver_limit_v or
                           (args.driver_min_v is not None and value - voltage_error < args.driver_min_v)
                           for value in readings["driver_v"]]
    outside.update({channel: [not value for value in readings[channel]] for channel in LOAD_SIGNALS})
    if any(states[0] for states in outside.values()):
        raise ValueError("Start with all rails within limits and both drivers enabled before stepping the load")

    issue_channels = {}
    transitions = []
    for channel, states in outside.items():
        first = next((i for i, bad in enumerate(states) if bad), None)
        if first is None:
            continue
        transitions.append({"channel": channel,
                            "onset_ms": [1000 * (times[i] - times[0]) for i in (first - 1, first)]})
        issue_channels[channel] = ("voltage outside acceptance margin" if channel in margins
                                   else "low during the permitted load step")
    transitions.sort(key=lambda event: event["onset_ms"])
    # Events that could begin before the first event's latest possible onset
    # share the earliest group. The sample order does not prove causation.
    earliest = []
    if transitions:
        first_upper = min(event["onset_ms"][1] for event in transitions)
        earliest = [event["channel"] for event in transitions if event["onset_ms"][0] <= first_upper]
    interval_us = 1e6 * max(b - a for a, b in zip(times, times[1:]))
    issues = [f"{channel}: {reason}" for channel, reason in issue_channels.items()]
    current_rise_a = max(readings["driver_i_a"]) - readings["driver_i_a"][0]
    current_step = measure_current_step(times, readings["driver_i_a"], args)
    if current_step["minimum_sustained_rise_lower_bound_a"] + 1e-9 < args.min_current_step_a:
        issues.append("Capture does not show the required sustained rise in motor supply current")
    if interval_us > args.max_sample_us + 1e-8:
        issues.append("Longest sample interval exceeds the configured limit")
    if times[-1] - times[0] < args.min_capture_ms * 0.001:
        issues.append("Capture duration is shorter than the configured test window")
    motor = {}
    if args.motor_terminal_min_v:
        report, motor_issues = motor_voltage_checks(readings, times, args)
        motor["motor_terminal_checks"] = report
        issues.extend(motor_issues)
    if args.motor_pwm_mean_min_v:
        report, motor_issues = motor_pwm_means(readings, times, args)
        motor["motor_pwm_means"] = report
        issues.extend(motor_issues)
    return {"sample_count": len(times), "max_sample_interval_us": interval_us,
            "duration_ms": 1000 * (times[-1] - times[0]), "extrema": extrema, "voltage_margins_v": margins,
            "logic_vin_floor": vin_floor,
            **({"pcb1_input_drop": measure_pcb1_input_drop(readings, times, args.baseline_current_ms, voltage_error)}
               if args.check_input_path else {}),
            "observed_current_rise_a": current_rise_a, "current_step": current_step,
            "earliest_possible_channels": earliest, "first_violations": transitions, **motor, "issues": issues}


def add_uvlo_options(action, *, required=False):
    floor = action.add_mutually_exclusive_group(required=required)
    floor.add_argument("--logic-vin-floor-v", type=float, help="Protected-input running threshold with margin")
    floor.add_argument("--uvlo-sweep", type=Path, action="append",
                       help="Passing PCB1 stepped sweep CSV; repeat for multiple sweeps of the same board")
    action.add_argument("--uvlo-voltage-error-v", type=float, help="Worst voltage error in the PCB1 sweep data")
    action.add_argument("--uvlo-margin-v", type=float, help="Margin added to the highest applicable TP201 threshold bound")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    predicted = actions.add_parser("estimate", help="Evaluate the PCB1 input under an assumed battery/motor load")
    predicted.add_argument("--pack-open-v", type=float, default=11.1)
    predicted.add_argument("--shared-mohm", type=float, default=100.0, help="Battery and harness to the branch split")
    predicted.add_argument("--logic-path-mohm", type=float, default=80.0, help="Fuse, connectors and logic branch wiring")
    predicted.add_argument("--series-drop-v", type=float, default=0.35, help="D201 forward drop at the logic load")
    predicted.add_argument("--logic-power-w", type=float, default=1.0, help="Total power drawn after D201")
    predicted.add_argument("--logic-start-power-w", type=float, help="Logic power during startup; defaults to --logic-power-w")
    predicted.add_argument("--motor-current-a", type=float, default=12.0, help="Combined DC bus draw of both drivers")
    predicted.add_argument("--drive-path-mohm", type=float, help="Drive branch resistance from split to the driver bus")
    predicted.add_argument("--motor-output-drop-v", type=float,
                           help="Combined on-state bridge and individual motor lead drop at the tested load")
    predicted.add_argument("--motor-terminal-floor-v", type=float, help="Motor terminal voltage required by its loaded test")
    predicted.add_argument("--input-cap-uf", type=float, default=20.0, help="Effective capacitance after D201")
    predicted.add_argument("--dip-ms", type=float, default=4.0)
    add_uvlo_options(predicted)
    predicted.add_argument("--logic-vin-start-floor-v", type=float,
                           help="Measured protected-input cold-start threshold plus desired margin")
    measured = actions.add_parser("trace", help="Read aligned traces. Positive driver_i_a flows into the driver")
    measured.add_argument("file", type=Path)
    measured.add_argument("--logic-vin-floor-v", type=float)
    measured.add_argument("--driver-limit-v", type=float, help="Chosen operating voltage ceiling for the actual driver")
    regen = actions.add_parser("regen-trace", help="Check synchronized drive and battery waveforms during deceleration")
    regen.add_argument("file", type=Path)
    regen.add_argument("--driver-limit-v", type=float, required=True)
    regen.add_argument("--pack-limit-v", type=float, required=True)
    regen.add_argument("--driver-return-limit-a", type=float, required=True)
    regen.add_argument("--pack-charge-limit-a", type=float, required=True)
    regen.add_argument("--voltage-error-v", type=float, required=True)
    regen.add_argument("--current-error-a", type=float, required=True)
    regen.add_argument("--max-sample-us", type=float, required=True)
    regen.add_argument("--min-capture-ms", type=float, required=True)
    regen.add_argument("--cell-limit-v", type=float, help="Allowed peak voltage for each of the three cells")
    regen.add_argument("--cell-voltage-error-v", type=float, help="Error of each direct cell voltage measurement")
    regen.add_argument("--cell-sum-extra-v", type=float, default=0.0,
                       help="Additional measured drop between balance terminals and pack voltage probes")
    harness = actions.add_parser("harness-drop", help="Analyze synchronized battery and branch voltage drops")
    harness.add_argument("file", type=Path)
    harness.add_argument("--voltage-error-v", type=float, required=True)
    harness.add_argument("--current-error-a", type=float, required=True)
    harness.add_argument("--min-pack-step-a", type=float, required=True)
    harness.add_argument("--window-ms", type=float, default=15.0)
    harness.add_argument("--max-sample-us", type=float, default=50.0)
    harness.add_argument("--fuse-voltage-error-v", type=float, help="Error for each direct differential holder reading")
    harness.add_argument("--max-fuse-drop-v", type=float, nargs=2, metavar=("LOGIC", "DRIVE"),
                         help="Optional loaded average limits for the two fuse holders")
    uvlo = actions.add_parser("uvlo-trace", help="Check a settled PCB1 supply sweep from below UVLO and back")
    uvlo.add_argument("file", type=Path)
    uvlo.add_argument("--voltage-error-v", type=float, required=True)
    uvlo.add_argument("--max-step-v", type=float, default=0.30)
    uvlo.add_argument("--min-hysteresis-v", type=float, default=0.50)
    uvlo.add_argument("--start-by-j1-v", type=float,
                      help="Require the conservative cold-start upper bound at J1 to be at or below this voltage")
    head = actions.add_parser("head-trace", help="Check one common-timebase PCB2 rail capture")
    head.add_argument("file", type=Path)
    head.add_argument("--battery-floor-v", type=float, required=True)
    head.add_argument("--digital-floor-v", type=float, required=True)
    head.add_argument("--analog-floor-v", type=float)
    head.add_argument("--radio-floor-v", type=float)
    head.add_argument("--bias-ripple-max-v", type=float, required=True)
    head.add_argument("--voltage-error-v", type=float, required=True)
    head.add_argument("--max-sample-us", type=float, required=True)
    load = actions.add_parser("load-trace", help="Check synchronized rails and interlocks through a permitted motor load step")
    load.add_argument("file", type=Path)
    add_uvlo_options(load, required=True)
    load.add_argument("--logic-5v-floor-v", type=float, required=True)
    load.add_argument("--logic-3v3-floor-v", type=float, required=True)
    load.add_argument("--driver-limit-v", type=float, required=True)
    load.add_argument("--driver-min-v", type=float, help="Minimum driver bus voltage at the tested load")
    load.add_argument("--motor-terminal-min-v", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                      help="Check driven motor terminal voltage floors in the final loaded window")
    load.add_argument("--motor-pwm-mean-min-v", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                      help="Check signed mean terminal voltage over complete 20 kHz PWM cycles")
    load.add_argument("--check-input-path", action="store_true",
                      help="Require pack_v, split_v and logic_in_v and account for the worst TP201 dip after baseline")
    load.add_argument("--voltage-error-v", type=float, required=True)
    load.add_argument("--max-sample-us", type=float, required=True)
    load.add_argument("--min-capture-ms", type=float, required=True)
    load.add_argument("--min-current-step-a", type=float, required=True,
                      help="Minimum driver current rise sustained across the final loaded window")
    load.add_argument("--baseline-current-ms", type=float, default=5.0,
                      help="Initial pre-load averaging window")
    load.add_argument("--loaded-current-ms", type=float, default=15.0,
                      help="Final loaded averaging window, checked in three equal segments")
    load.add_argument("--current-error-a", type=float, default=0.0,
                      help="Worst current measurement error for each window mean")
    thermal = actions.add_parser("thermal-trace", help="Check sustained dual motor load and package temperatures")
    thermal.add_argument("file", type=Path)
    thermal.add_argument("--case-limit-c", type=float, nargs=2, required=True, metavar=("U405", "U406"))
    thermal.add_argument("--min-motor-rms-a", type=float, nargs=2, required=True, metavar=("LEFT", "RIGHT"))
    thermal.add_argument("--temperature-error-c", type=float, required=True)
    thermal.add_argument("--current-error-a", type=float, required=True)
    thermal.add_argument("--min-duration-s", type=float, required=True)
    thermal.add_argument("--max-sample-s", type=float, required=True)
    thermal.add_argument("--tail-s", type=float, required=True)
    thermal.add_argument("--max-tail-span-c", type=float, required=True)
    trip = actions.add_parser("driver-trip", help="Estimate the DRV8874 static chopping threshold")
    trip.add_argument("--resistor-ohm", type=float, nargs="+", required=True)
    trip.add_argument("--resistor-tolerance-pct", type=float, default=1.0)
    trip.add_argument("--vref-range-v", type=float, nargs=2, default=(3.234, 3.366), metavar=("LOW", "HIGH"))
    trip.add_argument("--required-peak-a", type=float, help="Required motor peak including measurement margin")
    trip.add_argument("--max-static-trip-a", type=float, help="Maximum allowed static chopping threshold")
    chop = actions.add_parser("driver-chop", help="Check a single fixed-direction DRV8874 chopping waveform")
    chop.add_argument("file", type=Path)
    chop.add_argument("--trip-range-a", type=float, nargs=2, required=True)
    chop.add_argument("--current-error-a", type=float, required=True)
    chop.add_argument("--drive-threshold-v", type=float, required=True)
    chop.add_argument("--low-output-max-v", type=float, default=1.0)
    chop.add_argument("--ipropi-margin-v", type=float, required=True)
    chop.add_argument("--max-sample-us", type=float, default=0.5)
    chop.add_argument("--off-window-us", type=float, nargs=2, default=(20.0, 30.0))
    chop.add_argument("--min-censored-off-us", type=float, default=2.0)
    peak = actions.add_parser("driver-load-peak", help="Extract sampled motor current peak from a dedicated load capture")
    peak.add_argument("file", type=Path)
    peak.add_argument("--current-error-a", type=float, required=True)
    peak.add_argument("--voltage-error-v", type=float, required=True)
    peak.add_argument("--min-driver-v", type=float, required=True)
    peak.add_argument("--min-active-ms", type=float, required=True)
    peak.add_argument("--max-sample-us", type=float, default=0.5)
    args = parser.parse_args()
    if any(isinstance(value, float) and (not isfinite(value) or value < 0) for value in vars(args).values()):
        parser.error("Numerical inputs must be finite and nonnegative")
    if args.action == "estimate":
        if args.logic_power_w <= 0 or args.logic_start_power_w == 0 or args.pack_open_v <= args.series_drop_v:
            parser.error("Use positive logic powers and a battery voltage above the series drop")
        if args.uvlo_sweep and args.logic_vin_start_floor_v is not None:
            parser.error("Use a measured UVLO sweep or a manual cold-start floor")
        motor_fields = (args.drive_path_mohm, args.motor_output_drop_v, args.motor_terminal_floor_v)
        if any(value is not None for value in motor_fields) and (None in motor_fields or args.motor_terminal_floor_v == 0):
            parser.error("Motor voltage estimate needs drive resistance, output drop and a positive motor terminal floor")
    if args.action in ("estimate", "load-trace"):
        if args.uvlo_sweep:
            if not (args.uvlo_voltage_error_v is not None and 0 < args.uvlo_voltage_error_v < 0.15 and
                    args.uvlo_margin_v is not None and args.uvlo_margin_v > 0):
                parser.error("UVLO sweeps require --uvlo-voltage-error-v below 0.15 V and a positive --uvlo-margin-v")
        elif args.uvlo_voltage_error_v is not None or args.uvlo_margin_v is not None:
            parser.error("UVLO error and margin require --uvlo-sweep")
    if any(getattr(args, name, None) == 0 for name in ("logic_vin_floor_v", "logic_vin_start_floor_v", "driver_limit_v")):
        parser.error("Voltage limits must be positive")
    if args.action == "uvlo-trace" and not (
            0 < 2 * args.voltage_error_v < args.max_step_v and args.min_hysteresis_v > 0 and
            (args.start_by_j1_v is None or 8.0 < args.start_by_j1_v <= 12.6)):
        parser.error("Use a positive voltage error below half the sweep step, a positive hysteresis limit, and a startup ceiling above 8 V and at most 12.6 V")
    if args.action == "harness-drop" and not (
            min(args.voltage_error_v, args.current_error_a, args.min_pack_step_a, args.max_sample_us) > 0 and
            args.window_ms > args.max_sample_us * 0.001 and
            (args.fuse_voltage_error_v is None or args.fuse_voltage_error_v > 0) and
            all(isfinite(limit) and limit > 0 for limit in args.max_fuse_drop_v or ())):
        parser.error("Use positive measurement errors and a current step, with sampling faster than the windows")
    if args.action == "regen-trace" and (min(args.driver_return_limit_a, args.pack_charge_limit_a,
            args.driver_limit_v, args.pack_limit_v, args.voltage_error_v, args.current_error_a, args.max_sample_us) <= 0 or
            args.min_capture_ms <= args.max_sample_us * .001):
        parser.error("Use positive limits and measurement errors, with sampling faster than the capture window")
    if args.action == "regen-trace" and (args.cell_limit_v == 0 or args.cell_voltage_error_v == 0):
        parser.error("Cell limits and cell measurement error must be positive")
    if args.action == "head-trace" and any(value == 0 for value in (
            args.battery_floor_v, args.digital_floor_v, args.analog_floor_v, args.radio_floor_v,
            args.bias_ripple_max_v, args.voltage_error_v, args.max_sample_us)):
        parser.error("Head voltage limits, error and sample interval must be positive")
    if args.action == "load-trace":
        if any(value <= 0 for value in (args.logic_5v_floor_v, args.logic_3v3_floor_v, args.driver_limit_v,
                                        args.voltage_error_v, args.max_sample_us, args.min_capture_ms,
                                        args.min_current_step_a)):
            parser.error("Load trace limits, error and capture intervals must be positive")
        if min(args.baseline_current_ms, args.loaded_current_ms / 3) <= args.max_sample_us * 0.001:
            parser.error("Each current averaging segment must be longer than the maximum sample interval")
        if args.driver_min_v is not None and not 0 < args.driver_min_v < args.driver_limit_v:
            parser.error("Driver bus floor must be positive and below the ceiling")
        if args.motor_terminal_min_v and not all(isfinite(v) and 0 < v < args.driver_limit_v for v in args.motor_terminal_min_v):
            parser.error("Motor terminal floors must be positive and below the driver ceiling")
        if args.motor_pwm_mean_min_v and not all(isfinite(v) and 0 < v < args.driver_limit_v for v in args.motor_pwm_mean_min_v):
            parser.error("Motor PWM mean floors must be positive and below the driver ceiling")
    if args.action == "thermal-trace":
        values = (*args.case_limit_c, *args.min_motor_rms_a, args.temperature_error_c, args.current_error_a,
                  args.min_duration_s, args.max_sample_s, args.tail_s, args.max_tail_span_c)
        if not all(isfinite(value) and value > 0 for value in values) or not (
                args.max_sample_s < args.tail_s <= args.min_duration_s and
                4 * args.temperature_error_c <= args.max_tail_span_c):
            parser.error("Use positive limits, a final window within the loaded duration, and a stability limit above the probe error")
    if args.action == "driver-chop":
        if not (all(isfinite(v) for v in (*args.trip_range_a, *args.off_window_us)) and
                0 < args.trip_range_a[0] < args.trip_range_a[1] and
                0 < args.min_censored_off_us <= args.off_window_us[0] < args.off_window_us[1] and
                0 < args.max_sample_us <= 0.5 and
                0 < args.low_output_max_v < args.drive_threshold_v and
                args.current_error_a > 0 and args.ipropi_margin_v > 0):
            parser.error("Use ordered positive bounds and a sample interval of at most 0.5 us")
    if args.action == "driver-load-peak" and not (0 < args.max_sample_us <= 0.5 and
            min(args.current_error_a, args.voltage_error_v, args.min_driver_v, args.min_active_ms) > 0):
        parser.error("Use positive measurement bounds and a sample interval of at most 0.5 us")
    try:
        result = {"estimate": estimate, "trace": trace, "regen-trace": regen_trace, "harness-drop": harness_drop,
                  "uvlo-trace": uvlo_trace, "head-trace": head_trace,
                  "load-trace": load_trace, "thermal-trace": thermal_trace,
                  "driver-trip": driver_trip_estimate, "driver-chop": driver_chop_trace,
                  "driver-load-peak": driver_load_peak}[args.action](args)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(bool(result.get("issues")))


if __name__ == "__main__":
    raise SystemExit(main())
