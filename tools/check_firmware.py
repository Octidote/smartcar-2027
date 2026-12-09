"""Build and exercise the portable competition firmware on a development PC."""

import argparse
import csv
from itertools import product
import json
from math import ceil, floor, isfinite
from pathlib import Path
import re
import subprocess
import sys
import tempfile


TURN_PROFILES = {
    "faster-yaw": ("-DBODY_YAW_GAIN_PER_S=3.0f", "-DBODY_MAX_YAW_RAD_S=2.35f"),
    "earlier-advance": ("-DBODY_ALIGNMENT_LIMIT_RAD=0.84f", "-DBODY_ALIGNMENT_RESUME_RAD=0.73f"),
    "later-advance": ("-DBODY_ALIGNMENT_LIMIT_RAD=0.58f", "-DBODY_ALIGNMENT_RESUME_RAD=0.48f"),
}
LAMP_GAP_SWEEP_INDEX = 11


def recorded_lamp_gaps(path, selected_orders, bound):
    from check_course_run import CONTROL_PERIOD_MS, LAMPS, interval, read_run, score, timed_events

    events = read_run(path)
    order = tuple(event[1] for event in events if event[0] == "on")
    if len(order) != LAMPS or len(set(order)) != LAMPS:
        raise ValueError("Replay needs recorded on events for five distinct lamps")
    digits = "".join(map(str, order))
    if selected_orders is not None and selected_orders != digits:
        raise ValueError(f"Event sheet needs a single matching sweep order ({digits})")
    score(events, order)
    if [event[:2] for event in events[:2 * LAMPS - 1]] != timed_events(order)[:-1]:
        raise ValueError("Replay needs each of the four preceding off events before the next on")
    gaps = {"lower": [], "nominal": [], "upper": []}
    for index in range(2, 2 * LAMPS, 2):
        prior, next_lamp = events[index - 1:index + 1]
        lower, upper = interval(prior, next_lamp)
        if not isfinite(upper) or upper > 1000:
            raise ValueError("Replay needs measured handover bounds within 0–1000 ms")
        nominal = next_lamp[2] - prior[2]
        gaps["lower"].append(CONTROL_PERIOD_MS * floor(lower / CONTROL_PERIOD_MS))
        gaps["nominal"].append(CONTROL_PERIOD_MS * floor(nominal / CONTROL_PERIOD_MS + 0.5))
        gaps["upper"].append(CONTROL_PERIOD_MS * ceil(upper / CONTROL_PERIOD_MS))
    if bound == "corners":
        return digits, list(product(*(sorted({lo, hi}) for lo, hi in zip(gaps["lower"], gaps["upper"], strict=True))))
    return digits, [tuple(gaps[bound])]


def surveyed_course(path):
    from survey_field import survey

    raw = json.loads(path.read_text(encoding="utf-8-sig"))
    report = survey(raw)
    if not report["pass"] or len(raw["lamps"]) != 5:
        raise ValueError("Course replay needs a passing practice survey with five lamps and a valid start")
    field = report["field_profile"]
    start = report["start"]
    values = [field[k] for k in ("width_m", "length_m", "boundary_margin_m")]
    values += [start[k] for k in ("start_x_m", "start_y_m", "start_heading_rad",
                                 "start_position_error_m", "start_heading_error_rad")]
    values.extend(raw["lamps"][str(i)][axis] for i in range(1, 6) for axis in ("x_m", "y_m"))
    return ",".join(map(str, values))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc", help="GCC-compatible compiler")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--sweep-courses", action="store_const", const="--sweep-courses", dest="mode",
                       help="Emit CSV for all 120 lamp orders on each test layout")
    modes.add_argument("--course-sensitivity", action="store_const", const="--course-sensitivity", dest="mode",
                       help="Compare gyro and wheel uncertainty bounds on the four difficult orders")
    modes.add_argument("--head-yaw-sensitivity", action="store_const", const="--head-yaw-sensitivity", dest="mode",
                       help="Compare modeled dynamic head-to-body yaw limits on five orders")
    modes.add_argument("--alias-diagnostic", action="store_const", const="--alias-diagnostic", dest="mode",
                       help="Test the 100 kS/s optical bench build")
    parser.add_argument("--sweep-profile", choices=("baseline", "gyro", "wheels", "combined", "edge_dynamics",
                                                    "constant_gyro_scale", "constant_wheel_scale", "gyro_rate_integral"),
                        help="Odometry and stopping bounds for --sweep-courses (default: baseline)")
    parser.add_argument("--sweep-scenario", choices=("nominal", "offset", "delayed_outage", "wheel_slip",
                                                     "narrow_trigger", "narrow_trigger_head", "narrow_trigger_head_late_outage"),
                        help="Injected conditions for --sweep-courses (default: nominal)")
    geometry = parser.add_mutually_exclusive_group()
    geometry.add_argument("--sweep-layouts", choices=("standard", "edge", "rectangular"),
                          help="Layouts A/B, square edge layouts C/D, or rectangular layouts E/F")
    geometry.add_argument("--sweep-survey", type=Path, help="Use the measured geometry in a five-lamp field survey")
    parser.add_argument("--sweep-pursuit-mps", type=float, help="Modeled pursuit cap with no target range (0.10–0.50 m/s)")
    parser.add_argument("--sweep-brake-mps2", type=float,
                        help="Deceleration bound used by the course planner (0.05–2.00 m/s²)")
    parser.add_argument("--sweep-coast-mps2", type=float,
                        help="Simulated wheel deceleration after withdrawal of torque (0.05–2.00 m/s²)")
    parser.add_argument("--sweep-reverse-timeout-ms", type=int, metavar="600..5000",
                        help="Reverse timeout for the simulated coast test")
    parser.add_argument("--sweep-orders", metavar="12345[,34512...]",
                        help="Run only the specified lamp orders on each selected layout")
    parser.add_argument("--sweep-bench-clearance", action="store_true",
                        help="Use the RT1186 bench footprint and field margin in the course sweep")
    parser.add_argument("--sweep-interior-arc", action="store_true",
                        help="Test steering farther inside the field on near-parallel approaches")
    parser.add_argument("--sweep-field-diagnostics", action="store_true",
                        help="Append field reserves, final ball and estimated pose, and nearest target distance for unfinished runs")
    parser.add_argument("--sweep-turn-profile", choices=TURN_PROFILES,
                        help="Build a host-only alternative for steering and lamp handover comparison")
    parser.add_argument("--sweep-preserve-lock-on-overspeed", action="store_true",
                        help="Test keeping an established optical lock during a field overspeed hold")
    parser.add_argument("--sweep-switch-splice", action="store_true",
                        help="Simulate a 4 ms ADC observation spanning a zero-gap lamp change")
    parser.add_argument("--sweep-bearing-check", action="store_true",
                        help="Enable the experimental within-window optical bearing filter in a switch-splice sweep")
    gap_source = parser.add_mutually_exclusive_group()
    gap_source.add_argument("--sweep-lamp-gap-ms", type=int, metavar="0..1000",
                            help="Time from extinguishing one lamp to lighting the next")
    gap_source.add_argument("--sweep-lamp-events", type=Path, help="Replay the four gaps from a five-lamp event sheet")
    parser.add_argument("--sweep-lamp-gap-bound", choices=("lower", "nominal", "upper", "corners"),
                        help="Replay lower, recorded, upper or all combinations of per-switch endpoints")
    parser.add_argument("--sweep-handover-outage", metavar="SWITCH,DURATION_MS",
                        help="Replace the fixed-time blackout with one at the specified lamp handover (1–4, 200–1000 ms)")
    args = parser.parse_args()
    if args.sweep_profile and args.mode != "--sweep-courses":
        parser.error("--sweep-profile requires --sweep-courses")
    if args.sweep_scenario and args.mode != "--sweep-courses":
        parser.error("--sweep-scenario requires --sweep-courses")
    if args.sweep_layouts and args.mode != "--sweep-courses":
        parser.error("--sweep-layouts requires --sweep-courses")
    if args.sweep_survey and args.mode != "--sweep-courses":
        parser.error("--sweep-survey requires --sweep-courses")
    if args.sweep_bench_clearance and args.mode != "--sweep-courses":
        parser.error("--sweep-bench-clearance requires --sweep-courses")
    if args.sweep_interior_arc and (not (args.sweep_bench_clearance or args.sweep_survey) or args.sweep_coast_mps2 is None):
        parser.error("--sweep-interior-arc requires --sweep-coast-mps2 and bench clearance or a survey")
    if args.sweep_field_diagnostics and args.mode != "--sweep-courses":
        parser.error("--sweep-field-diagnostics requires --sweep-courses")
    if args.sweep_turn_profile and (args.mode != "--sweep-courses" or args.sweep_coast_mps2 is None):
        parser.error("--sweep-turn-profile requires --sweep-courses and --sweep-coast-mps2")
    if args.sweep_preserve_lock_on_overspeed and (args.mode != "--sweep-courses" or args.sweep_coast_mps2 is None):
        parser.error("--sweep-preserve-lock-on-overspeed requires --sweep-courses and --sweep-coast-mps2")
    if args.sweep_switch_splice and (args.mode != "--sweep-courses" or args.sweep_coast_mps2 is None or
                                     args.sweep_lamp_gap_ms not in (None, 0) or args.sweep_lamp_events is not None or
                                     args.sweep_handover_outage is not None):
        parser.error("--sweep-switch-splice requires a coasting course sweep with zero lamp gap and fixed-time outage")
    if args.sweep_bearing_check and not args.sweep_switch_splice:
        parser.error("--sweep-bearing-check requires --sweep-switch-splice")
    if args.sweep_lamp_gap_ms is not None and (args.mode != "--sweep-courses" or not 0 <= args.sweep_lamp_gap_ms <= 1000):
        parser.error("--sweep-lamp-gap-ms requires --sweep-courses and a gap from 0 to 1000 ms")
    if args.sweep_lamp_events is not None and args.mode != "--sweep-courses":
        parser.error("--sweep-lamp-events requires --sweep-courses")
    if args.sweep_lamp_gap_bound is not None and args.sweep_lamp_events is None:
        parser.error("--sweep-lamp-gap-bound requires --sweep-lamp-events")
    if args.sweep_handover_outage is not None:
        outage = re.fullmatch(r"[1-4],([0-9]{3,4})", args.sweep_handover_outage)
        if (args.mode != "--sweep-courses" or not outage or not 200 <= int(outage[1]) <= 1000 or
                int(outage[1]) % 5):
            parser.error("--sweep-handover-outage requires --sweep-courses, switch 1–4 and duration 200–1000 ms in 5 ms steps")
    if args.sweep_pursuit_mps is not None and (args.mode != "--sweep-courses" or not 0.1 <= args.sweep_pursuit_mps <= 0.5):
        parser.error("--sweep-pursuit-mps requires --sweep-courses and a cap from 0.10 to 0.50 m/s")
    if args.sweep_brake_mps2 is not None and (args.mode != "--sweep-courses" or not 0.05 <= args.sweep_brake_mps2 <= 2.0):
        parser.error("--sweep-brake-mps2 requires --sweep-courses and a bound from 0.05 to 2.00 m/s²")
    if args.sweep_coast_mps2 is not None and (args.mode != "--sweep-courses" or not 0.05 <= args.sweep_coast_mps2 <= 2.0):
        parser.error("--sweep-coast-mps2 requires --sweep-courses and a deceleration from 0.05 to 2.00 m/s²")
    if args.sweep_reverse_timeout_ms is not None and (
            args.sweep_coast_mps2 is None or not 600 <= args.sweep_reverse_timeout_ms <= 5000):
        parser.error("--sweep-reverse-timeout-ms requires simulated coasting and a timeout from 600 to 5000 ms")
    if args.sweep_orders is not None:
        orders = args.sweep_orders.split(",")
        if (args.mode != "--sweep-courses" or len(set(orders)) != len(orders) or
                any(not re.fullmatch(r"[1-5]{5}", order) or len(set(order)) != 5 for order in orders)):
            parser.error("--sweep-orders needs unique permutations of 12345 and --sweep-courses")
    sweep_order = args.sweep_orders
    sweep_gaps = args.sweep_lamp_gap_ms
    gap_cases = None
    survey_geometry = None
    if args.sweep_survey is not None:
        try:
            survey_geometry = surveyed_course(args.sweep_survey)
        except (OSError, ValueError) as error:
            parser.error(str(error))
    if args.sweep_lamp_events is not None:
        bound = args.sweep_lamp_gap_bound or "nominal"
        try:
            sweep_order, gap_cases = recorded_lamp_gaps(args.sweep_lamp_events, sweep_order, bound)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        if bound == "corners":
            print(f"Recorded lamp order {sweep_order}, replaying {len(gap_cases)} endpoint combinations", file=sys.stderr)
        else:
            sweep_gaps = ",".join(map(str, gap_cases[0]))
            print(f"Recorded lamp order {sweep_order}, {bound} gaps (ms): {sweep_gaps}", file=sys.stderr)
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="smartcar-check-") as build_dir:
        binary = Path(build_dir) / "firmware_check.exe"
        subprocess.run([
            args.cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion",
            "-Wshadow", "-pedantic", "-Ifirmware/body", "-Ifirmware/head", "-Ifirmware/common",
            *TURN_PROFILES.get(args.sweep_turn_profile, ()),
            *(["-DTEST_SWEEP_PRESERVE_LOCK_ON_OVERSPEED"] if args.sweep_preserve_lock_on_overspeed else []),
            *(["-DTEST_SWEEP_SWITCH_SPLICE"] if args.sweep_switch_splice else []),
            *(["-DTEST_SWEEP_BEARING_CHECK"] if args.sweep_bearing_check else []),
            *(["-DHEAD_BENCH_ALIAS_DIAGNOSTIC"] if args.mode == "--alias-diagnostic" else []),
            "firmware/body/mission.c", "firmware/body/drive_control.c",
            "firmware/body/wheel_drive.c",
            "firmware/body/odometry.c", "firmware/body/navigation.c", "firmware/body/navigation_trace.c",
            "firmware/body/beacon_range.c",
            "firmware/body/rt1186_navigation_bench.c",
            "firmware/body/field_limit.c", "firmware/body/imu.c",
            "firmware/head/beacon.c", "firmware/head/observation_link.c",
            "firmware/head/head_battery.c",
            "firmware/common/head_link.c", "test/firmware_check.c", "-lm", "-o", str(binary),
        ], cwd=root, check=True)
        command = [str(binary)]
        if args.mode:
            command.append(args.mode)
        sweep_values = [args.sweep_profile, args.sweep_scenario, args.sweep_layouts,
                        args.sweep_pursuit_mps, args.sweep_brake_mps2, args.sweep_coast_mps2,
                        args.sweep_reverse_timeout_ms, sweep_order,
                        "bench_clearance" if args.sweep_bench_clearance or survey_geometry is not None else None,
                        "interior_arc" if args.sweep_interior_arc else None,
                        "field_diagnostics" if args.sweep_field_diagnostics else None,
                        sweep_gaps, survey_geometry, args.sweep_handover_outage]
        if args.sweep_lamp_gap_bound == "corners":
            sweep_values[LAMP_GAP_SWEEP_INDEX] = "0"
        gap_argument_index = len(command) + LAMP_GAP_SWEEP_INDEX
        while sweep_values and sweep_values[-1] is None:
            sweep_values.pop()
        defaults = {0: "baseline", 1: "nominal", 2: "standard"}
        command.extend(str(value) if value is not None else defaults.get(index, "default")
                       for index, value in enumerate(sweep_values))
        if args.sweep_lamp_gap_bound != "corners":
            subprocess.run(command, cwd=root, check=True)
            return
        writer = csv.writer(sys.stdout, lineterminator="\n")
        for index, gaps in enumerate(gap_cases):
            run_command = command.copy()
            run_command[gap_argument_index] = ",".join(map(str, gaps))
            output = subprocess.check_output(run_command, cwd=root, text=True)
            rows = csv.reader(output.splitlines())
            header = next(rows)
            if index == 0:
                writer.writerow((*header, "gap1_ms", "gap2_ms", "gap3_ms", "gap4_ms"))
            writer.writerows((*row, *gaps) for row in rows)


if __name__ == "__main__":
    main()
