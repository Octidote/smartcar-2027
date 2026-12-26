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
    # Host-only variants. Keep the existing angular rate limit and all stopping gates.
    "arc-10": ("-DBODY_INTERIOR_ARC_FACTOR=0.10f",),
    "arc-20": ("-DBODY_INTERIOR_ARC_FACTOR=0.20f",),
    "arc-30": ("-DBODY_INTERIOR_ARC_FACTOR=0.30f",),
    "gain-2": ("-DBODY_YAW_GAIN_PER_S=2.0f",),
    "gain-4": ("-DBODY_YAW_GAIN_PER_S=4.0f",),
    "gain-6": ("-DBODY_YAW_GAIN_PER_S=6.0f",),
    "gain-8": ("-DBODY_YAW_GAIN_PER_S=8.0f",),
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
    parser.add_argument("--reject-10k", action="store_true",
                        help="Test the 160 kS/s trigger rejection and carrier phase candidate")
    parser.add_argument("--weak-carrier", action="store_true",
                        help="Host-only coherent fallback for 4 ms windows, includes --reject-10k")
    parser.add_argument("--phase-pool", action="store_true",
                        help="Host-only shared carrier drift estimate across photodiodes, includes --weak-carrier")
    parser.add_argument("--sweep-bearing-errors", action="store_true",
                        help="Trace large bearing errors to stderr for a single UART lamp order")
    parser.add_argument("--sweep-approach-trace", action="store_true",
                        help="Trace each 5 ms control tick inside 300 mm to stderr for one UART order")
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
    parser.add_argument("--sweep-uart", choices=("fixed", "jitter"),
                        help="4 ms optical windows, 5 ms control, default UART arrival after 2 ms or 1/2/3/2 ms")
    parser.add_argument("--sweep-uart-ms", type=int, choices=(1,2,3),
                        help="Transport delay centre in ms (default 2). Jitter adds -1/0/+1/0 ms.")
    parser.add_argument("--sweep-uart-phase", type=int, choices=range(4),
                        help="Shift optical capture start by 0 to 3 ms against the body clock")
    parser.add_argument("--stream-150k", action="store_true", help="Use continuous 150 kS/s in the 4 ms UART model")
    parser.add_argument("--stream-coherent", action="store_true", help="Host-only weak 4 ms coherent recovery trial")
    parser.add_argument("--phase-margin", action="store_true", help="Require a 3 percent advantage for an alias")
    parser.add_argument("--scan-phase", action="store_true", help="Host-only sequential-channel image veto")
    parser.add_argument("--weak-guard",type=int,choices=(12,18,24),
                        help="Host-only weak bearing jump check over the most recent two observations")
    parser.add_argument("--sweep-clock", action="store_true", help="Host-only 82/80/78 tick sampling with image rejection")
    parser.add_argument("--stream-stagger", action="store_true", help="Simulate 80/81/79 tick sampling on the host")
    parser.add_argument("--stream-tail", action="store_true", help="Host-only last-block consistency check")
    parser.add_argument("--finish-batch", action="store_true", help="Trace final crossing and delivered sample times per layout and order")
    parser.add_argument("--finish-trace", action="store_true", help="Trace the first 60 ms after simulated final crossing")
    parser.add_argument("--stream-reasons", action="store_true",
                        help="Write near-lamp decoder decisions as CSV on stderr for one 150 kS/s order")
    parser.add_argument("--scan-step-ns", type=int, help="150 kS/s experiment: time between ADC channels in ns")
    parser.add_argument("--bench160-step-ns", type=int,
                        help="160 kS/s bench detector, modeled channel spacing in ns on a simulated link")
    parser.add_argument("--sweep-fixed-poses", action="store_true",
                        help="Use the optical model at stationary distances and bearings, without route feedback")
    parser.add_argument("--sweep-turn-profile", choices=TURN_PROFILES,
                        help="Build a host-only alternative for steering and lamp handover comparison")
    parser.add_argument("--sweep-preserve-lock-on-overspeed", action="store_true",
                        help="Test keeping an established optical lock during a field overspeed hold")
    parser.add_argument("--sweep-switch-splice", action="store_true",
                        help="Simulate a 4 ms ADC observation spanning a zero-gap lamp change")
    parser.add_argument("--sweep-bearing-check", action="store_true",
                        help="Enable the experimental within-window optical bearing filter in a switch-splice sweep")
    shell_input = parser.add_mutually_exclusive_group()
    shell_input.add_argument("--sweep-shell-retention", type=float,
                             help="Modeled carrier fraction when the sightline crosses the shell (0–1)")
    shell_input.add_argument("--sweep-shell-replay", nargs=2, metavar=("REPORT", "intact|seam"),
                             help="Use a measured comparison fraction from check_near_beacon.py")
    parser.add_argument("--sweep-head-pitch-deg", type=float,
                        help="Fixed modeled head pitch, positive when the front rises (-15–15 degrees)")
    parser.add_argument("--sweep-pitch-wave", nargs=2, type=float, metavar=("AMPLITUDE_DEG", "HZ"),
                        help="Add sinusoidal head rocking to the fixed pitch, total excursion within ±15 degrees")
    parser.add_argument("--sweep-wedge-deg", type=float, help="Fixed board angle relative to the carriage (after leveling if used), UART sweep only")
    parser.add_argument("--sweep-mount-deg", type=float, nargs=2, metavar=("ACTUAL", "CONFIGURED"),
                        help="Head D1 yaw in body coordinates and navigation calibration in degrees")
    parser.add_argument("--sweep-emitter-mm", type=float, help="Modeled optical source height above floor, 0..15 mm")
    parser.add_argument("--window-edge", choices=("stock","mild","medium","wide","extra","wide-cut","extra-cut"),
                        help="Apply PCB2 routed-edge shadowing to direct carrier rays")
    parser.add_argument("--shadow-retained", type=float, help="Fraction of carrier retained along obstructed rays")
    parser.add_argument("--sweep-crossing-mm", type=float, help="Hypothetical horizontal trigger radius, 1..130 mm")
    parser.add_argument("--sweep-dwell-ms", type=int, help="Hypothetical trigger tick budget, 5..200 ms in steps of 5")
    parser.add_argument("--sweep-level-ms", type=float,
                        help="Counter-rotate PCB2 around its centre with this first-order time constant (0 = ideal)")
    parser.add_argument("--sweep-half-angle-deg", type=float,
                        help="Use 3D incidence and a cosine-power lobe with this half-sensitivity angle")
    parser.add_argument("--sweep-shell-diameter-mm", type=int, choices=(240, 250),
                        help="Use the corresponding head mounting geometry in the shell optics comparison")
    parser.add_argument("--sweep-head-rise-mm", type=float,
                        help="Raise the modeled optical board above its stock height (0–10 mm)")
    parser.add_argument("--sweep-head-min-amplitude", type=float, metavar="ADC_COUNTS",
                        help="Evaluate a simulated optical carrier threshold without changing the head firmware")
    parser.add_argument("--sweep-head-min-tone-fraction", type=float, metavar="FRACTION",
                        help="Compare the fraction of block energy required at 40 kHz, with the carrier phase check")
    parser.add_argument("--sweep-head-background", type=float, metavar="ADC_COUNTS",
                        help="Set the 10 kHz interference amplitude in simulated optical input")
    gap_source = parser.add_mutually_exclusive_group()
    gap_source.add_argument("--sweep-lamp-gap-ms", type=int, metavar="0..1000",
                            help="Time from extinguishing one lamp to lighting the next")
    gap_source.add_argument("--sweep-lamp-events", type=Path, help="Replay the four gaps from a five-lamp event sheet")
    parser.add_argument("--sweep-lamp-gap-bound", choices=("lower", "nominal", "upper", "corners"),
                        help="Replay lower, recorded, upper or all combinations of per-switch endpoints")
    parser.add_argument("--sweep-handover-outage", metavar="SWITCH,DURATION_MS",
                        help="Replace the fixed-time blackout with one at the specified lamp handover (1–4, 200–1000 ms)")
    args = parser.parse_args()
    if args.stream_coherent and not args.stream_150k:
        parser.error("--stream-coherent needs --stream-150k")
    if args.stream_tail and (not args.stream_coherent or args.stream_reasons):
        parser.error("--stream-tail needs --stream-coherent without --stream-reasons")
    if args.finish_batch and (not args.sweep_mount_deg or not args.sweep_orders or args.finish_trace
                              or args.sweep_bearing_errors or args.sweep_approach_trace or args.stream_reasons
                              or args.sweep_lamp_events or args.sweep_shell_replay or args.sweep_survey
                              or args.sweep_coast_mps2 is None or not args.sweep_uart):
        parser.error("--finish-batch needs orders, mount, coast and UART without competing traces or replays")
    if args.finish_trace and (not args.sweep_mount_deg or not args.sweep_orders or "," in args.sweep_orders
                              or args.sweep_bearing_errors or args.sweep_approach_trace or args.stream_reasons):
        parser.error("--finish-trace needs one order with --sweep-mount-deg and no competing stderr trace")
    if args.phase_margin and not args.scan_phase:
        parser.error("--phase-margin requires --scan-phase")
    if args.scan_phase and (not args.stream_coherent or args.scan_step_ns is None or
                            not 500 <= args.scan_step_ns <= 750 or args.stream_reasons):
        parser.error("--scan-phase requires coherent mode, 500..750 ns steps and no reason trace")
    if args.weak_guard and (not args.sweep_clock or not args.sweep_uart or
                            args.sweep_fixed_poses or args.stream_reasons or args.scan_phase or
                            args.sweep_mount_deg is None):
        parser.error("--weak-guard needs sweep clock UART routes with mount and no phase check")
    if args.sweep_clock:
        if args.stream_stagger or args.scan_step_ns is None or not 0 <= args.scan_step_ns <= 812:
            parser.error("--sweep-clock needs a 0..812 ns step and cannot use --stream-stagger")
        args.stream_stagger = True
    if args.stream_stagger and (not args.stream_coherent or args.scan_step_ns is None or args.scan_step_ns > 822):
        parser.error("--stream-stagger needs --stream-coherent and --scan-step-ns 0..822")
    if args.stream_reasons and (not args.stream_150k or not args.sweep_orders or "," in args.sweep_orders
                               or args.sweep_approach_trace or args.sweep_bearing_errors or args.sweep_shell_replay
                               or args.sweep_lamp_events or args.sweep_shell_retention is None
                               or args.sweep_half_angle_deg is None):
        parser.error("--stream-reasons needs one 150 kS/s order with shell retention and half angle, no other trace")
    if args.sweep_approach_trace and (not args.sweep_uart or not args.sweep_orders or
            "," in args.sweep_orders or args.sweep_bearing_errors or args.sweep_lamp_gap_bound == "corners"
            or args.sweep_shell_replay or args.sweep_lamp_events):
        parser.error("--sweep-approach-trace needs a single UART order without other stderr reports")
    if args.sweep_bearing_errors and (not args.sweep_uart or not args.sweep_orders or
                                     "," in args.sweep_orders or args.sweep_lamp_gap_bound == "corners"):
        parser.error("--sweep-bearing-errors requires --sweep-uart and one --sweep-orders entry")
    if args.bench160_step_ns is not None and (not args.sweep_uart or args.stream_150k or args.weak_carrier or
            args.phase_pool or args.sweep_head_min_amplitude is not None or args.sweep_head_min_tone_fraction is not None or
            args.sweep_bearing_check or not args.reject_10k or not 0 < args.bench160_step_ns <= 781):
        parser.error("--bench160-step-ns needs a UART sweep with --reject-10k, no overrides and 1..781 ns spacing")
    if args.scan_step_ns is not None and (not args.stream_150k or not 0 <= args.scan_step_ns <= 833):
        parser.error("--scan-step-ns needs --stream-150k and 0..833 ns to fit eight slots per scan")
    if args.stream_150k and (not args.sweep_uart or args.weak_carrier or args.phase_pool or
                            args.sweep_head_min_amplitude is not None or args.sweep_head_min_tone_fraction is not None
                            or args.sweep_bearing_check or args.reject_10k):
        parser.error("--stream-150k requires --sweep-uart without other decoders or threshold overrides")
    if args.phase_pool:
        args.weak_carrier = True
    if args.weak_carrier:
        if args.mode and (not args.sweep_uart or args.sweep_head_min_amplitude is not None or
                          args.sweep_head_min_tone_fraction is not None or args.sweep_bearing_check):
            parser.error("--weak-carrier needs bench checks or a 4 ms UART sweep with standard thresholds")
        args.reject_10k = True
    if args.sweep_uart and (args.mode != "--sweep-courses" or args.sweep_switch_splice):
        parser.error("--sweep-uart needs a course sweep and already simulates lamp transitions")
    if args.sweep_uart_ms is not None and (not args.sweep_uart or
            (args.sweep_uart_ms == 1 and args.sweep_uart == "jitter")):
        parser.error("--sweep-uart-ms needs UART and a minimum delivery time of at least 1 ms")
    if args.sweep_uart_phase is not None and not args.sweep_uart:
        parser.error("--sweep-uart-phase requires --sweep-uart")
    if args.sweep_fixed_poses and (not args.sweep_uart or args.sweep_uart_phase is not None or
            args.sweep_shell_retention is None or args.sweep_half_angle_deg is None or
            args.sweep_orders or args.sweep_survey or args.sweep_lamp_events):
        parser.error("--sweep-fixed-poses needs --sweep-uart, shell retention and half angle without route selection")
    if args.reject_10k and args.mode not in (None, "--sweep-courses"):
        parser.error("--reject-10k supports bench checks or a course sweep")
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
    amplitude = args.sweep_head_min_amplitude
    if amplitude is not None and (args.mode != "--sweep-courses" or not 1.0 <= amplitude <= 4095.0):
        parser.error("--sweep-head-min-amplitude needs a course sweep and a threshold from 1 to 4095 ADC counts")
    tone_fraction = args.sweep_head_min_tone_fraction
    if tone_fraction is not None and (args.mode != "--sweep-courses" or not 0 < tone_fraction <= 1.0):
        parser.error("--sweep-head-min-tone-fraction needs a course sweep and a fraction in (0, 1]")
    background = args.sweep_head_background
    if background is not None and (args.mode != "--sweep-courses" or args.sweep_switch_splice or not 0 <= background <= 4095):
        parser.error("--sweep-head-background needs a course sweep without switch splice and 0 to 4095 ADC counts")
    if args.sweep_preserve_lock_on_overspeed and (args.mode != "--sweep-courses" or args.sweep_coast_mps2 is None):
        parser.error("--sweep-preserve-lock-on-overspeed requires --sweep-courses and --sweep-coast-mps2")
    if args.sweep_switch_splice and (args.mode != "--sweep-courses" or args.sweep_coast_mps2 is None or
                                     args.sweep_lamp_gap_ms not in (None, 0) or args.sweep_lamp_events is not None or
                                     args.sweep_handover_outage is not None):
        parser.error("--sweep-switch-splice requires a coasting course sweep with zero lamp gap and fixed-time outage")
    if args.sweep_bearing_check and not (args.sweep_switch_splice or args.sweep_uart):
        parser.error("--sweep-bearing-check requires --sweep-switch-splice or --sweep-uart")
    retention = args.sweep_shell_retention
    if args.sweep_shell_replay:
        report_path, state = args.sweep_shell_replay
        try:
            if state not in ("intact", "seam"):
                raise ValueError("Replay state must be intact or seam")
            report = json.loads(Path(report_path).read_text(encoding="utf-8-sig"))
            if report["capture_issues"] != [] or not report["replay_poses"]:
                raise ValueError("Replay report needs completed and selected measured poses")
            retention = report["replay_retention"][state]
            if type(retention) not in (int, float) or not 0 <= retention <= 1:
                raise ValueError("Replay fraction must be a number between 0 and 1")
            rises = {report["poses"][pose].get("pcb_rise_mm") for pose in report["replay_poses"]}
            if len(rises) != 1:
                raise ValueError("Replay poses must use one PCB height")
            measured_rise = rises.pop()
            if measured_rise is not None:
                if type(measured_rise) not in (int, float) or not 0 <= measured_rise <= 10:
                    raise ValueError("Replay PCB rise must be a number between 0 and 10 mm")
                if args.sweep_head_rise_mm is not None and args.sweep_head_rise_mm != measured_rise:
                    raise ValueError("Requested head rise differs from the measurement report")
                args.sweep_head_rise_mm = measured_rise
        except (OSError, KeyError, TypeError, ValueError) as error:
            parser.error(f"Invalid near-beacon report: {error}")
        print(f"Using {state} carrier fraction {retention:g} from {report_path}", file=sys.stderr)
    shell_optics = []
    if args.shadow_retained is not None and (not args.window_edge or not 0 <= args.shadow_retained <= 1):
        parser.error("Use --shadow-retained 0..1 with --window-edge")
    if args.window_edge and (args.sweep_half_angle_deg is None or args.sweep_shell_retention is None
                             or args.sweep_shell_replay or not args.sweep_uart):
        parser.error("--window-edge requires UART, simulated shell retention and a half angle")
    if any(x is not None for x in (args.sweep_mount_deg, args.sweep_emitter_mm,
                                   args.sweep_crossing_mm, args.sweep_dwell_ms)):
        if (args.mode != "--sweep-courses" or not args.sweep_uart or args.sweep_fixed_poses or
                args.sweep_profile != "gyro_rate_integral" or args.sweep_scenario != "narrow_trigger_head" or
                args.sweep_shell_retention is None or args.sweep_shell_replay or args.sweep_lamp_events):
            parser.error("Mount and beacon trials require simulated narrow_trigger_head gyro_rate_integral UART courses with shell retention")
        if args.sweep_mount_deg is not None and not all(-180 <= a <= 180 for a in args.sweep_mount_deg):
            parser.error("Mount angles must be in -180..180 degrees")
        if args.sweep_emitter_mm is not None and not 0 <= args.sweep_emitter_mm <= 15:
            parser.error("Emitter height must be in 0..15 mm")
        if args.sweep_crossing_mm is not None and not 1 <= args.sweep_crossing_mm <= 130:
            parser.error("Modeled radius must be in 1..130 mm")
        if args.sweep_dwell_ms is not None and (not 5 <= args.sweep_dwell_ms <= 200 or args.sweep_dwell_ms % 5):
            parser.error("Modeled dwell must be in 5..200 ms in steps of 5")
    if retention is not None:
        pitch = args.sweep_head_pitch_deg or 0.0
        rise = args.sweep_head_rise_mm or 0.0
        wave, hz = args.sweep_pitch_wave or (0.0, 1.0)
        tau = args.sweep_level_ms
        if args.sweep_wedge_deg is not None and (not args.sweep_uart or
                                                 not -10 <= args.sweep_wedge_deg <= 10):
            parser.error("Use a fixed -10..10 degree wedge with UART")
        half_angle = args.sweep_half_angle_deg
        if not (0 <= wave <= 15 - abs(pitch) and 0 < hz <= 10):
            parser.error("Head pitch excursion must stay within ±15 degrees, wave frequency in (0,10] Hz")
        if tau is not None and not 0 <= tau <= 1000:
            parser.error("PCB levelling time constant must be 0–1000 ms")
        if half_angle is not None and not 0 < half_angle < 90:
            parser.error("Half-sensitivity angle must be between 0 and 90 degrees, exclusive")
        if (args.mode != "--sweep-courses" or args.sweep_switch_splice or
                not 0 <= retention <= 1 or not -15 <= pitch <= 15 or not 0 <= rise <= 10):
            parser.error("Shell optics needs a course sweep, no switch splice, retention 0–1, pitch ±15°, and rise 0–10 mm")
        from build_mechanical_model import CasterJoint, HEAD_STANDOFF_HEIGHT, PCB_THICKNESS, Spec, head_interface

        spec = Spec(diameter=float(args.sweep_shell_diameter_mm or 240))
        pcb_top = CasterJoint(spec.outside, spec.head_roller_pitch, 0).top + HEAD_STANDOFF_HEIGHT + PCB_THICKNESS + rise
        centers = ",".join("{" + ",".join(map(str, (x / 1000, y / 1000, (pcb_top + height) / 1000))) + "}"
                           for _, x, y, _, height in head_interface()["windows"])
        shell_optics = [f"-DTEST_SWEEP_SHELL_RETENTION={retention!r}",
                        f"-DTEST_SWEEP_HEAD_PITCH_DEG={pitch!r}",
                        f"-DTEST_SWEEP_SHELL_RADIUS_M={spec.outside / 1000!r}",
                        "-DTEST_SWEEP_HEAD_WINDOWS={" + centers + "}"]
        shell_optics.extend([f"-DTEST_SWEEP_WAVE_DEG={wave!r}", f"-DTEST_SWEEP_WAVE_HZ={hz!r}",
                             f"-DTEST_SWEEP_PIVOT_M={(pcb_top - PCB_THICKNESS / 2) / 1000!r}"])
        if tau is not None:
            shell_optics.append(f"-DTEST_SWEEP_LEVEL_MS={tau!r}")
        if args.sweep_wedge_deg is not None:
            shell_optics.append(f"-DTEST_SWEEP_WEDGE_DEG={args.sweep_wedge_deg!r}")
        if args.sweep_mount_deg is not None:
            actual, configured = args.sweep_mount_deg
            if args.finish_batch:
                shell_optics.append("-DTEST_FINISH_BATCH")
            if args.finish_trace:
                shell_optics.append("-DTEST_FINISH_TRACE")
            shell_optics += [f"-DTEST_MOUNT_DEG={actual!r}", f"-DTEST_CALIBRATED_DEG={configured!r}"]
        if args.sweep_emitter_mm is not None:
            shell_optics.append(f"-DTEST_EMITTER_M={args.sweep_emitter_mm / 1000!r}")
        if args.sweep_crossing_mm is not None:
            shell_optics.append(f"-DTEST_CROSSING_M={args.sweep_crossing_mm / 1000!r}")
        if args.sweep_dwell_ms is not None:
            shell_optics.append(f"-DTEST_DWELL_TICKS={args.sweep_dwell_ms // 5}u")
        if half_angle is not None:
            shell_optics.append(f"-DTEST_SWEEP_HALF_ANGLE={half_angle!r}")
    elif any(value is not None for value in (args.sweep_head_pitch_deg, args.sweep_shell_diameter_mm,
                                              args.sweep_head_rise_mm, args.sweep_pitch_wave,
                                              args.sweep_level_ms, args.sweep_half_angle_deg, args.sweep_wedge_deg)):
        parser.error("Head optics options require --sweep-shell-retention or --sweep-shell-replay")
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
        stream = []
        if args.bench160_step_ns is not None:
            stream.extend(["-DHEAD_BENCH_QUEUED",f"-DTEST_BENCH160_STEP_NS={args.bench160_step_ns}"])
        if args.window_edge:
            from compare_edge_courses import write_geometry
            write_geometry(Path(build_dir),args.window_edge)
            stream.extend(["-DTEST_WINDOW_EDGE",f"-DTEST_SHADOW_RETAINED={args.shadow_retained or 0.0!r}",
                           "-I",str(build_dir)])
        if args.stream_150k:
            stream.append("-DTEST_RATE150")
            if args.weak_guard:
                stream.append(f"-DTEST_WEAK_GUARD={args.weak_guard}")
            reasons = ["-DTEST_STREAM_REASONS"] if args.stream_reasons else []
            if args.stream_coherent:
                reasons.append("-DTEST_STREAM_COHERENT")
            if args.scan_phase:
                reasons.append("-DTEST_SCAN_PHASE")
                if args.phase_margin:
                    reasons.append("-DTEST_PHASE_MARGIN")
            if args.stream_stagger:
                reasons.append("-DTEST_STREAM_STAGGER")
            if args.sweep_clock:
                reasons.append("-DTEST_SWEEP_CLOCK")
            if args.stream_tail:
                reasons.append("-DTEST_STREAM_TAIL")
            stream.extend(reasons)
            if args.scan_step_ns is not None:
                stream.append(f"-DTEST_SCAN_STEP_NS={args.scan_step_ns}")
            source150 = "test/sweep_clock.c" if args.sweep_clock else "firmware/head/beacon_150k.c"
            for source in ("test/stream_150k.c", source150):
                obj = binary.with_name(Path(source).stem + ".o")
                subprocess.run([args.cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion",
                                "-Wshadow", "-pedantic", "-Ifirmware/head", "-DHEAD_BENCH_150K",
                                "-DHEAD_BENCH_QUEUED", *reasons, "-Dbeacon_acquire=acquire150",
                                "-Dbeacon_prepare_axes=prepare150", "-c", source, "-o", obj], cwd=root, check=True)
                stream.append(str(obj))
        subprocess.run([
            args.cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion",
            "-Wshadow", "-pedantic", "-Ifirmware/body", "-Ifirmware/head", "-Ifirmware/common",
            *TURN_PROFILES.get(args.sweep_turn_profile, ()),
            *(["-DTEST_FIXED_POSES"] if args.sweep_fixed_poses else []),
            *stream,
            *(["-DTEST_WEAK_CARRIER", "firmware/head/weak_carrier.c"] if args.weak_carrier else []),
            *(["-DTEST_PHASE_POOL"] if args.phase_pool else []),
            *(["-DTEST_BEARING_ERRORS"] if args.sweep_bearing_errors else []),
            *(["-DTEST_APPROACH_TRACE"] if args.sweep_approach_trace else []),
            *(["-DTEST_SWEEP_PRESERVE_LOCK_ON_OVERSPEED"] if args.sweep_preserve_lock_on_overspeed else []),
            *(["-DTEST_SWEEP_SWITCH_SPLICE"] if args.sweep_switch_splice else []),
            *(["-DTEST_SWEEP_BEARING_CHECK"] if args.sweep_bearing_check else []),
            *([f"-DTEST_SWEEP_UART_PHASE={args.sweep_uart_phase or 0}",
               f"-DTEST_SWEEP_UART_MS={args.sweep_uart_ms or 2}",
               f"-DTEST_SWEEP_UART_JITTER={int(args.sweep_uart == 'jitter')}"] if args.sweep_uart else []),
            *([f"-DTEST_SWEEP_HEAD_MIN_AMPLITUDE={amplitude!r}f"] if amplitude is not None else []),
            *([f"-DTEST_SWEEP_HEAD_MIN_TONE_FRACTION={tone_fraction!r}f"] if tone_fraction is not None else []),
            *([f"-DTEST_SWEEP_HEAD_BACKGROUND={background!r}"] if background is not None else []),
            *shell_optics,
            *(["-DHEAD_BENCH_REJECT_10K"] if args.reject_10k else []),
            *(["-DHEAD_BENCH_ALIAS_DIAGNOSTIC"] if args.mode == "--alias-diagnostic" else []),
            "firmware/body/mission.c", "firmware/body/drive_control.c",
            "firmware/body/wheel_drive.c",
            "firmware/body/odometry.c", "firmware/body/navigation.c", "firmware/body/navigation_trace.c",
            "firmware/body/beacon_range.c",
            "firmware/body/rt1186_navigation_bench.c",
            "firmware/body/field_limit.c", "firmware/body/imu.c",
            "firmware/head/beacon.c", "firmware/head/observation_link.c",
            "firmware/head/head_battery.c",
            "firmware/common/head_link.c", "firmware/common/si24_link.c", "firmware/body/si24_observation.c",
            "test/si24_check.c", "test/firmware_check.c", "-lm", "-o", str(binary),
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
