"""Calculate straight-line drive loads for the current mechanical assembly."""

import argparse
import csv
import json
from math import asin, atan2, cos, degrees, hypot, isfinite, pi, radians, sin, sqrt
from pathlib import Path
import re
from statistics import median

from build_bar_magnet_mount import trial_assembly
from build_ballast_tray import PACK_X, STEEL_CAPACITY_G, STOCK_FLOOR, STOCK_MM, fit_ballast
from build_mechanical_model import BALLAST_Z_MM, NOMINAL_SHELL_DIAMETERS_MM, Spec, X, make_assembly
from check_motor_packaging import PINION_TEETH, WHEEL_TEETH, side_belt_assembly


G = 9.80665
ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / "firmware/body/params.h"
MOTOR_BENCH_COLUMNS = (
    "trial", "point", "bus_v", "rpm", "radius_mm", "tight_n", "slack_n", "current_a",
)
DRAG_COLUMNS = ["condition", "trial", "forward_n", "reverse_n"]
MATCHED_DRAG_COLUMNS = ["contact", "trial", "forward_smooth_n", "forward_seam_n", "reverse_smooth_n", "reverse_seam_n"]
SEAM_CONTACTS = ("left", "right", "rear")


def read_rolling_drag(path, force_error_n):
    groups = {"smooth": {}, "seam": {}}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if rows.fieldnames == MATCHED_DRAG_COLUMNS:
            return read_matched_rolling_drag(path, rows, force_error_n)
        if rows.fieldnames != DRAG_COLUMNS:
            raise ValueError("Rolling drag CSV requires a legacy or matched header from the trial instructions")
        for row in rows:
            try:
                group = groups[row["condition"]]
                trial = row["trial"].strip()
                forward, reverse = (float(row[name]) for name in DRAG_COLUMNS[2:])
                if (None in row or not trial or trial in group or
                        not all(isfinite(v) and v >= 0 for v in (forward, reverse))):
                    raise ValueError("Use unique trial names and finite nonnegative forces")
                group[trial] = forward, reverse
            except (KeyError, TypeError, ValueError, AttributeError) as error:
                raise ValueError(f"Rolling drag CSV line {rows.line_num}: {error}") from error
    if any(len(group) < 3 for group in groups.values()):
        raise ValueError("Provide at least three forward/reverse pairs each for smooth shell and seam")
    results = {}
    for condition, group in groups.items():
        forward, reverse = zip(*group.values(), strict=True)
        results[condition] = {
            "paired_runs": len(group),
            "average_of_directions_median_n": median((f + r) / 2 for f, r in group.values()),
            "forward_minus_reverse_median_n": median(f - r for f, r in group.values()),
            "forward_upper_n": max(forward) + force_error_n,
            "reverse_upper_n": max(reverse) + force_error_n,
        }
    selected = max(results, key=lambda condition: max(results[condition]["forward_upper_n"],
                                                       results[condition]["reverse_upper_n"]))
    return {"capture": str(path), "force_error_n": force_error_n, "groups": results, "limiting_condition": selected,
            "used_drag_upper_n": max(results[selected]["forward_upper_n"], results[selected]["reverse_upper_n"])}


def read_matched_rolling_drag(path, rows, force_error_n):
    readings = {contact: {} for contact in SEAM_CONTACTS}
    for row in rows:
        try:
            contact = row["contact"]
            trial = row["trial"].strip()
            values = tuple(float(row[name]) for name in MATCHED_DRAG_COLUMNS[2:])
            if (None in row or not trial or trial in readings[contact] or
                    not all(value >= 0 and isfinite(value + force_error_n) for value in values)):
                raise ValueError("Use unique trial names per contact and finite nonnegative forces")
            readings[contact][trial] = values
        except (AttributeError, KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Matched rolling drag CSV line {rows.line_num}: {error}") from error
    if any(len(trials) < 3 for trials in readings.values()):
        raise ValueError("Provide at least three matched pairs for each of left, right and rear seam contact")

    contacts = {}
    for contact, trials in readings.items():
        directions = {}
        for direction, index in (("forward", 0), ("reverse", 2)):
            differences = [values[index + 1] - values[index] for values in trials.values()]
            smooth_trial = max(trials, key=lambda trial: trials[trial][index])
            seam_trial = max(trials, key=lambda trial: trials[trial][index + 1])
            directions[direction] = {
                "smooth_upper_n": trials[smooth_trial][index] + force_error_n,
                "seam_upper_n": trials[seam_trial][index + 1] + force_error_n,
                "peak_smooth_trial": smooth_trial,
                "peak_seam_trial": seam_trial,
                "seam_minus_smooth_median_n": median(differences),
                "smallest_paired_excess_lower_n": min(differences) - 2 * force_error_n,
            }
        contacts[contact] = {"paired_runs": len(trials), **directions}

    condition, contact, direction, peak = max(
        ((condition, contact, direction, report[direction][f"{condition}_upper_n"])
         for contact, report in contacts.items() for direction in ("forward", "reverse")
         for condition in ("smooth", "seam")),
        key=lambda entry: entry[3],
    )
    return {"capture": str(path), "force_error_n": force_error_n, "contacts": contacts,
            "limiting_condition": condition, "limiting_contact": contact, "limiting_direction": direction,
            "limiting_trial": contacts[contact][direction][f"peak_{condition}_trial"], "used_drag_upper_n": peak}


def firmware_value(params, name):
    return float(re.search(rf"^#define {name} ([0-9.]+)f\s*$", params, re.MULTILINE)[1])


def measured_mass_profile(path):
    profile = json.loads(path.read_text(encoding="utf-8-sig"))
    keys = {"shell_g", "carrier_with_head_no_ballast_g", "cg_x_mm", "cg_z_mm"}
    if not isinstance(profile, dict) or profile.keys() != keys:
        raise ValueError("Expected shell_g, carrier_with_head_no_ballast_g, cg_x_mm and cg_z_mm")
    if any(type(value) not in (int, float) or not isfinite(value) for value in profile.values()):
        raise ValueError("Mass readings and coordinates must be finite numbers")
    if min(profile["shell_g"], profile["carrier_with_head_no_ballast_g"]) <= 0:
        raise ValueError("Shell and carrier mass must be positive")
    if hypot(profile["cg_x_mm"], profile["cg_z_mm"]) > 175:
        raise ValueError("Check that CG coordinates are millimetres from the sphere centre")
    return profile


def mass_and_pitch_moment(spec, parts, args):
    carried = [part for part in parts if not part.group.startswith("Shell")]
    shell_g = spec.shell_mass_g if args.shell_mass_g is None else args.shell_mass_g
    shell_kg = shell_g / 1000
    mass_kg = shell_kg + sum(part.mass_g for part in carried) / 1000
    moment_x = sum(part.mass_g * part.mass_center.x for part in carried) / 1e6
    moment_z = sum(part.mass_g * part.mass_center.z for part in carried) / 1e6
    if args.measured_mass_profile is not None:
        measured = args.measured_mass_profile
        shell_kg = measured["shell_g"] / 1000
        carried_kg = measured["carrier_with_head_no_ballast_g"] / 1000
        mass_kg = shell_kg + carried_kg
        moment_x = carried_kg * measured["cg_x_mm"] / 1000
        moment_z = carried_kg * measured["cg_z_mm"] / 1000
    shifts = args.shift_existing_mass
    if sum(moved_g for moved_g, _, _ in shifts) > 1000 * (mass_kg - shell_kg) + 1e-8:
        raise ValueError("Moved mass exceeds the carried mass excluding shell and ballast")
    for moved_g, dx_mm, dz_mm in shifts:
        moment_x += moved_g * dx_mm / 1e6
        moment_z += moved_g * dz_mm / 1e6
    ballast_mount = next(part.mass_center for part in carried if part.name.startswith("Removable ballast envelope"))
    target_z = -args.cg_drop_mm / 1000
    ballast_z = ballast_mount.z / 1000
    target_ballast = max(0.0, (target_z * mass_kg - moment_z) / (ballast_z - target_z))
    ballast_kg = target_ballast if args.ballast_g is None else args.ballast_g / 1000
    if args.ballast_mount == "low" and args.ballast_g is not None:
        # Explicit steel mass represents a stack with the full footprint, sitting on the cradle floor.
        thickness_mm = STOCK_MM[2] * args.ballast_g / STEEL_CAPACITY_G
        ballast_z = (STOCK_FLOOR + thickness_mm / 2) / 1000
    return (mass_kg + ballast_kg, shell_kg, ballast_kg, target_ballast, ballast_z,
            moment_x + ballast_kg * ballast_mount.x / 1000, moment_z + ballast_kg * ballast_z)


def directional_pitch_torque(moment_x, moment_z, limit):
    # A forward shell torque is balanced by gravity when the carrier's centre of mass is ahead of the sphere centre.
    if moment_z >= 0.0:
        # A top-heavy assembly does not get credit for gravity restoring its upright pose.
        return 0.0, 0.0
    result = []
    for direction in (1, -1):
        along_travel = direction * moment_x
        restoring = -moment_z
        best = min(limit, atan2(restoring, along_travel))
        result.append(G * max(0.0, along_travel * cos(best) + restoring * sin(best)))
    return result


def grade_from_envelope(outer_m, lamp_height_m, lamp_radius_m):
    # Sphere-center locus follows the offset of either the rounded cap or the step's top corner.
    cap_ratio = 2 * lamp_height_m ** 2 / (lamp_radius_m ** 2 + lamp_height_m ** 2 + 2 * outer_m * lamp_height_m)
    smooth_sin = sqrt(cap_ratio * (2 - cap_ratio))
    step_sin = sqrt(lamp_height_m * (2 * outer_m - lamp_height_m)) / outer_m
    return smooth_sin, step_sin


def crossing_energy_screen(radius, height, mass, effective_mass, input_speed, crest_target, net_force):
    # Arc starts when the sphere centre leaves its flat-ground height. The
    # grade decreases from the initial slope to zero at the crest.
    entry_angle = atan2(sqrt(height * (2 * radius - height)), radius - height)
    critical_angle = asin(min(sin(entry_angle), max(0.0, net_force / (mass * G))))
    crest_travel = radius * entry_angle
    early_rise = max(0.0, 2 * radius * sin((entry_angle + critical_angle) / 2) *
                     sin((entry_angle - critical_angle) / 2))
    barrier = max(0.0, mass * G * early_rise - net_force * radius * (entry_angle - critical_angle))
    crest_cost = mass * G * height - net_force * crest_travel
    start_energy = effective_mass * input_speed**2 / 2
    crest_energy = effective_mass * crest_target**2 / 2
    return {
        "ascent_travel_m": round(crest_travel, 5),
        "net_force_along_path_n": round(net_force, 4),
        "peak_energy_deficit_j": round(barrier, 5),
        "minimum_entry_speed_to_reach_crest_mps": round(sqrt(2 * barrier / effective_mass), 4),
        "entry_speed_for_crest_target_mps": round(sqrt(2 * max(barrier, crest_cost + crest_energy) / effective_mass), 4),
        "crest_speed_at_test_entry_mps": round(sqrt(2 * max(0.0, start_energy - crest_cost) / effective_mass), 4)
            if start_energy >= barrier else None,
    }


def sampled_crossing_energy(tracks, mass, effective_mass, start_speed, net_force):
    results = []
    for track in tracks:
        samples = track["energy_samples"]
        travel_key = "travel_lower_m" if net_force >= 0 else "sampled_travel_upper_m"
        worst = max(samples, key=lambda point: mass * G * point["rise_upper_m"] - net_force * point[travel_key])
        barrier = mass * G * worst["rise_upper_m"] - net_force * worst[travel_key]
        results.append({"trial": track["trial"], "start_frame": samples[0]["frame"], "limiting_frame": worst["frame"],
                        "peak_sampled_energy_deficit_j": round(barrier, 5),
                        "minimum_start_speed_in_sampled_model_mps": round(sqrt(2 * barrier / effective_mass), 4),
                        "test_start_speed_covers_sampled_deficit": effective_mass * start_speed**2 / 2 >= barrier})
    return results


def read_energy_tracks(profile):
    tracks = profile.get("trials", [])
    if not tracks or not any(isinstance(t, dict) and "energy_samples" in t for t in tracks):
        return []
    if len(tracks) < 3:
        raise ValueError("Energy profile needs three independently marked tracks")
    names = set()
    for track in tracks:
        name = track["trial"]
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError("Energy track names must be nonempty and unique")
        names.add(name)
        samples = track["energy_samples"]
        if not isinstance(samples, list) or len(samples) < 3:
            raise ValueError("Each energy track needs an origin and resolved sampled positions")
        prior = (-1, -1.0, -1.0)
        for point in samples:
            frame = point["frame"]
            rise, low, high = (point[k] for k in ("rise_upper_m", "travel_lower_m", "sampled_travel_upper_m"))
            if (type(frame) is not int or frame <= prior[0] or
                    not all(type(v) in (int, float) and isfinite(v) for v in (rise, low, high))
                    or rise < 0 or not 0 <= low <= high or low <= prior[1] or high <= prior[2]):
                raise ValueError("Invalid frame, rise or ordered travel bounds in energy track")
            if prior[0] == -1 and (rise != 0 or low != 0 or high != 0):
                raise ValueError("Energy track must start at zero distance and rise")
            prior = frame, low, high
    return tracks


def read_motor_bench(path, points, margins, bus_margin):
    rpm_margin, force_margin, radius_margin, current_margin = margins
    trials = {point: [] for point in points}
    seen = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(MOTOR_BENCH_COLUMNS):
            raise ValueError("Motor CSV requires: " + ", ".join(MOTOR_BENCH_COLUMNS))
        for row in reader:
            trial, point = row["trial"], row["point"]
            if None in row or not trial or trial in seen or point not in trials:
                raise ValueError(f"Motor CSV line {reader.line_num}: need a unique trial and known point")
            seen.add(trial)
            try:
                bus, rpm, radius, tight, slack, current = (
                    float(row[key]) for key in MOTOR_BENCH_COLUMNS[2:]
                )
            except (ValueError, TypeError) as error:
                raise ValueError(f"Motor CSV line {reader.line_num}: fill every measurement") from error
            if (not all(isfinite(v) for v in (bus, rpm, radius, tight, slack, current))
                    or min(bus, rpm, current) <= 0 or radius <= radius_margin
                    or slack < 0 or tight <= slack):
                raise ValueError(f"Motor CSV line {reader.line_num}: invalid speed, force, radius or supply")
            lower_torque = max(0., tight - slack - 2 * force_margin) * (radius - radius_margin) / 1000
            upper_current = current + current_margin
            lower_rpm = max(0., rpm - rpm_margin)
            trials[point].append({
                "trial": trial, "bus_v": bus, "rpm_lower": lower_rpm,
                "bus_range_v": [bus - bus_margin, bus + bus_margin],
                "torque_lower_nm": lower_torque, "current_upper_a": upper_current,
            })
    if any(len(rows) < 3 for rows in trials.values()):
        raise ValueError("Motor CSV needs at least three repeats at both crossing and cruise")
    return trials


def screen_motor_bench(trials, targets, bus_range, current_limit, coverage_limit=None, coverage_edge=None):
    checked_trials = {point: [] for point in trials}
    for point, rows in trials.items():
        for row in rows:
            bus_low, bus_high = row["bus_range_v"]
            rpm, torque, current = row["rpm_lower"], row["torque_lower_nm"], row["current_upper_a"]
            checks = {
                "supply_in_band": bus_range[0] <= bus_low <= bus_high <= bus_range[1],
                "speed": rpm >= targets[point]["rpm"],
                "torque": torque >= targets[point]["torque_nm"],
                "current": current <= current_limit,
            }
            checked_trials[point].append({
                **row, "rpm_lower": round(rpm, 2), "torque_lower_nm": round(torque, 5),
                "current_upper_a": round(current, 3), "checks": checks,
            })
    result = {"required_bus_range_v": bus_range, "trials": checked_trials}
    passed = all(all(row["checks"].values()) for rows in checked_trials.values() for row in rows)
    if coverage_limit is not None:
        coverage = {}
        for point, rows in trials.items():
            if coverage_edge == "low":
                repeats = [row["trial"] for row in rows if row["bus_range_v"][1] <= coverage_limit + 1e-9]
            else:
                repeats = [row["trial"] for row in rows if row["bus_range_v"][0] >= coverage_limit - 1e-9]
            coverage[point] = {"covering_trials": repeats, "pass": len(repeats) >= 3}
        result["voltage_edge_coverage"] = {"edge": coverage_edge, "voltage_v": coverage_limit,
                                           "required_repeats_per_point": 3, "points": coverage}
        passed = passed and all(row["pass"] for row in coverage.values())
    result["meets_all_bench_targets"] = passed
    return result


def screen_motor_bench_case(args, estimate, low_trials, high_trials):
    targets = estimate["motor_output_targets"]
    result = screen_motor_bench(
        low_trials, targets, args.motor_bench_bus_range_v, args.motor_bench_current_max_a,
        args.motor_bench_low_cover_v, "low",
    )
    if high_trials is not None:
        high_voltage = screen_motor_bench(
            high_trials, targets, args.motor_bench_high_bus_range_v, args.motor_bench_current_max_a,
            args.motor_bench_high_cover_v, "high",
        )
        result["high_voltage"] = high_voltage
        result["meets_all_bench_targets"] &= high_voltage["meets_all_bench_targets"]
    return result


def estimate(spec, args, installed_parts=None):
    assembly = make_assembly(spec)
    parts, contacts, _ = assembly
    if installed_parts is not None:
        parts = installed_parts
    elif args.head == "bar":
        parts, _, _ = trial_assembly(spec, base_assembly=assembly)
    if installed_parts is None and args.ballast_mount == "low":
        parts = fit_ballast(parts, args.ballast_position)
    if installed_parts is None and args.drive_layout == "side-belt":
        parts = side_belt_assembly(parts, spec)
    mass, shell_mass, ballast, target_ballast, ballast_z, moment_x, moment_z = mass_and_pitch_moment(spec, parts, args)
    outer = spec.outside / 1000
    inner = spec.inside / 1000
    tire = spec.wheel_radius / 1000
    contact = contacts[0]
    normal = contact.unit()
    tangent = (X - normal * X.dot(normal)).unit()
    lever = abs(contact.cross(tangent).y) / 1000
    inertia = 2 / 5 * shell_mass * (outer ** 5 - inner ** 5) / (outer ** 3 - inner ** 3)
    effective_mass = mass + inertia / outer ** 2

    # With the head following the carrier, gravity limits the sustained reaction in either direction.
    forward_torque, reverse_torque = directional_pitch_torque(moment_x, moment_z, radians(args.pitch_limit_deg))
    pitch_torque = min(forward_torque, reverse_torque)
    available_grip = min(args.measured_wheel_grip_n) if args.measured_wheel_grip_n else None
    grip_torque = 2 * lever * available_grip if available_grip is not None else None
    # Optional capacities quoted at the wheel (after the belt). The lower side
    # limits the equal-force straight-line calculation.
    motor_torque = (2 * lever * min(args.measured_drive_wheel_torque_nm) / tire
                    if args.measured_drive_wheel_torque_nm else None)
    brake_capacity = (2 * lever * min(args.measured_brake_wheel_torque_nm) / tire
                      if args.measured_brake_wheel_torque_nm else None)
    drive_caps = {"pitch": forward_torque}
    brake_caps = {"pitch": reverse_torque}
    if grip_torque is not None:
        drive_caps["inner_grip"] = brake_caps["inner_grip"] = grip_torque
    if motor_torque is not None:
        drive_caps["wheel_drive"] = motor_torque
    if brake_capacity is not None:
        brake_caps["wheel_braking"] = brake_capacity
    drive_limit = min(drive_caps.values())
    brake_limit = min(brake_caps.values())
    static_torque = pitch_torque if grip_torque is None else min(pitch_torque, grip_torque)
    height = args.lamp_height_mm / 1000
    smooth_sin, step_sin = grade_from_envelope(outer, height, args.lamp_radius_mm / 1000)
    grades = {"smooth_cap_assumption": smooth_sin, "square_step_assumption": step_sin}
    if args.measured_path_grade_deg is not None:
        grades["measured_center_path_grade"] = sin(radians(args.measured_path_grade_deg))

    traction = None
    if args.measured_lamp_pull_n is not None:
        pull_min = min(args.measured_lamp_pull_n)
        pull_max = max(args.measured_lamp_pull_n)
        drive_min = min(args.measured_drive_pull_n)
        error = args.pull_error_n
        # Both tests apply force near the sphere centre, parallel to the floor.
        # This is a whole-vehicle force comparison; it does not locate the slipping interface.
        tested_demand = pull_max + error
        tested_supply = max(0.0, drive_min - error)
        traction = {
            "lamp_pull_observed_min_n": pull_min,
            "lamp_pull_upper_n": tested_demand,
            "flat_drive_pull_lower_n": tested_supply,
            "quasistatic_pull_margin_n": tested_supply - tested_demand,
            "equivalent_lamp_torque_upper_nm": outer * tested_demand,
            "equivalent_flat_drive_torque_lower_nm": outer * tested_supply,
        }
        if available_grip is not None:
            traction["ideal_internal_grip_torque_nm"] = grip_torque

    required = {}
    flat_resistance = args.flat_drag_n
    for label, grade_sin in grades.items():
        climb_torque = outer * mass * G * grade_sin
        shell_demand = climb_torque + outer * flat_resistance
        tangent_force = shell_demand / (2 * lever)
        pitch_limit = radians(args.pitch_limit_deg)
        # Lower the existing centre of mass, keeping total mass and X moment fixed.
        # At any positive angle up to 90 degrees, the required vertical moment is
        # (demand / g - X moment * cos(angle)) / sin(angle).
        extra_vertical_moment = None
        if forward_torque >= shell_demand:
            extra_vertical_moment = 0.0
        elif pitch_limit > 0.0:
            required_moment = shell_demand / G
            if moment_x > 0.0 and required_moment > moment_x:
                best_angle = min(pitch_limit, atan2(sqrt(required_moment**2 - moment_x**2), moment_x))
            else:
                best_angle = pitch_limit
            target_moment_z = min(0.0, (moment_x * cos(best_angle) - required_moment) / sin(best_angle))
            extra_vertical_moment = max(0.0, moment_z - target_moment_z)
        required[label] = {
            "peak_center_path_grade_deg": round(degrees(atan2(grade_sin, sqrt(1 - grade_sin ** 2))), 2),
            "quasistatic_shell_torque_nm": round(climb_torque, 4),
            "quasistatic_wheel_torque_nm_each": round(climb_torque * tire / (2 * lever), 4),
            "quasistatic_tangent_force_n_each": round(climb_torque / (2 * lever), 3),
            "quasistatic_motor_torque_nm_each": round(climb_torque * tire / (2 * lever * args.reduction * args.efficiency), 4),
            "drive_to_gravity_torque_ratio_at_pitch_limit": round(climb_torque / pitch_torque, 2) if pitch_torque else None,
            "forward_pitch_margin_nm_including_flat_drag": round(forward_torque - shell_demand, 4),
            "quasistatic_balance_at_any_pitch": climb_torque <= G * hypot(moment_x, moment_z),
            "required_wheel_grip_with_measured_flat_drag_n_each": round(tangent_force, 3),
            "weaker_wheel_grip_margin_n": round(available_grip - tangent_force, 3) if available_grip is not None else None,
            "quasistatic_forward_screen": {
                "shell_torque_demand_nm": round(shell_demand, 4),
                "limiting_factor": min(drive_caps, key=drive_caps.get),
                "capacity_by_factor_nm": {name: round(capacity, 4) for name, capacity in drive_caps.items()},
                "torque_margin_by_factor_nm": {name: round(capacity - shell_demand, 4)
                                               for name, capacity in drive_caps.items()},
                "torque_deficit_in_model_nm": round(max(0.0, shell_demand - drive_limit), 4),
                "additional_vertical_mass_shift_g_mm_for_pitch": (
                    round(extra_vertical_moment * 1e6, 1) if extra_vertical_moment is not None else None),
                "measured_wheel_grip_and_drive_torque": grip_torque is not None and motor_torque is not None,
                "passes_included_limits": drive_limit >= shell_demand,
            },
        }

    flat_accelerate = outer * (effective_mass * args.accel_mps2 + flat_resistance)
    brake_torque = outer * effective_mass * args.brake_mps2
    brake_energy = 0.5 * effective_mass * args.speed_mps ** 2
    speed_factor = 60 * lever / (2 * pi * outer * tire)
    motor_rpm_per_mps = speed_factor * args.reduction
    motor_nm_per_shell_nm = tire / (2 * lever * args.reduction * args.efficiency)
    lamp_grade = "measured_center_path_grade" if args.measured_path_grade_deg is not None else "smooth_cap_assumption"
    static_grade_sin = (static_torque / outer - flat_resistance) / (mass * G)
    static_grade = degrees(asin(min(1, max(0, static_grade_sin))))
    approach_energy = {}
    if height > 0:
        arc_radii = {"smooth_cap_assumption": outer + ((args.lamp_radius_mm / 1000)**2 + height**2) / (2 * height),
                     "square_step_assumption": outer}
        for label, radius in arc_radii.items():
            approach_energy[label] = {
                mode: crossing_energy_screen(radius, height, mass, effective_mass, args.speed_mps, args.crossing_mps, force)
                for mode, force in (("coast", -flat_resistance),
                                    ("constant_model_drive_limit", drive_limit / outer - flat_resistance))
            }
    if args.beacon_energy_tracks:
        approach_energy["measured_video_samples"] = {
            mode: sampled_crossing_energy(args.beacon_energy_tracks, mass, effective_mass, args.speed_mps, force)
            for mode, force in (("coast", -flat_resistance),
                                ("constant_model_drive_limit", drive_limit / outer - flat_resistance))
        }
    return {
        "wall_mm": spec.wall,
        **({"assembly_mass_source": "measured_shell_and_carried_assembly"}
           if args.measured_mass_profile is not None else {}),
        **({"assembly_mass_source": "full_battery_harness_cad",
            "massless_model_parts": [part.name for part in parts if not part.mass_g and
                                     not part.group.startswith("Shell") and
                                     not part.name.startswith("Removable ballast envelope")]}
           if installed_parts is not None and args.measured_mass_profile is None else {}),
        "total_mass_kg": round(mass, 4),
        "shell_mass_kg": round(shell_mass, 4),
        "ballast_g": round(ballast * 1000, 2),
        "ballast_center_z_mm": round(ballast_z * 1000, 2) if ballast else None,
        "ballast_g_to_reach_target_drop": round(target_ballast * 1000, 2),
        "cg_x_mm": round(moment_x / mass * 1000, 2),
        "cg_drop_mm": round(-moment_z / mass * 1000, 2),
        "contact_pitch_lever_mm": round(lever * 1000, 2),
        "flat_no_slip_wheel_surface_to_body_speed": round(lever / outer, 4),
        "effective_mass_kg": round(effective_mass, 4),
        "flat_accel_wheel_torque_nm_each": round(flat_accelerate * tire / (2 * lever), 4),
        "flat_accel_required_wheel_grip_n_each": round(flat_accelerate / (2 * lever), 3),
        "flat_accel_weaker_wheel_grip_margin_n": round(available_grip - flat_accelerate / (2 * lever), 3)
            if available_grip is not None else None,
        "flat_brake_wheel_torque_nm_each_ignoring_rolling_loss": round(brake_torque * tire / (2 * lever), 4),
        "forward_accel_pitch_margin_nm": round(forward_torque - flat_accelerate, 4),
        "forward_travel_braking_pitch_margin_nm": round(reverse_torque - brake_torque, 4),
        "flat_forward_acceleration_screen": {
            "max_mps2": round(max(0.0, drive_limit / outer - flat_resistance) / effective_mass, 4),
            "limiting_measured_or_modelled_factor": min(drive_caps, key=drive_caps.get),
            "wheel_torque_measured": motor_torque is not None,
            "inner_grip_measured": grip_torque is not None,
        },
        "flat_forward_braking_screen": {
            "max_active_decel_mps2_ignoring_rolling_loss": round(brake_limit / (outer * effective_mass), 4),
            "limiting_measured_or_modelled_factor": min(brake_caps, key=brake_caps.get),
            "active_wheel_brake_torque_measured": brake_capacity is not None,
            "inner_grip_measured": grip_torque is not None,
        },
        "wheel_rpm_at_crossing_approach_test_speed": [round(speed_factor * speed, 1) for speed in
            (args.crossing_mps, args.approach_mps, args.speed_mps)],
        "motor_rpm_at_test_speed": round(speed_factor * args.speed_mps * args.reduction),
        "motor_output_targets": {
            "cruise": {
                "rpm": round(motor_rpm_per_mps * args.speed_mps, 2),
                "torque_nm": round(flat_accelerate * motor_nm_per_shell_nm, 6),
            },
            "crossing": {
                "rpm": round(motor_rpm_per_mps * args.crossing_mps, 2),
                "torque_nm": round(outer * (mass * G * grades[lamp_grade] + flat_resistance)
                                   * motor_nm_per_shell_nm, 6),
                "grade_source": lamp_grade,
            },
        },
        "pitch_limit_deg": args.pitch_limit_deg,
        "gravity_restoring_from_low_cg": moment_z < 0.0,
        "gravity_reaction_torque_within_pitch_limit_nm": round(pitch_torque, 4),
        "gravity_reaction_torque_forward_reverse_nm": [round(v, 4) for v in (forward_torque, reverse_torque)],
        "gravity_reaction_torque_at_any_pitch_nm": round(G * hypot(moment_x, moment_z), 4),
        "shell_torque_from_measured_grip_nm": round(grip_torque, 4) if grip_torque is not None else None,
        "static_grade_limit_at_pitch_limit_deg": round(static_grade, 2),
        **({"measured_traction": traction} if traction is not None else {}),
        "lamp": required,
        "approach_energy_screen": approach_energy,
        "lift_energy_j": round(mass * G * height, 4),
        args.crossing_energy_key: round(0.5 * effective_mass * args.crossing_mps**2, 4),
        "ideal_approach_speed_from_kinetic_energy_only_mps": round(sqrt(2 * mass * G * height / effective_mass), 3),
        "brake_mechanical_energy_j": round(brake_energy, 4),
        "approach_energy_minus_lift_j_at_test_speed": round(brake_energy - mass * G * height, 4),
        "stop_distance_with_assumed_response_m": round(args.speed_mps * args.response_ms / 1000 +
                                                        args.speed_mps ** 2 / (2 * args.brake_mps2), 3),
        "bus_capacitance_uf_if_bus_alone_absorbs_all_energy": round(2e6 * brake_energy /
                                                                    (args.bus_limit_v ** 2 - args.bus_initial_v ** 2)),
    }


def main():
    params = PARAMS.read_text(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diameter-mm", type=float, choices=NOMINAL_SHELL_DIAMETERS_MM, default=Spec.diameter)
    parser.add_argument("--wall-mm", type=float, nargs="+", default=[2.0, 3.0])
    parser.add_argument("--head", choices=("bar", "round"), default="bar", help="v8 bar mount or v7 round mount")
    parser.add_argument("--shell-mass-g", type=float, help="Measured shell mass for a single wall thickness")
    parser.add_argument("--measured-mass-profile", type=Path, help="Measured bare shell and carried assembly mass and CG")
    parser.add_argument("--shift-existing-mass", action="append", type=float, nargs=3, default=[],
                        metavar=("MASS_G", "DX_MM", "DZ_MM"),
                        help="Estimate the effect of moving already counted mass, without changing the CAD")
    parser.add_argument("--cg-drop-mm", type=float, default=7.0, help="Target CG drop using ballast at the model location")
    parser.add_argument("--ballast-g", type=float, help="Use installed ballast mass instead of targeting the CG drop")
    parser.add_argument("--ballast-mount", choices=("legacy", "low"), default="legacy",
                        help="Use the earlier packaging envelopes or the v9 adjustable cradle")
    parser.add_argument("--ballast-position", choices=tuple(PACK_X), default="center",
                        help="Fore-aft station in the v9 adjustable cradle")
    parser.add_argument("--compare-ballast-stations", action="store_true",
                        help="Use the same specified steel mass in all three low-cradle stations")
    parser.add_argument("--lamp-height-mm", type=float, default=15.0)
    parser.add_argument("--lamp-radius-mm", type=float, default=130.0)
    grade = parser.add_mutually_exclusive_group()
    grade.add_argument("--measured-path-grade-deg", type=float, help="Peak grade of the center path, measured on the actual beacon")
    grade.add_argument("--beacon-grade-profile", type=Path, help="Side-on measurement JSON from measure_beacon_grade.py")
    parser.add_argument("--pitch-limit-deg", type=float, default=30.0)
    drag = parser.add_mutually_exclusive_group()
    drag.add_argument("--flat-drag-n", type=float, help="Measured flat rolling resistance (zero gives ideal demand)")
    drag.add_argument("--rolling-drag-csv", type=Path, help="Forward/reverse smooth-shell and seam pull readings")
    parser.add_argument("--rolling-drag-error-n", type=float, help="One-sided error on each rolling force reading")
    parser.add_argument("--measured-wheel-grip-n", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                        help="Measured tangential breakaway force at each wheel-shell contact")
    parser.add_argument("--measured-drive-wheel-torque-nm", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                        help="Sustained forward-drive torque at each wheel at the test speed")
    parser.add_argument("--motor-bench", type=Path, help="Single gearmotor output-shaft loaded-speed CSV")
    parser.add_argument("--motor-bench-bus-range-v", type=float, nargs=2, metavar=("MIN", "MAX"))
    parser.add_argument("--motor-bench-bus-margin-v", type=float, default=0.0,
                        help="One-sided voltage reading error for each motor test")
    parser.add_argument("--motor-bench-high-voltage", type=Path,
                        help="Separate repeated load tests at the upper motor terminal voltage")
    parser.add_argument("--motor-bench-high-bus-range-v", type=float, nargs=2, metavar=("MIN", "MAX"))
    parser.add_argument("--motor-bench-low-cover-v", type=float,
                        help="Require three repeats per load point with voltage upper bounds at or below this value")
    parser.add_argument("--motor-bench-high-cover-v", type=float,
                        help="Require three repeats per load point with voltage lower bounds at or above this value")
    parser.add_argument("--motor-bench-current-max-a", type=float)
    parser.add_argument("--motor-bench-margins", type=float, nargs=4,
                        metavar=("RPM", "FORCE_N", "RADIUS_MM", "CURRENT_A"))
    parser.add_argument("--measured-brake-wheel-torque-nm", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                        help="Sustained active-braking torque magnitude at each wheel at the test speed")
    parser.add_argument("--measured-lamp-pull-n", type=float, nargs=3, metavar=("RUN1", "RUN2", "RUN3"),
                        help="Three unpowered peak pull-force readings across the beacon")
    parser.add_argument("--measured-drive-pull-n", type=float, nargs=3, metavar=("RUN1", "RUN2", "RUN3"),
                        help="Three sustained force readings from the powered vehicle on the flat surface")
    parser.add_argument("--pull-error-n", type=float, help="One-sided force measurement allowance")
    parser.add_argument("--drive-layout", choices=("reference", "side-belt"), default="reference",
                        help="Use placeholder masses or the NFP encoder motors and PCB3")
    parser.add_argument("--full-assembly", action="store_true",
                        help="Calculate mass and gravity moments from the current collision-checked four-board installation")
    parser.add_argument("--reduction", type=float, help="Gearmotor output turns per wheel turn")
    parser.add_argument("--efficiency", type=float, default=0.80)
    parser.add_argument("--speed-mps", type=float, default=0.5)
    parser.add_argument("--crossing-mps", type=float,
                        help="Center speed for the loaded beacon-crossing test (defaults to the firmware crossing speed)")
    parser.add_argument("--accel-mps2", type=float, default=firmware_value(params, "BODY_ACCEL_MPS2"))
    parser.add_argument("--brake-mps2", type=float, default=firmware_value(params, "BODY_BRAKE_MPS2"))
    parser.add_argument("--response-ms", type=float, default=100.0)
    parser.add_argument("--bus-initial-v", type=float, default=12.6)
    parser.add_argument("--bus-limit-v", type=float, default=14.5, help="Example allowed crest for the cap-only estimate")
    args = parser.parse_args()
    rolling_drag = None
    if args.rolling_drag_csv is not None or args.rolling_drag_error_n is not None:
        if (args.rolling_drag_csv is None or args.rolling_drag_error_n is None or
                not isfinite(args.rolling_drag_error_n) or args.rolling_drag_error_n <= 0 or len(args.wall_mm) != 1):
            parser.error("Use a rolling drag capture, one shell thickness and a positive force error")
        try:
            rolling_drag = read_rolling_drag(args.rolling_drag_csv, args.rolling_drag_error_n)
        except (OSError, ValueError, csv.Error) as error:
            parser.error(str(error))
        args.flat_drag_n = rolling_drag["used_drag_upper_n"]
        args.rolling_drag_csv = str(args.rolling_drag_csv)
    elif args.flat_drag_n is None:
        args.flat_drag_n = 0.0
    args.beacon_energy_tracks = []
    if args.beacon_grade_profile is not None:
        try:
            profile = json.loads(args.beacon_grade_profile.read_text(encoding="utf-8-sig"))
            grade_value = profile["measured_path_grade_deg"]
            if type(grade_value) not in (int, float):
                raise ValueError("measured_path_grade_deg must be a number")
            args.measured_path_grade_deg = float(grade_value)
            args.beacon_energy_tracks = read_energy_tracks(profile)
            args.beacon_grade_profile = str(args.beacon_grade_profile)
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as error:
            parser.error(f"Invalid beacon grade profile: {error}")
    if args.measured_mass_profile is not None:
        if len(args.wall_mm) != 1 or args.shell_mass_g is not None or args.ballast_g is None:
            parser.error("A mass profile needs one shell thickness and an explicit ballast mass")
        try:
            args.measured_mass_profile = measured_mass_profile(args.measured_mass_profile)
        except (OSError, ValueError, OverflowError) as error:
            parser.error(str(error))
    if args.reduction is None:
        args.reduction = WHEEL_TEETH / PINION_TEETH if args.drive_layout == "side-belt" else 10.0
    numerical = [value for value in vars(args).values() if isinstance(value, float)]
    numerical += [*args.wall_mm, *(args.measured_wheel_grip_n or [])]
    wheel_torques = [*(args.measured_drive_wheel_torque_nm or []), *(args.measured_brake_wheel_torque_nm or [])]
    numerical += wheel_torques
    if any(not isfinite(value) for value in numerical):
        parser.error("Numerical inputs must be finite")
    if any(not all(map(isfinite, (mass, dx, dz))) or mass <= 0 or hypot(dx, dz) > 240
           for mass, dx, dz in args.shift_existing_mass):
        parser.error("Use positive moved masses with finite shifts within 240 mm")
    if any(not 1.7 <= wall <= 3.3 for wall in args.wall_mm):
        parser.error("Wall thickness must stay within the current 1.7–3.3 mm assembly range")
    if args.shell_mass_g is not None and (args.shell_mass_g <= 0 or len(args.wall_mm) != 1):
        parser.error("Provide a positive measured shell mass and exactly one wall thickness")
    pull_args = (args.measured_lamp_pull_n, args.measured_drive_pull_n, args.pull_error_n)
    if any(value is not None for value in pull_args):
        if any(value is None for value in pull_args) or len(args.wall_mm) != 1:
            parser.error("Use one shell thickness, both measured pull sets and the force error together")
        if not all(isfinite(v) and v > 0 for v in (*args.measured_lamp_pull_n, *args.measured_drive_pull_n,
                                                   args.pull_error_n)):
            parser.error("Pull readings and force error must be finite and positive")
    if not (0 <= args.lamp_height_mm < min(args.lamp_radius_mm, args.diameter_mm / 2) and
            0 <= args.cg_drop_mm < -BALLAST_Z_MM and 0 <= args.pitch_limit_deg <= 90):
        parser.error("Out-of-range lamp geometry or pitch input")
    if args.measured_path_grade_deg is not None and not 0 <= args.measured_path_grade_deg < 90:
        parser.error("Measured path grade must be between 0 and 90 degrees (exclusive on the high end)")
    if (args.ballast_g is not None and args.ballast_g < 0) or any(v <= 0 for v in args.measured_wheel_grip_n or []):
        parser.error("Ballast must be nonnegative and each measured grip force must be positive")
    if wheel_torques and (len(args.wall_mm) != 1 or any(v <= 0 for v in wheel_torques)):
        parser.error("Use one shell thickness and positive measured wheel torques")
    bench_options = (args.motor_bench, args.motor_bench_bus_range_v,
                     args.motor_bench_current_max_a, args.motor_bench_margins)
    high_bench_options = (args.motor_bench_high_voltage, args.motor_bench_high_bus_range_v)
    if any(option is not None for option in bench_options):
        if any(option is None for option in bench_options) or args.speed_mps <= 0:
            parser.error("Motor screening needs all bench options and positive speed")
        low, high = args.motor_bench_bus_range_v
        if (not all(isfinite(v) and v >= 0 for v in args.motor_bench_margins)
                or not 0 < low < high < float("inf") or args.motor_bench_current_max_a <= 0
                or not 0 <= 2 * args.motor_bench_bus_margin_v < high - low):
            parser.error("Motor screening needs a positive voltage band and current limit, and finite nonnegative margins")
    if any(option is not None for option in high_bench_options):
        if args.motor_bench is None or any(option is None for option in high_bench_options):
            parser.error("The high-voltage repeat needs both a capture and a band, plus the low-voltage test")
        high_low, high_high = args.motor_bench_high_bus_range_v
        if not (args.motor_bench_bus_range_v[1] < high_low < high_high < float("inf")
                and 2 * args.motor_bench_bus_margin_v < high_high - high_low):
            parser.error("The high-voltage band must be above the first band and wider than twice the voltage error")
    if args.motor_bench_low_cover_v is not None:
        if args.motor_bench is None or not (low + 2 * args.motor_bench_bus_margin_v <=
                                           args.motor_bench_low_cover_v < high):
            parser.error("Low-voltage coverage must be inside the first band and reachable including voltage error")
    if args.motor_bench_high_cover_v is not None:
        if args.motor_bench_high_voltage is None or not (high_low < args.motor_bench_high_cover_v <=
                high_high - 2 * args.motor_bench_bus_margin_v):
            parser.error("High-voltage coverage must be inside the second band and reachable including voltage error")
    if args.ballast_mount == "low" and args.ballast_g is not None and args.ballast_g > STEEL_CAPACITY_G:
        parser.error("Explicit ballast exceeds the proposed steel envelope")
    if args.compare_ballast_stations and (args.ballast_mount != "low" or args.ballast_g is None):
        parser.error("Station comparison needs --ballast-mount low and an explicit steel mass")
    if args.compare_ballast_stations and args.measured_lamp_pull_n is not None:
        parser.error("Measured pull values apply to a single tested ballast station")
    if args.full_assembly and (args.drive_layout != "side-belt" or args.head != "bar" or args.ballast_mount != "low"):
        parser.error("The full assembly uses the side-belt drive, bar head and low ballast cradle")
    if not (0 < args.brake_mps2 and args.accel_mps2 >= 0 and args.flat_drag_n >= 0 and
            args.response_ms >= 0 and args.speed_mps >= 0 and args.reduction > 0 and
            0 < args.efficiency <= 1 and 0 < args.bus_initial_v < args.bus_limit_v):
        parser.error("Invalid drive, braking or bus input")
    crossing_energy_key = "kinetic_energy_at_crossing_test_speed_j"
    if args.crossing_mps is None:
        args.crossing_mps = firmware_value(params, "BODY_CROSSING_SPEED_MPS")
        crossing_energy_key = "kinetic_energy_at_firmware_crossing_speed_j"
    if args.crossing_mps <= 0:
        parser.error("Crossing speed must be positive")
    args.approach_mps = firmware_value(params, "BODY_UNRANGED_SPEED_MPS")
    positions = PACK_X if args.compare_ballast_stations else (args.ballast_position,)
    estimates = []
    for wall in args.wall_mm:
        for position in positions:
            spec = Spec(diameter=args.diameter_mm, wall=wall)
            case = argparse.Namespace(**{**vars(args), "ballast_position": position,
                                         "crossing_energy_key": crossing_energy_key})
            parts = None
            if args.full_assembly:
                from build_drive_mount import LIBRARY, generate, part_from
                if not LIBRARY.is_dir():
                    parser.error("Install the CAD dependency: npm install --prefix tmp/motor-cad --ignore-scripts manifold-3d@3.5.5")
                assembly_parts, solids = generate(
                    spec, LIBRARY, with_power_board=True, with_harness=True, with_encoder_adapter=True,
                    with_encoder_carrier=True, with_controller_harness=True, with_battery_harness=True,
                    ballast_position=position, marking_tabs=True,
                )
                if solids['overlaps'] or solids['harness_overlaps']:
                    parser.error(f"Full assembly has collisions at {wall:g} mm / {position}")
                parts = [*assembly_parts, *(part_from(name, part) for name, part in solids['world'].items())]
            try:
                result = estimate(spec, case, parts)
            except ValueError as error:
                parser.error(str(error))
            if args.compare_ballast_stations:
                result["ballast_position"] = position
            estimates.append(result)
    report = {"assumptions": {key: value for key, value in vars(args).items() if key != "beacon_energy_tracks"},
              "estimates": estimates}
    if rolling_drag is not None:
        report["rolling_drag"] = rolling_drag
    if args.motor_bench is not None:
        try:
            points = estimates[0]["motor_output_targets"].keys()
            low_trials = read_motor_bench(args.motor_bench, points, args.motor_bench_margins,
                                          args.motor_bench_bus_margin_v)
            high_trials = None
            if args.motor_bench_high_voltage is not None:
                if args.motor_bench.samefile(args.motor_bench_high_voltage):
                    raise ValueError("Use a separate high-voltage capture")
                high_trials = read_motor_bench(args.motor_bench_high_voltage, points, args.motor_bench_margins,
                                               args.motor_bench_bus_margin_v)
                report["assumptions"]["motor_bench_high_voltage"] = str(args.motor_bench_high_voltage)
            if len(estimates) == 1:
                report["motor_bench"] = screen_motor_bench_case(args, estimates[0], low_trials, high_trials)
            else:
                cases = [
                    {"wall_mm": model["wall_mm"],
                     "ballast_position": model.get("ballast_position", args.ballast_position),
                     "motor_output_targets": model["motor_output_targets"],
                     **screen_motor_bench_case(args, model, low_trials, high_trials)}
                    for model in estimates
                ]
                report["motor_bench"] = {
                    "cases": cases,
                    "meets_all_bench_targets": all(case["meets_all_bench_targets"] for case in cases),
                }
        except (OSError, ValueError, csv.Error) as error:
            parser.error(str(error))
        report["assumptions"]["motor_bench"] = str(args.motor_bench)
    print(json.dumps(report, indent=2))
    return int(args.motor_bench is not None and not report["motor_bench"]["meets_all_bench_targets"])


if __name__ == "__main__":
    raise SystemExit(main())
