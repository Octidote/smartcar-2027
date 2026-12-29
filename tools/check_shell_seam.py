"""Screen measured sphere seam runout against the current chassis geometry."""

import argparse
import csv
import json
from math import hypot, isfinite
from pathlib import Path

from build_bar_magnet_mount import inspect_trial
from build_mechanical_model import ROOT, NOMINAL_SHELL_DIAMETERS_MM, SHELL_DIAMETER_LIMIT_MM, Spec
from rear_caster_geometry import SHIM_STACKS_MM, rear_caster_clearance, rear_caster_parts


RADIUS_MEASUREMENTS = {"inner": "smooth_inner_radius", "outer": "smooth_outer_radius"}
FIT_MEASUREMENTS = {"tire_diameter", "wall_thickness", "shell_span"}


def read_fit_measurements(path, *, radius_points=None):
    columns = ("measurement", "minimum_mm", "maximum_mm", "uncertainty_mm")
    expected = FIT_MEASUREMENTS if radius_points is not None else FIT_MEASUREMENTS | set(RADIUS_MEASUREMENTS.values())
    bounds = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != columns:
            raise ValueError(f"Expected {','.join(columns)} in the measured-fit file")
        for row in rows:
            name = row["measurement"]
            if name not in expected or name in bounds or None in row:
                raise ValueError(f"Unexpected or duplicate quantity in measured-fit row {rows.line_num}")
            try:
                low, high, margin = (float(row[column]) for column in columns[1:])
            except (ValueError, TypeError) as error:
                raise ValueError(f"Invalid values for {name} in measured-fit row {rows.line_num}") from error
            if not isfinite(high + margin) or not 0 < margin < low <= high:
                raise ValueError(f"{name} needs finite, ordered bounds and positive uncertainty below its minimum")
            bounds[name] = (low - margin, high + margin)
    missing = expected - bounds.keys()
    if missing:
        raise ValueError(f"Missing measured-fit quantities: {', '.join(sorted(missing))}")
    return bounds


def read_radius_points(path):
    columns = ("surface", "half", "x_mm", "y_mm", "z_mm", "axis_uncertainty_mm")
    samples = {(surface, half): {} for surface in RADIUS_MEASUREMENTS for half in ("A", "B")}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != columns:
            raise ValueError(f"Expected {','.join(columns)} in the radius-points file")
        for row in rows:
            group = (row["surface"], row["half"])
            if group not in samples or None in row:
                raise ValueError(f"Expected inner/outer and A/B in radius point row {rows.line_num}")
            try:
                x, y, z, margin = (float(row[column]) for column in columns[2:])
            except (ValueError, TypeError) as error:
                raise ValueError(f"Invalid coordinate or uncertainty in radius point row {rows.line_num}") from error
            coordinates = (x, y, z)
            if not all(map(isfinite, (*coordinates, margin))) or z < 0 or margin <= 0:
                raise ValueError(f"Use finite coordinates, local z >= 0 and positive axis uncertainty in row {rows.line_num}")
            low = hypot(*(max(0.0, abs(value) - margin) for value in coordinates))
            high = hypot(*(abs(value) + margin for value in coordinates))
            if low <= 0 or not isfinite(high) or coordinates in samples[group]:
                raise ValueError(f"Duplicate point or unusable radius bounds in row {rows.line_num}")
            samples[group][coordinates] = (low, high)
    for (surface, half), points in samples.items():
        if len(points) < 3:
            raise ValueError(f"Need at least three distinct {surface} points on half {half}")
    bounds = {}
    details = {}
    for surface, name in RADIUS_MEASUREMENTS.items():
        readings = [(half, xyz, low, high) for half in ("A", "B")
                    for xyz, (low, high) in samples[surface, half].items()]
        low_point = min(readings, key=lambda reading: reading[2])
        high_point = max(readings, key=lambda reading: reading[3])
        bounds[name] = (low_point[2], high_point[3])
        details[surface] = {
            "points_per_half": {half: len(samples[surface, half]) for half in ("A", "B")},
            "lowest_radius_point": {"half": low_point[0], "xyz_mm": low_point[1]},
            "highest_radius_point": {"half": high_point[0], "xyz_mm": high_point[1]},
        }
    return bounds, details


def read_measurements(path):
    columns = ("angle_deg", "outer_high_mm", "inner_low_mm", "inner_high_mm")
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != columns:
            raise ValueError("Expected angle_deg,outer_high_mm,inner_low_mm,inner_high_mm")
        readings = {}
        for row in rows:
            try:
                angle, outer, inner_min, inner_max = (float(row[name]) for name in columns)
            except (ValueError, TypeError) as error:
                raise ValueError(f"Invalid measurement in row {rows.line_num}") from error
            if not all(isfinite(value) for value in (angle, outer, inner_min, inner_max)) or not 0 <= angle < 360:
                raise ValueError(f"Invalid angle or measurement in row {rows.line_num}")
            if (angle in readings or not -15 <= inner_min <= inner_max <= 15 or abs(outer) > 15 or None in row):
                raise ValueError(f"Duplicate angle or implausible radial displacement in row {rows.line_num}")
            readings[angle] = (outer, inner_min, inner_max)
    angles = sorted(readings)
    if len(angles) < 12 or max(b - a for a, b in zip(angles, angles[1:] + [angles[0] + 360])) > 30:
        raise ValueError("Cover the full seam circle at intervals of at most 30 degrees")
    return readings


def check_rear_caster(spec, shim, inner_low, inner_high, *, small_seat=False):
    gaps, reach = rear_caster_clearance(spec, rear_caster_parts(spec, shim))
    if small_seat:
        audit = json.loads((ROOT/'hardware/结构/传动后移试样/后移复核.json').read_bytes())
        new_heads = audit['fixture']['rear']['radialStack']
        gaps['Rear caster M2 x 14 raised head'] = next(q['gap'] for q in new_heads if q['shim']==shim)
    closest_part = min(gaps, key=gaps.get)
    hard_gap = gaps[closest_part] + inner_low
    min_overlap = reach - inner_high
    return {
        "shim_stack_mm": shim,
        "closest_hard_part": closest_part,
        "remaining_hard_part_gap_mm": round(hard_gap, 3),
        "ball_geometric_overlap_mm": [round(min_overlap, 3), round(reach - inner_low, 3)],
        "hard_clearance_pass": hard_gap > 0.05,
        "static_contact_through_seam": min_overlap >= 0,
    }


def small_seat_budgets(spec, shims):
    if (spec.diameter, spec.wall, shims, spec.tire_preload)!=(240,2,0,0.35):
        raise ValueError('Small seat checked only for 240 x 2, no outer shims and 0.35 mm wheel preload')
    data = json.loads((ROOT/'hardware/结构/小磁座试样/小磁座复核.json').read_bytes())
    if (data['pitch_mm'],data['faceSeparation_mm'])!=(25,8):
        raise ValueError('Review revised magnet-seat spacing')
    inner, outer = [], []
    for setup in ('straight','half'):
        parts = {part['id']:part['minShell_mm'] for part in data[setup]}
        inner.append(min(parts[i] for i in (72,73,74,237,238,239,240)))
        outer.append(min(parts[i] for i in (69,70,71,233,234,235,236)))
    return min(inner), min(outer)


def check(readings, spec, shims, uncertainty, max_overlap=None, *,
          inner_baseline=(0.0, 0.0), outer_baseline=0.0, wheel_radius_delta=(0.0, 0.0),
          rear_caster_shim_mm=None, compare_rear_shims=False, small_seat=False):
    _, geometry = inspect_trial(spec, shims)
    head_casing = geometry["caster_envelope_to_shell_mm"]
    inside_budget = geometry["inner_shell_clearance_mm"]
    outside_budget = min(geometry["outer_shell_clearance_mm"], head_casing)
    if small_seat:
        inside_budget, face_budget = small_seat_budgets(spec, shims)
        outside_budget = min(face_budget, head_casing)
    outer_step = max(outer for outer, _, _ in readings.values())
    inner_step_low = min(inner for _, inner, _ in readings.values())
    inner_step_high = max(inner for _, _, inner in readings.values())
    # The seam deviations are relative to the smooth surface. Include both
    # when the relief at the seam is more favorable than the smooth wall.
    outer_high = outer_baseline + max(outer_step + uncertainty, 0.0)
    inner_low = inner_baseline[0] + min(inner_step_low - uncertainty, 0.0)
    inner_high = inner_baseline[1] + max(inner_step_high + uncertainty, 0.0)
    inner_clearance = inside_budget + inner_low
    outer_clearance = outside_budget - outer_high
    min_contact = spec.tire_preload + wheel_radius_delta[0] - inner_high
    max_contact = spec.tire_preload + wheel_radius_delta[1] - inner_low
    critical_angle = max(readings, key=lambda angle: readings[angle][0])
    report = {
        "nominal_shell_diameter_mm": spec.diameter,
        "shell_wall_mm": spec.wall, "outer_shims_per_side": shims,
        "model_preload_mm": spec.tire_preload,
        "smooth_inner_radius_offset_mm": list(inner_baseline),
        "smooth_outer_max_radius_offset_mm": outer_baseline,
        "tire_radius_offset_mm": list(wheel_radius_delta),
        "remaining_inner_magnet_gap_mm": round(inner_clearance, 3),
        "remaining_outer_hard_part_gap_mm": round(outer_clearance, 3),
        "wheel_geometric_overlap_mm": [round(min_contact, 3), round(max_contact, 3)],
        "highest_outer_point_deg": critical_angle,
        "lowest_inner_seam_point_deg": min(readings, key=lambda angle: readings[angle][1]),
        "highest_inner_seam_point_deg": max(readings, key=lambda angle: readings[angle][2]),
        "static_fit_screen_pass": min(inner_clearance, outer_clearance, min_contact) > 0.05,
    }
    if small_seat:
        report['magnet_seat'] = '10x10x2'
        report['model_warning'] = 'Rigid fit only. Check the coupled wheel loads separately.'
    if max_overlap is not None:
        contact_threshold = inner_high - wheel_radius_delta[0] + 0.05
        low = max(0.0, contact_threshold)
        high = min(1.5, inner_low + max_overlap - wheel_radius_delta[1])
        trial = (low + high) / 2 if low <= high and high > contact_threshold else None
        report["common_preload_mm"] = {
            "min": low, "max": high,
            "trial": trial,
            "current_within_band": low <= spec.tire_preload <= high and contact_threshold < spec.tire_preload,
        }
        report["static_fit_screen_pass"] &= report["common_preload_mm"]["current_within_band"]
    if rear_caster_shim_mm is not None or compare_rear_shims:
        stacks = SHIM_STACKS_MM if compare_rear_shims else (rear_caster_shim_mm,)
        results = {shim: check_rear_caster(spec, shim, inner_low, inner_high, small_seat=small_seat) for shim in stacks}
        if compare_rear_shims:
            candidates = [shim for shim, result in results.items()
                          if result["hard_clearance_pass"] and result["static_contact_through_seam"]]
            report["rear_caster_shim_comparison"] = {
                "first_unpowered_trial_mm": candidates[0] if candidates and report["static_fit_screen_pass"] else None,
                "stacks": list(results.values()),
            }
        if rear_caster_shim_mm is not None:
            report["rear_caster"] = results[rear_caster_shim_mm]
            report["static_fit_screen_pass"] &= report["rear_caster"]["hard_clearance_pass"]
            if small_seat:
                report["static_fit_screen_pass"] &= report["rear_caster"]["static_contact_through_seam"]
        if small_seat and compare_rear_shims:
            report["static_fit_screen_pass"] &= bool(candidates)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("--diameter-mm", type=float, choices=NOMINAL_SHELL_DIAMETERS_MM, default=Spec.diameter)
    parser.add_argument("--wall-mm", type=float, choices=(2.0, 3.0), required=True)
    parser.add_argument("--small-seat", action="store_true", help="240 x 2 flat 10 x 10 x 2 trial only")
    parser.add_argument("--outer-shims", type=int, choices=(0, 1), default=0)
    parser.add_argument("--rear-caster-shim-mm", type=float, choices=SHIM_STACKS_MM,
                        help="Include the rear caster's hard clearance and ball reach for this shim stack")
    parser.add_argument("--compare-rear-shims", action="store_true",
                        help="Compare all rear caster shim stacks for the first unpowered trial")
    parser.add_argument("--uncertainty-mm", type=float, required=True)
    parser.add_argument("--max-wheel-overlap-mm", type=float, help="Measured maximum acceptable wheel compression")
    parser.add_argument("--wheel-preload-mm", type=float, default=Spec.tire_preload,
                        help="Nominal preload used to build the candidate wheel support")
    parser.add_argument("--inner-radius-offset-mm", type=float, nargs=2, metavar=("MIN", "MAX"),
                        help="Measured smooth inner radius offsets from the CAD radius, with uncertainty")
    parser.add_argument("--outer-max-radius-offset-mm", type=float,
                        help="Measured maximum smooth outer radius offset from half the nominal diameter, with uncertainty")
    parser.add_argument("--wheel-diameter-range-mm", type=float, nargs=2, metavar=("MIN", "MAX"),
                        help="Measured tire diameter range with uncertainty, including runout")
    parser.add_argument("--measured-fit", type=Path,
                        help="CSV of absolute shell and tire dimensions with independent uncertainty for each")
    parser.add_argument("--radius-points", type=Path,
                        help="Use measured shell points instead of the radius rows in --measured-fit")
    args = parser.parse_args()
    if not 0 < args.uncertainty_mm < 2:
        parser.error("Specify positive measurement uncertainty below 2 mm")
    if args.max_wheel_overlap_mm is not None and not 0.05 < args.max_wheel_overlap_mm <= 2:
        parser.error("Supply a measured maximum compression between 0.05 and 2 mm")
    if not 0 <= args.wheel_preload_mm <= 1.5:
        parser.error("Wheel preload must be between 0 and 1.5 mm")
    radius_values = (args.inner_radius_offset_mm, args.outer_max_radius_offset_mm, args.wheel_diameter_range_mm)
    if args.radius_points is not None and args.measured_fit is None:
        parser.error("--radius-points requires --measured-fit for the shell span, wall thickness and tire diameter")
    if args.measured_fit is not None and any(value is not None for value in radius_values):
        parser.error("Use either the measured-fit CSV or the three manual offsets, not both")
    if any(value is not None for value in radius_values) and any(value is None for value in radius_values):
        parser.error("Provide both shell radius bounds and the tire diameter range together")
    inner_baseline, outer_baseline, wheel_radius_delta = (0.0, 0.0), 0.0, (0.0, 0.0)
    if args.inner_radius_offset_mm is not None:
        inner_low, inner_high = args.inner_radius_offset_mm
        outer_baseline = args.outer_max_radius_offset_mm
        diameter_low, diameter_high = args.wheel_diameter_range_mm
        if (not all(map(isfinite, (inner_low, inner_high, outer_baseline, diameter_low, diameter_high))) or
                inner_low > inner_high or diameter_low <= 0 or diameter_low > diameter_high):
            parser.error("Radius offsets and tire diameters need finite, ordered bounds and positive diameters")
        inner_baseline = (inner_low, inner_high)
        wheel_radius_delta = (diameter_low / 2 - Spec.wheel_radius, diameter_high / 2 - Spec.wheel_radius)
    try:
        spec = Spec(diameter=args.diameter_mm, wall=args.wall_mm, tire_preload=args.wheel_preload_mm)
        measured_fit = None
        radius_details = None
        if args.measured_fit is not None:
            measured_fit = read_fit_measurements(args.measured_fit, radius_points=args.radius_points)
            if args.radius_points is not None:
                radius_bounds, radius_details = read_radius_points(args.radius_points)
                measured_fit.update(radius_bounds)
            inner_baseline = tuple(radius - spec.inside for radius in measured_fit["smooth_inner_radius"])
            outer_baseline = measured_fit["smooth_outer_radius"][1] - spec.outside
            wheel_radius_delta = tuple(diameter / 2 - spec.wheel_radius for diameter in measured_fit["tire_diameter"])
        report = check(read_measurements(args.file), spec, args.outer_shims, args.uncertainty_mm,
                       args.max_wheel_overlap_mm, inner_baseline=inner_baseline, outer_baseline=outer_baseline,
                       wheel_radius_delta=wheel_radius_delta, rear_caster_shim_mm=args.rear_caster_shim_mm,
                       compare_rear_shims=args.compare_rear_shims, small_seat=args.small_seat)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    span_screen_pass = True
    if measured_fit is not None:
        span_upper = measured_fit["shell_span"][1]
        span_screen_pass = span_upper <= SHELL_DIAMETER_LIMIT_MM
        report["measured_fit"] = {
            "radius_source": "sampled_coordinates" if args.radius_points is not None else "measured_bounds",
            "dimension_bounds_with_uncertainty_mm": {name: [round(value, 3) for value in bounds]
                                                     for name, bounds in measured_fit.items()},
            "archived_shell_diameter_limit_mm": SHELL_DIAMETER_LIMIT_MM,
            "shell_limit_revision_cst": "2026-12-17 08:21:39",
            "shell_span_margin_mm": round(SHELL_DIAMETER_LIMIT_MM - span_upper, 6),
            "measured_shell_span_screen_pass": span_screen_pass,
        }
        if radius_details is not None:
            report["measured_fit"]["radius_points"] = radius_details
    print(json.dumps(report, indent=2))
    return int(not span_screen_pass or not report["static_fit_screen_pass"])


if __name__ == "__main__":
    raise SystemExit(main())
