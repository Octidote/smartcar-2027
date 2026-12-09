"""Screen supplier dimensions against the current motor side plate."""

import argparse
import json
from math import cos, isfinite, pi, sqrt
from pathlib import Path

from build_drive_mount import GEOMETRY
from check_motor_packaging import belt_center


def measured(data, name, *, allow_zero=False):
    value = data[name]
    if type(value) not in (float, int) or not isfinite(value) or not (0 <= value <= 100 if allow_zero else 0 < value <= 100):
        raise ValueError(f"{name} must be a finite millimetre dimension")
    return value


def slot_travel(slot_radius, part_radius, x, y, error):
    # Use the inscribed radius of the 48-segment end arcs used for the plate.
    clearance = slot_radius * cos(pi / 48) - part_radius
    transverse = abs(y) + error
    if clearance <= transverse:
        return None
    extra = sqrt(clearance**2 - transverse**2)
    travel = GEOMETRY['adjust'] + extra - error
    return [-travel - x, travel - x] if travel > 0 else None


def assess(data, error):
    screws = data['holes_from_shaft_mm']
    if data['thread'] != 'M3':
        raise ValueError('The current side plate uses two M3 mounting screws')
    if (not isinstance(screws, list) or len(screws) != 2 or any(
            not isinstance(pair, list) or len(pair) != 2 or any(
                type(v) not in (int, float) or not isfinite(v) or abs(v) > 40 for v in pair) for pair in screws)):
        raise ValueError('Supply the two [X,Y] threaded-hole centers relative to the shaft')
    screws = sorted(screws, key=lambda point: point[1])
    if screws[0][1] >= 0 or screws[1][1] <= 0:
        raise ValueError('Supply one mounting hole on either side of the shaft in the intended orientation')
    boss = measured(data, 'pilot_diameter_mm', allow_zero=True)
    boss_height = measured(data, 'pilot_height_mm', allow_zero=True)
    if (boss == 0) != (boss_height == 0):
        raise ValueError('Specify zero diameter and zero height together for a motor without a pilot')
    shaft = measured(data, 'shaft_diameter_mm')
    screw_length = measured(data, 'screw_under_head_length_mm')
    washer = measured(data, 'washer_stack_mm', allow_zero=True)
    depth = measured(data, 'minimum_tapped_depth_mm')
    engagement = measured(data, 'minimum_required_engagement_mm')

    plate_thickness = GEOMETRY['plateHi'] - GEOMETRY['plateLo']
    intervals = [slot_travel(GEOMETRY['motorScrewSlot']/2, 1.5, x, y - sign * GEOMETRY['boltSpacing']/2, error)
                 for sign, (x, y) in zip((-1, 1), screws, strict=True)]
    clearance_diameter = max(shaft, boss) + error
    opening = slot_travel(GEOMETRY['pilotSlot']/2, clearance_diameter/2, 0, 0, error)
    travel = None
    if opening is not None and all(interval is not None for interval in intervals):
        lower = max(interval[0] for interval in (*intervals, opening))
        upper = min(interval[1] for interval in (*intervals, opening))
        if lower <= upper:
            travel = [lower, upper]
    mid_available = travel is not None and travel[0] <= 0 <= travel[1]
    full_travel = (travel is not None and travel[0] <= -GEOMETRY['adjust'] and travel[1] >= GEOMETRY['adjust'])
    projection = screw_length - plate_thickness - washer
    # Screw, plate and washer measurements each contribute to engagement uncertainty.
    low_projection, high_projection = projection - 3 * error, projection + 3 * error
    screws_fit = low_projection >= engagement and high_projection < depth - error
    return {
        'nominal_center_distance_mm': belt_center(), 'usable_motor_offset_mm': travel,
        'nominal_slot_position_fits': mid_available, 'full_design_slot_travel_fits': full_travel,
        'screw_projection_mm': [low_projection, high_projection], 'screw_depth_pass': screws_fit,
        'pilot_protrusion_past_plate_upper_mm': max(0, boss_height - plate_thickness + 2 * error) if boss else 0,
        'mounting_screen_pass': mid_available and screws_fit,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dimensions', type=Path)
    parser.add_argument('--uncertainty-mm', type=float, required=True)
    args = parser.parse_args()
    if not 0 < args.uncertainty_mm <= 1:
        parser.error('Use positive one-sided measurement uncertainty up to 1 mm')
    try:
        data = json.loads(args.dimensions.read_text(encoding='utf-8-sig'))
        report = assess(data, args.uncertainty_mm)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    return int(not report['mounting_screen_pass'])


if __name__ == '__main__':
    raise SystemExit(main())
