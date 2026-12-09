"""Screen a candidate 3S battery's dimensions and untouched leads against the tray."""

import argparse
import json
from math import isfinite
from pathlib import Path

from body_battery_harness import FACTORY_BALANCE, FACTORY_LEAD, factory_lead_required_mm
from body_harness_data import rounded_path
from build_mechanical_model import PACK_MAXIMUM


ROUTES = (FACTORY_LEAD, FACTORY_BALANCE)


def assess(paths, dimensions, errors, leads, reserve):
    clearance = [limit - size - error for limit, size, error in zip(PACK_MAXIMUM, dimensions, errors, strict=True)]
    length_min = dimensions[0] - errors[0]
    wire_checks = {}
    for route, available in zip(ROUTES, leads, strict=True):
        data = paths[route]
        points, radius = data['control_points_mm'], data['bend_radius_mm']
        if (not isfinite(radius) or radius <= 0 or len(points) < 2 or
                any(len(point) != 3 or not all(map(isfinite, point)) for point in points) or
                any(a == b for a, b in zip(points, points[1:]))):
            raise ValueError(f'Invalid coordinates or bend radius for {route}')
        _, length = rounded_path(points, radius)
        required = factory_lead_required_mm(length, length_min)
        remaining = available - required
        wire_checks[route] = {'required_before_reserve_mm': round(required, 2), 'available_mm': available,
                              'remaining_mm': round(remaining, 2), 'pass': remaining > reserve}
    case_pass = min(clearance) >= 0
    return {'body_pass': case_pass, 'body_clearance_at_upper_dimensions_mm': [round(gap, 3) for gap in clearance],
            'lead_reserve_mm': reserve, 'wires': wire_checks,
            'model_pass': case_pass and all(wire['pass'] for wire in wire_checks.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', type=Path, help='Current harness route JSON, from the battery-branch assembly')
    parser.add_argument('--pack-mm', nargs=3, type=float, required=True, metavar=('LENGTH', 'WIDTH', 'HEIGHT'))
    parser.add_argument('--error-mm', nargs=3, type=float, required=True, metavar=('LENGTH', 'WIDTH', 'HEIGHT'))
    parser.add_argument('--lead-min-mm', nargs=2, type=float, required=True, metavar=('XT30', 'BALANCE'))
    parser.add_argument('--lead-reserve-mm', type=float, required=True, help='Extra length beyond the static installed route')
    args = parser.parse_args()
    if (not all(map(isfinite, (*args.pack_mm, *args.error_mm, *args.lead_min_mm, args.lead_reserve_mm))) or
            any(not 0 <= error < dimension <= 200 for dimension, error in zip(args.pack_mm, args.error_mm, strict=True)) or
            any(value <= 0 for value in args.lead_min_mm) or args.lead_reserve_mm < 0):
        parser.error('Specify finite battery dimensions, smaller nonnegative errors and positive usable lead lengths')
    try:
        data = json.loads(args.paths.read_text(encoding='utf-8-sig'))
        result = assess(data['routes'], args.pack_mm, args.error_mm, args.lead_min_mm, args.lead_reserve_mm)
    except (KeyError, OSError, TypeError, ValueError) as error:
        parser.error(f'Cannot check battery harness paths: {error}')
    print(json.dumps(result, indent=2))
    return int(not result['model_pass'])


if __name__ == '__main__':
    raise SystemExit(main())
