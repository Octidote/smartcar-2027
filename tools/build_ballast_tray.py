"""Fit a fore-aft adjustable ballast cradle below the existing battery tray."""

import argparse
from itertools import product
import json

from build_bar_magnet_mount import trial_assembly
from build_mechanical_model import (
    ROOT, TRAY_BOTTOM, TRAY_FLOOR, TRAY_NAME, Spec, Vec, bounds_distance, box, box_distance, check_meshes,
    drive, export_glb, export_stl, rear_support, solid_boxes, tray_geometry,
)


DIRECTORY = ROOT / 'hardware' / '结构'
BOLT_X = (-34.3, 10.5)
CRADLE_BOTTOM = -99.5
STOCK_FLOOR = -96.3
RIM_TOP = -78.3
CAVITY_X = (-31.0, 7.5)
CAVITY_Y = 11.4
STOCK_MM = (24., 22., 23.)
STEEL_DENSITY_G_PER_MM3 = .00785
STEEL_CAPACITY_G = STOCK_MM[0] * STOCK_MM[1] * STOCK_MM[2] * STEEL_DENSITY_G_PER_MM3
SPACER_MM = 7.0
PACK_X = {'rear': -18.75, 'center': -11.75, 'front': -4.75}
STRAP_X = (-14.2, -9.3)


def battery_with_seats():
    base, cuts = tray_geometry()
    for x in BOLT_X:
        cuts.append(((x - 1.7, x + 1.7), (-1.7, 1.7), (TRAY_BOTTOM - .2, TRAY_FLOOR + .2)))
        cuts.append(((x - 2.9, x + 2.9), (-2.9, 2.9), (TRAY_FLOOR - 1.8, TRAY_FLOOR + .2)))
    return solid_boxes(TRAY_NAME, 'Inner chassis', base, cuts)[0]


def ballast_cradle():
    base = [((-38.2, 14.0), (-13.3, 13.3), (CRADLE_BOTTOM, RIM_TOP))]
    cuts = [(CAVITY_X, (-CAVITY_Y, CAVITY_Y), (STOCK_FLOOR, RIM_TOP + .2))]
    for (lo, hi), x in zip(((-38.2, CAVITY_X[0]), (CAVITY_X[1], 14.0)), BOLT_X, strict=True):
        # Tall ends meet the battery tray. Load the captive nut from the side.
        base.append(((lo, hi), (-5., 5.), (RIM_TOP, TRAY_BOTTOM)))
        cuts.append(((x - 2.9, x + 2.9), (-3.3, 5.2), (-76.8, -74.3)))
        cuts.append(((x - 1.7, x + 1.7), (-1.7, 1.7), (-78.1, TRAY_BOTTOM + .2)))
    for x in STRAP_X:
        strap_x = (x - 1.55, x + 1.55)
        cuts.append((strap_x, (-12.4, 12.4), (CRADLE_BOTTOM - .1, CRADLE_BOTTOM + 1.3)))
        for side in (-1, 1):
            strap_y = tuple(sorted((side * 10.75, side * 12.35)))
            cuts.append((strap_x, strap_y, (CRADLE_BOTTOM - .1, RIM_TOP + .2)))
    return solid_boxes('Adjustable ballast cradle', 'Inner chassis', base, cuts)


def ballast_spacer():
    return solid_boxes('Ballast end spacer', 'Inner chassis',
                       [((0, SPACER_MM), (-11, 11), (0, 14))],
                       [((-1, SPACER_MM + 1), (-8, 8), (2, 12))], 'spacer')[0]


def ballast_tie_envelopes():
    # Maximum steel stack, two 2.5 x 1.0 mm ties and heads up to 4.5 x 5 x 3 mm.
    top = STOCK_FLOOR + STOCK_MM[2]
    for index, x in enumerate(STRAP_X, 1):
        width = (x - 1.25, x + 1.25)
        ties = [(width, (-12.25, 12.25), (CRADLE_BOTTOM, CRADLE_BOTTOM + 1.0)),
                (width, (-12.25, 12.25), (top, top + 1.0)),
                (width, (-12.25, -11.25), (CRADLE_BOTTOM, top + 1.0)),
                (width, (11.25, 12.25), (CRADLE_BOTTOM, top + 1.0)),
                ((x - 2.25, x + 2.25), (-2.5, 2.5), (top, top + 3.0))]
        yield solid_boxes(f'Ballast cable tie {index}', 'Inner chassis', ties, [], 'spacer')[0]


def ballast_parts(position):
    parts = [battery_with_seats(), ballast_cradle()[0]]
    x = PACK_X[position]
    parts.append(box('Removable ballast envelope', 'Inner chassis', 'metal',
                     Vec(x, 0, STOCK_FLOOR + STOCK_MM[2] / 2), STOCK_MM))
    spacer = ballast_spacer()
    rear_count = ('rear', 'center', 'front').index(position)
    starts = [CAVITY_X[0] + .15 + i*SPACER_MM for i in range(rear_count)]
    starts += [CAVITY_X[1] - .15 - (i+1)*SPACER_MM for i in range(2-rear_count)]
    for index, start in enumerate(starts, 1):
        parts.append(box(f'Ballast spacer envelope {index}', 'Inner chassis', 'spacer',
                         Vec(start + SPACER_MM/2, 0, STOCK_FLOOR + 7), (SPACER_MM, 22, 14), spacer.mass_g))
    return parts


def fit_ballast(parts, position):
    keep = [p for p in parts if p.name != TRAY_NAME and not p.name.startswith('Removable ballast envelope')]
    return [*keep, *ballast_parts(position)]


def check_fit(spec, wheel_parts, cradle, cells):
    clearance = spec.inside - max(v.length() for v in cradle.vertices)
    tire_gap = min(box_distance(cradle, p) for p in wheel_parts if p.name.endswith('crowned tread'))
    rear_gap = min(box_distance(cradle, p) for p in wheel_parts if p.name.startswith('Rear support'))
    drive_bounds = [p.bounds() for p in wheel_parts if p.group.endswith(' drive')]
    drive_gap = min(bounds_distance(cell, part) for cell, part in product(cells, drive_bounds))
    assert min(clearance, tire_gap, rear_gap, drive_gap) >= 1.2, (clearance, tire_gap, rear_gap, drive_gap)
    return clearance, tire_gap, rear_gap, drive_gap


def check_stock_stations():
    for position in PACK_X:
        _, _, stock, *spacers = ballast_parts(position)
        occupied = sorted([stock, *spacers], key=lambda part: part.bounds()[0][0])
        assert CAVITY_X[0] < occupied[0].bounds()[0][0] and occupied[-1].bounds()[0][1] < CAVITY_X[1]
        for left, right in zip(occupied, occupied[1:]):
            assert left.bounds()[0][1] <= right.bounds()[0][0]
        assert STOCK_MM[1] / 2 <= CAVITY_Y and stock.bounds()[2][1] <= TRAY_BOTTOM - 3.0
        for tab_x in STRAP_X:
            lo, hi = stock.bounds()[0]
            assert lo <= tab_x - 1.55 and tab_x + 1.55 <= hi


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only', action='store_true')
    args = parser.parse_args()
    battery = battery_with_seats()
    cradle, cells = ballast_cradle()
    spacer = ballast_spacer()
    check_meshes((battery, cradle, spacer))
    check_stock_stations()
    worst = (float('inf'),) * 4
    for diameter, wall in product((238.8, 240., 241.2), (1.7, 2., 2.3, 2.7, 3., 3.3)):
        spec = Spec(diameter=diameter, wall=wall)
        wheel_parts, _ = rear_support(spec)
        wheel_parts = list(wheel_parts)
        for side in (-1, 1):
            drive(wheel_parts, spec, side)
        gaps = check_fit(spec, wheel_parts, cradle, cells)
        worst = tuple(map(min, zip(worst, gaps)))
    if not args.check_only:
        assembly, _, _ = trial_assembly(Spec())
        export_glb(fit_ballast(assembly, 'center'), DIRECTORY / '珠走玉盘-机械布局_v9试样.glb')
        export_stl(battery, DIRECTORY / '电池托架_v2.stl')
        export_stl(cradle, DIRECTORY / '低位配重托架_v1.stl')
        export_stl(spacer, DIRECTORY / '配重限位块_7mm.stl')
    print(json.dumps({
        'cases': 18,
        'minimum_gaps_mm': dict(zip(('shell', 'tire', 'rear_support', 'drive'), (round(v, 2) for v in worst))),
        'steel_capacity_g': round(STEEL_CAPACITY_G, 1),
        'steel_center_x_mm': PACK_X,
        'steel_full_height_center_z_mm': STOCK_FLOOR + STOCK_MM[2] / 2,
        'added_petg_g': round(cradle.mass_g + 2*spacer.mass_g, 2),
    }, indent=2))


if __name__ == '__main__':
    main()
