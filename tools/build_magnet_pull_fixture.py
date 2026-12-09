"""Build two-tray pull-test hardware for the for-and-aft bar-magnet pairs."""

import argparse
from itertools import product
from math import cos, radians, sin

from build_mechanical_model import ROOT, check_meshes, export_stl, solid_boxes


DIRECTORY = ROOT / 'hardware' / '结构' / '磁力夹具'
FLOOR_MM = .9
TRAY_HALF_X = 28
TRAY_HALF_Y = 17
MAGNET_CENTER_X = 12.5
POCKET_HALF_X = 5.30
POCKET_HALF_Y = 10.30
SPACER_HEIGHTS_MM = (4.3, 5.3, 6.1, 6.2, 6.6)


def pull_tray():
    base = [((-TRAY_HALF_X, TRAY_HALF_X), (-TRAY_HALF_Y, TRAY_HALF_Y), (0, FLOOR_MM)),
            ((-6.4, 6.4), (-8, 8), (FLOOR_MM, 7.6))]
    # Recess the pull cord into the mating face. It must sit above the spacer contact plane.
    cuts = [((-2.2, 2.2), (-7, 7), (-.1, 2.0))]
    for y in (-5.0, 5.0):
        cuts.append(((-1.7, 1.7), (y - 1.7, y + 1.7), (-.1, 7.7)))
    for side in (-1, 1):
        center = side * MAGNET_CENTER_X
        base.append(((center - 6.35, center + 6.35), (-11.55, 11.55), (FLOOR_MM, 7.6)))
        cuts.append(((center - POCKET_HALF_X, center + POCKET_HALF_X),
                     (-POCKET_HALF_Y, POCKET_HALF_Y), (FLOOR_MM, 7.7)))
        tie_x = side * 24
        base.append((tuple(sorted((side * 18.6, side * TRAY_HALF_X))), (-4, 4), (FLOOR_MM, 2.8)))
        cuts.append(((tie_x - 1.8, tie_x + 1.8), (-2, 2), (-.1, 2.9)))
    return solid_boxes('Magnet pull test tray', 'Test fixture', base, cuts)


def spacer(height):
    return solid_boxes('Magnet pull test spacer', 'Test fixture',
                       [((-21.5, 21.5), (-14.5, 14.5), (0, height))],
                       [((-20, 20), (-13, 13), (-.1, height + .1))])


def check_fixture(tray, rings):
    check_meshes([tray, *rings])
    assert 2 * MAGNET_CENTER_X == 25
    assert 2 * POCKET_HALF_X - 10 >= .5 and 2 * POCKET_HALF_Y - 20 >= .5
    # The midpoints of all four spacer rails remain covered throughout the studied yaw and lateral offsets.
    contacts = ((-20.75, 0), (20.75, 0), (0, -13.75), (0, 13.75))
    for yaw, shift in product(range(-20, 21), (-1, 1)):
        c, s = cos(radians(yaw)), sin(radians(yaw))
        for x, y in contacts:
            assert abs(c*x + s*(y - shift)) <= TRAY_HALF_X - 1
            assert abs(-s*x + c*(y - shift)) <= TRAY_HALF_Y - 1
    for part, height in zip(rings, SPACER_HEIGHTS_MM, strict=True):
        assert part.bounds()[2] == (0, height)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only', action='store_true')
    args = parser.parse_args()
    tray, _ = pull_tray()
    rings = [spacer(height)[0] for height in SPACER_HEIGHTS_MM]
    check_fixture(tray, rings)
    if not args.check_only:
        DIRECTORY.mkdir(exist_ok=True)
        export_stl(tray, DIRECTORY / '双磁铁托盘_打印两件.stl')
        for ring, height in zip(rings, SPACER_HEIGHTS_MM, strict=True):
            export_stl(ring, DIRECTORY / f'定距框_{height:.1f}mm.stl')
    print(f'Pockets: {2*POCKET_HALF_X:.1f} x {2*POCKET_HALF_Y:.1f} mm, 25.0 mm centres')
    for height in SPACER_HEIGHTS_MM:
        print(f'Spacer {height:.1f} mm -> nominal magnet-face gap {height + 2*FLOOR_MM:.1f} mm')
    print(f'Two trays plus five spacers: {2*tray.mass_g + sum(r.mass_g for r in rings):.1f} g solid PETG')


if __name__ == '__main__':
    main()
