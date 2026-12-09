"""Generate the PCB2 bench bearing fixture from the actual mounting-hole data."""

import argparse
from itertools import product
import json
from math import asin, cos, degrees, hypot, radians, sin

from build_mechanical_model import (
    PCB_THICKNESS, ROOT, Vec, box, check_meshes, drilled_head_pcb, export_glb, export_stl,
    head_interface, solid_boxes,
)
from head_mount_geometry import HEAD_STANDOFF_HEIGHT


DIRECTORY = ROOT / 'hardware' / '结构' / '光电标定夹具'
STEP_DEG = 22.5
INDEX_RADIUS = 32
THICKNESS = 3.2
INDEX_HALF = 1.6
PIVOT_HALF = 1.65
SPACER = .5
ROTOR_Z = THICKNESS + SPACER
BOARD_BOTTOM = ROTOR_Z + THICKNESS + HEAD_STANDOFF_HEIGHT


def square_hole(x, y, half, start, end):
    return ((x - half, x + half), (y - half, y + half), (start, end))


def fixture(interface):
    base_blank = [((-x, x), (-y, y), (0, THICKNESS)) for x, y in
                  ((35.5, 15), (32.5, 23), (27, 27), (23, 32.5), (15, 35.5))]
    coordinates = [(INDEX_RADIUS * cos(radians(i * STEP_DEG)), INDEX_RADIUS * sin(radians(i * STEP_DEG)))
                   for i in range(16)]
    base_cuts = [square_hole(x, y, INDEX_HALF, -.1, THICKNESS + .1) for x, y in coordinates]
    base_cuts += [square_hole(0, 0, PIVOT_HALF, -.1, THICKNESS + .1),
                  square_hole(0, 0, 3, -.1, 1.7),
                  ((34.6, 36.0), (-1.2, 1.2), (-.1, THICKNESS + .1)),
                  ((-36.0, -34.6), (-.7, .7), (-.1, THICKNESS + .1))]
    base, _ = solid_boxes('Bearing index base', 'Optical fixture', base_blank, base_cuts)

    rotor_span = (ROTOR_Z, ROTOR_Z + THICKNESS)
    rotor_blank = [((-26, 26), (-4, 4), rotor_span),
                   ((25.5, 35.4), (-3.8, 3.8), rotor_span)]
    rotor_cuts = [square_hole(0, 0, PIVOT_HALF, -.1, rotor_span[1] + .1),
                  square_hole(INDEX_RADIUS, 0, INDEX_HALF, -.1, rotor_span[1] + .1),
                  ((34.55, 35.6), (-.7, .7), (ROTOR_Z - .1, rotor_span[1] + .1))]
    spacers = []
    for ref, x, y, drill, _ in interface['mounts']:
        rotor_blank.append(((x - 4, x + 4), (min(-.2, y - 4), max(.2, y + 4)), rotor_span))
        rotor_cuts.append(square_hole(x, y, (drill + .3) / 2, -.1, rotor_span[1] + .1))
        spacers.append(box(f'PCB2 {ref} standoff envelope', 'Optical fixture', 'spacer',
                           Vec(x, y, BOARD_BOTTOM - HEAD_STANDOFF_HEIGHT / 2), (5.5, 5.5, HEAD_STANDOFF_HEIGHT)))
    rotor, _ = solid_boxes('Bearing index PCB holder', 'Optical fixture', rotor_blank, rotor_cuts)
    return base, rotor, spacers, base_blank, rotor_blank, coordinates


def ray_intersects(origin, direction, bounds):
    enter, leave = 0.0, float('inf')
    for position, velocity, (low, high) in zip(origin, direction, bounds, strict=True):
        if abs(velocity) < 1e-8:
            if not low <= position <= high:
                return False
            continue
        near, far = sorted(((low - position) / velocity, (high - position) / velocity))
        enter, leave = max(enter, near), min(leave, far)
    return enter <= leave


def rotate_xy(vec, angle):
    return Vec(vec.x * cos(angle) - vec.y * sin(angle),
               vec.x * sin(angle) + vec.y * cos(angle), vec.z)


def check_fixture(interface, base_blank, rotor_blank, spacers, coordinates):
    assert len(interface['mounts']) == 4 and len(interface['windows']) == 8
    assert interface['windows'][0][0] == 'D1' and abs(interface['windows'][0][2]) < .05
    assert all(any(px[0] + INDEX_HALF < x < px[1] - INDEX_HALF and
                   py[0] + INDEX_HALF < y < py[1] - INDEX_HALF for px, py, _ in base_blank)
               for x, y in coordinates)
    outlines = [*rotor_blank, *(spacer.bounds() for spacer in spacers)]
    for window, yaw_error_deg, elevation_deg in product(interface['windows'], (-22.5, 0, 22.5), (15, 30, 47, 55)):
        ref, x, y, angle_deg, height = window
        elevation = radians(elevation_deg)
        ray = rotate_xy(Vec(cos(elevation), 0, -sin(elevation)), radians(angle_deg + yaw_error_deg))
        origin = Vec(x, y, BOARD_BOTTOM + PCB_THICKNESS + height)
        assert not any(ray_intersects(origin, ray, bounds) for bounds in outlines), (ref, yaw_error_deg, elevation_deg)
        for slot in range(16):
            angle = radians(slot * STEP_DEG)
            assert not any(ray_intersects(rotate_xy(origin, angle), rotate_xy(ray, angle), bounds)
                           for bounds in base_blank), (ref, slot, yaw_error_deg, elevation_deg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only', action='store_true')
    args = parser.parse_args()
    interface = head_interface()
    base, rotor, spacers, base_blank, rotor_blank, coordinates = fixture(interface)
    check_meshes([base, rotor, *spacers])
    check_fixture(interface, base_blank, rotor_blank, spacers, coordinates)
    if not args.check_only:
        DIRECTORY.mkdir(exist_ok=True)
        export_stl(base, DIRECTORY / '16档方位底座.stl')
        export_stl(rotor, DIRECTORY / 'PCB2旋转托板.stl')
        pcb = drilled_head_pcb(BOARD_BOTTOM + PCB_THICKNESS / 2, interface)
        export_glb([base, rotor, *spacers, pcb], DIRECTORY / 'PCB2光电标定夹具.glb')
    # Worst ideal play from two square pivot holes plus two square index holes with nominal pins.
    worst_play = 2 * (PIVOT_HALF + INDEX_HALF - 3.0) * 2**.5
    print(json.dumps({
        'index_positions': len(coordinates),
        'index_interval_deg': STEP_DEG,
        'pcb_hole_pitch_mm': [round(2 * abs(interface['mounts'][0][i]), 2) for i in (1, 2)],
        'estimated_nominal_angular_play_deg': round(degrees(asin(worst_play / INDEX_RADIUS)), 2),
        'solid_petg_two_plates_g': round(base.mass_g + rotor.mass_g, 2),
        'checked_fixture_ray_poses': len(interface['windows']) * 3 * 4 * 16,
    }, indent=2))


if __name__ == '__main__':
    main()
