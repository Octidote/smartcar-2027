"""Build the 10 x 20 x 6 mm bar-magnet trial assembly and printable mounts."""

import argparse
from dataclasses import replace
from itertools import product
import json
from pathlib import Path

from build_mechanical_model import (
    NOMINAL_SHELL_DIAMETERS_MM, ROOT, X, Z, Spec, Vec, bounds_distance, box, box_distance, caster_adapter,
    center_of_mass, check_assembly, check_head_mount, check_meshes, export_glb, export_stl, head_deck,
    inner_shim_height, make_assembly, solid_boxes, translate_part,
)
from head_mount_geometry import (
    HEAD_DECK_BOTTOM, INNER_BRIDGE_TOP, MAGNET_FACE_X, MAGNET_MAX_SHIMS, MAGNET_SHIM_MM,
    CasterJoint, HeadMagnetSeat, InnerMagnetSeat, inner_bridge_blanks,
)
from size_magnet_coupling import Magnet, head_force_n


BAR_SIZE = (10., 20., 6.)
BAR_MASS_G = 9.0
POCKET_X = 5.55
POCKET_Y = 10.35
HOLDER_X = 6.65
HOLDER_Y = 11.8
FLOOR_MM = .9
INNER_FACE_RECESS_MM = .6
SCREW_Y = 3.5
WEB_HEIGHT = 5.2
STRUCTURE = ROOT / 'hardware' / '结构'


def screw_holes(z):
    return [((-1.7, 1.7), (y - 1.7, y + 1.7), z) for y in (-SCREW_Y, SCREW_Y)]


def holder(spec, inside):
    seat = InnerMagnetSeat(spec.outside, 5, 6) if inside else HeadMagnetSeat(spec.outside, 5, 6)
    if inside:
        group, center_x, mount_z, direction = 'Inner chassis', seat.face_x, INNER_BRIDGE_TOP, 1
        shell_face_z = seat.face_z - INNER_FACE_RECESS_MM
        base_shift = inner_shim_height(spec)
    else:
        group, center_x, mount_z, direction = 'Outer head', MAGNET_FACE_X, spec.outside + HEAD_DECK_BOTTOM, -1
        shell_face_z = seat.base_z
        base_shift = 0
    face_depth = direction * (shell_face_z - mount_z)
    bridge_half_x = center_x - HOLDER_X
    wall_boxes = [((-bridge_half_x, bridge_half_x), (-8, 8), (0, WEB_HEIGHT))]
    slots = screw_holes((-.2, WEB_HEIGHT + .2))
    for side in (-1, 1):
        center = side * center_x
        wall_boxes.append(((center - HOLDER_X, center + HOLDER_X), (-HOLDER_Y, HOLDER_Y), (0, face_depth)))
        slots.append(((center - POCKET_X, center + POCKET_X), (-POCKET_Y, POCKET_Y), (-.2, face_depth - FLOOR_MM)))
    name = 'Inner bar magnet holder' if inside else 'Head bar magnet holder'
    part, _ = solid_boxes(name, group, wall_boxes, slots)

    def assemble(v):
        # Keep the attachment plane flat. Only the two shell-side lobes slope.
        weight = min(1, max(0, (v.z - WEB_HEIGHT) / 2.0))
        tilt = (abs(v.x) - center_x) * seat.sine / seat.cosine
        return Vec(v.x, direction * v.y, mount_z + base_shift + direction * v.z - weight * tilt)

    part = replace(part, vertices=[assemble(v) for v in part.vertices], mass_center=assemble(part.mass_center))
    magnets = []
    for side in (-1, 1):
        normal = Vec(side * seat.sine, 0, seat.cosine)
        tangent = Vec(seat.cosine, 0, -side * seat.sine)
        center_z = shell_face_z + base_shift - direction * (FLOOR_MM + BAR_SIZE[2] / (2 * seat.cosine))
        magnet = box(f'{name} magnet {side:+}', group, 'magnets', Vec(side * center_x, 0, center_z),
                     BAR_SIZE, BAR_MASS_G, (tangent, Z.cross(X), normal))
        for vertex in magnet.vertices:
            local_depth = direction * (vertex.z - mount_z - base_shift)
            floor_plane = face_depth - FLOOR_MM - direction * (abs(vertex.x) - center_x) * seat.sine / seat.cosine
            assert abs(vertex.x - side * center_x) <= POCKET_X and abs(vertex.y) <= POCKET_Y
            assert 0 < local_depth <= floor_plane + 1e-6
        magnets.append(magnet)
    return part, magnets


def spacing_plate(thickness, half_x, group):
    return solid_boxes('Bar magnet spacing plate', group,
                       [((-half_x, half_x), (-HOLDER_Y, HOLDER_Y), (0, thickness))],
                       screw_holes((-.2, thickness + .2)), 'spacer')[0]


def trial_assembly(spec, outer_shims=0, base_assembly=None):
    legacy, contacts, belt = make_assembly(spec) if base_assembly is None else base_assembly
    check_assembly(legacy, spec, contacts, belt)
    keep = [part for part in legacy if not part.name.startswith((
        'Head magnet cartridge', 'Inner magnet cartridge', 'Inner keyed magnet', 'Outer keyed magnet',
        'Inner magnet shim', 'Inner magnet bridge', 'Head lower deck'))]
    deck, _ = head_deck(spec, SCREW_Y)
    bridge = solid_boxes('Inner magnet bridge', 'Inner chassis', *inner_bridge_blanks(SCREW_Y))[0]
    outer, outer_magnets = holder(spec, False)
    inner, inner_magnets = holder(spec, True)
    inner_thickness = inner_shim_height(spec)
    outer_thickness = outer_shims * MAGNET_SHIM_MM
    outer_shift = Vec(0, 0, -outer_thickness)
    outer_parts = [translate_part(part, outer_shift) for part in (outer, *outer_magnets)]
    inner_parts = [inner, *inner_magnets]
    for thickness, carrier, height, group in (
        (inner_thickness, inner, INNER_BRIDGE_TOP, 'Inner chassis'),
        (outer_thickness, outer, spec.outside + HEAD_DECK_BOTTOM - outer_thickness, 'Outer head'),
    ):
        if thickness:
            plate = spacing_plate(thickness, carrier.bounds()[0][1], group)
            (inner_parts if group == 'Inner chassis' else outer_parts).append(translate_part(plate, Vec(0, 0, height)))
    return [*keep, deck, bridge, *outer_parts, *inner_parts], outer_parts, inner_parts


def inspect_trial(spec, outer_shims):
    parts, outer, inner = trial_assembly(spec, outer_shims)
    check_meshes(parts)
    head_geometry = check_head_mount(parts, spec, SCREW_Y)
    named = {part.name: part for part in parts}
    seat = HeadMagnetSeat(spec.outside, 5, 6)
    normal = Vec(seat.sine, 0, seat.cosine)
    shell_plane = seat.base_z - spec.outside * normal.z
    outer_shell_gap = (shell_plane - outer_shims * MAGNET_SHIM_MM) * normal.z
    inner_shell_gap = spec.inside - max(v.length() for part in inner for v in part.vertices)
    assert outer_shell_gap > .50 and inner_shell_gap >= .50, (spec.wall, outer_shell_gap, inner_shell_gap)
    caster_gap = min(box_distance(carrier, part) for carrier, part in product(outer, parts)
                     if part.name.startswith('Head roller '))
    assert caster_gap >= 1.2, caster_gap
    assert all(box_distance(inner[0], part) >= 1 for part in parts if part.name.startswith('Magnet bridge mast'))
    cell = named['Head cell envelope']
    head_top = named['Head lower deck'].bounds()[2][1]
    # 5.6 mm diameter, 1.65 mm tall screw head in a 1.2 mm recess.
    head_clearance = cell.bounds()[2][0] - (head_top + .45)
    assert head_clearance >= .3, head_clearance
    bridge_bolt_head = ((-2.8, 2.8), (-SCREW_Y - 2.8, SCREW_Y + 2.8),
                        (INNER_BRIDGE_TOP - 7, INNER_BRIDGE_TOP - 4))
    assert bounds_distance(bridge_bolt_head, named['PCB1 J106 connector body'].bounds()) > 1
    face_gap = (outer[2].mass_center - inner[2].mass_center).dot(normal) - BAR_SIZE[2]
    bar = Magnet(BAR_SIZE[0], BAR_SIZE[2], BAR_SIZE[1])
    force = head_force_n(bar, face_gap, normal.z)
    # Legacy geometry only. A large upward load can unload the drive wheels.
    assert force > 0, (spec.wall, face_gap, force)
    head_mass, _ = center_of_mass([part for part in parts if part.group == 'Outer head'])
    return parts, {
        'nominal_shell_diameter_mm': spec.diameter,
        'shell_wall_mm': spec.wall,
        'outer_shims': outer_shims,
        'outer_shell_clearance_mm': round(outer_shell_gap, 2),
        'caster_envelope_to_shell_mm': head_geometry['caster_envelope_to_shell_mm'],
        'outer_head_lowest_above_equator_mm': head_geometry['outer_head_lowest_above_equator_mm'],
        'outer_head_max_polar_angle_deg': head_geometry['outer_head_max_polar_angle_deg'],
        'outer_head_overall_height_mm': head_geometry['outer_head_overall_height_mm'],
        'inner_shell_clearance_mm': round(inner_shell_gap, 2),
        'nearest_caster_clearance_mm': round(caster_gap, 2),
        'head_screw_to_battery_mm': round(head_clearance, 2),
        'magnet_face_gap_mm': round(face_gap, 2),
        'ideal_axial_head_pull_n': round(force, 1),
        'modelled_head_mass_g': round(head_mass, 1),
    }


def export_trial(parts, directory):
    export_glb(parts, directory / '珠走玉盘-机械布局_v8试样.glb')
    named = {part.name: part for part in parts}
    for name, filename, flip in (
        ('Head bar magnet holder', '头部长磁座_v2.stl', False),
        ('Inner bar magnet holder', '壳内长磁座_v2.stl', True),
        ('Head lower deck', '头部底板_v2.stl', False),
        ('Inner magnet bridge', '磁座横梁_v2.stl', True),
    ):
        part = named[name]
        if flip:
            part = replace(part, vertices=[Vec(v.x, -v.y, -v.z) for v in part.vertices],
                           mass_center=Vec(part.mass_center.x, -part.mass_center.y, -part.mass_center.z))
        export_stl(part, directory / filename)
    for thickness, name, file_tag in (
        (.4, 'Head bar magnet holder', '0.4'), (1., 'Inner bar magnet holder', '1.0'),
    ):
        plate = spacing_plate(thickness, named[name].bounds()[0][1], named[name].group)
        export_stl(plate, directory / f'长磁座调距板_{file_tag}mm.stl')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--diameter-mm', type=float, choices=NOMINAL_SHELL_DIAMETERS_MM, default=Spec.diameter)
    parser.add_argument('--output', type=Path, help='Directory for the 3 mm wall reference files')
    parser.add_argument('--check-only', action='store_true')
    args = parser.parse_args()
    if not args.check_only and args.diameter_mm != Spec.diameter and (args.output is None or args.output.exists()):
        parser.error('Supply a new --output directory for the alternative shell diameter')
    summary = []
    for wall, shims in product((1.7, 2., 2.3, 2.7, 3., 3.3), (0, MAGNET_MAX_SHIMS)):
        spec = Spec(diameter=args.diameter_mm, wall=wall)
        parts, results = inspect_trial(spec, shims)
        if wall == 3. and shims == 0:
            reference = parts
        summary.append(results)
    if not args.check_only:
        directory = args.output or STRUCTURE
        directory.mkdir(parents=True, exist_ok=True)
        export_trial(reference, directory)
        if args.output:
            joint = CasterJoint(spec.outside, spec.head_roller_pitch, 0)
            export_stl(caster_adapter(joint, 'Head caster lower wedge', face_down=True), directory / '滚珠斜座_v1.stl')
            export_stl(caster_adapter(joint, 'Head caster upper nut seat', washer=True), directory / '滚珠螺母座_v1.stl')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
