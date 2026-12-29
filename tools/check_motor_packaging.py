"""Compare transverse direct drive with the side-mounted NFP encoder motors."""

import argparse
from dataclasses import dataclass
from itertools import product
import json
from math import asin, cos, degrees, isfinite, pi, radians, sin, sqrt
from pathlib import Path

from build_ballast_tray import fit_ballast
from build_bar_magnet_mount import trial_assembly
from build_mechanical_model import (
    TRAY_NAME, X, PACK_MAXIMUM, Spec, Vec, battery_pack, box, box_distance, check_meshes,
    cylinder, export_glb, normal_at, shaft, tray_geometry,
)


PITCH_MM = 2.0
PINION_TEETH, WHEEL_TEETH, BELT_TEETH = 16, 20, 60
PINION_PITCH_RADIUS = PINION_TEETH * PITCH_MM / (2 * pi)
WHEEL_PITCH_RADIUS = WHEEL_TEETH * PITCH_MM / (2 * pi)
BELT_WIDTH_MM = 6.0
BELT_AXIAL_MM = 12.0
MOTOR_ANGLE_DEG = 26.0
MOTOR_FACE_FROM_BELT_MM = 7.0
MOTOR_BODY_DIAMETER_MM = 25.5
MOTOR_FACE_TO_REAR_MM = 61.0
MOTOR_WIRE_TAIL_MM = 10.0
BELT_ADJUST_MM = 0.65
PCB3_CENTER = Vec(32, 0, -8)
PCB3_WITH_HARNESS_MM = (16, 56, 50)


@dataclass(frozen=True)
class MotorEnvelope:
    body_mm: float = MOTOR_FACE_TO_REAR_MM
    tail_mm: float = MOTOR_WIRE_TAIL_MM
    diameter_mm: float = MOTOR_BODY_DIAMETER_MM


def belt_length(center):
    small, large = PINION_PITCH_RADIUS, WHEEL_PITCH_RADIUS
    delta = large - small
    return 2 * sqrt(center**2 - delta**2) + pi * (large + small) + 2 * delta * asin(delta / center)


def belt_center():
    pitch_length = BELT_TEETH * PITCH_MM
    low, high = WHEEL_PITCH_RADIUS + PINION_PITCH_RADIUS, pitch_length / 2
    for _ in range(40):
        center = (low + high) / 2
        if belt_length(center) < pitch_length:
            low = center
        else:
            high = center
    return (low + high) / 2


def wheel_datum(spec, side):
    normal = normal_at(spec.inside, spec.front_contact_x, side * spec.wheel_contact_y, False)
    forward = spec.wheel_tangent(normal)
    axle = forward.cross(normal).unit() * side
    hub = normal * (spec.inside - spec.wheel_radius + spec.tire_preload)
    return normal, forward, axle, hub


def side_drive(spec, side, center, body_mm, tail_mm, diameter_mm=MOTOR_BODY_DIAMETER_MM, *,
               pulley_fit=None, motor_angle_deg=MOTOR_ANGLE_DEG):
    label = 'Left' if side == 1 else 'Right'
    group = f'{label} drive'
    normal, forward, axle, hub = wheel_datum(spec, side)
    angle = radians(motor_angle_deg)
    along_belt = forward * sin(angle) - normal * cos(angle)
    nominal_wheel_center = hub + axle * BELT_AXIAL_MM
    nominal_pinion_center = nominal_wheel_center + along_belt * center
    face = nominal_pinion_center + axle * MOTOR_FACE_FROM_BELT_MM
    groove_from_face, motor_pulley, wheel_pulley = pulley_fit or (
        MOTOR_FACE_FROM_BELT_MM, (-4, 4, 15.0), (-4, 4, 17.6))
    shift = axle * (MOTOR_FACE_FROM_BELT_MM - groove_from_face)
    pinion_center = nominal_pinion_center + shift
    wheel_center = nominal_wheel_center + shift
    rear = face + axle * body_mm
    radius = diameter_mm / 2
    parts = [
        shaft(f'{label} NFP encoder motor envelope', group, 'metal', face, rear, radius, 110.0),
        shaft(f'{label} encoder lead bend allowance', group, 'spacer', rear, rear + axle * tail_mm, 9.0),
        shaft(f'{label} 4 mm gearbox shaft', group, 'metal', face, face - axle * 10.0, 2.0),
    ]
    for name, groove, (low, high, diameter) in (
            ('16T', pinion_center, motor_pulley), ('20T', wheel_center, wheel_pulley)):
        parts.append(cylinder(f'{label} {name} pulley flanges', group, 'pulley',
                              groove - axle * ((low + high) / 2), axle, diameter / 2, high - low,
                              bore=2.0 if pulley_fit is not None else 0.0))
    parts.extend((shaft(f'{label} new wheel axle', group, 'metal', hub - axle * 7, hub + axle * 29, 2.0),
                  cylinder(f'{label} bearing support allowance', group, 'drive', hub + axle * 22.6, axle,
                           9.0, 12.5, bore=2.1)))
    transverse = axle.cross(along_belt).unit()
    radius_delta = (WHEEL_PITCH_RADIUS - PINION_PITCH_RADIUS) / center
    for case in (-1, 1):
        outward = along_belt * radius_delta + transverse * (case * sqrt(1.0 - radius_delta**2))
        a = wheel_center + outward * WHEEL_PITCH_RADIUS
        b = pinion_center + outward * PINION_PITCH_RADIUS
        direction = (b - a).unit()
        parts.append(box(f'{label} 6 mm belt span {case:+}', group, 'rubber', (a + b) * 0.5,
                         ((b - a).length(), BELT_WIDTH_MM, 1.4), axes=(direction, axle, direction.cross(axle))))
    return parts


def enclosure_gap(parts, spec):
    return spec.inside - max(vertex.length() for part in parts for vertex in part.vertices)


def battery_tray_envelopes():
    sections, _ = tray_geometry()
    # Preserve the narrow front of the tray. A single overall box fills empty space beside it.
    return [box(f'Battery tray section {i}', 'Inner chassis', 'spacer',
                Vec(*((lo + hi) / 2 for lo, hi in section)), tuple(hi - lo for lo, hi in section))
            for i, section in enumerate(sections, 1)]


def direct_drive_symmetric_overlap(spec, body_mm):
    _, _, axle, hub = wheel_datum(spec, 1)
    face = hub - axle * 8
    crosses_midline = 0 < face.y / axle.y < body_mm
    sample = shaft('Direct drive check', 'Drive', 'metal', face, face - axle * body_mm, MOTOR_BODY_DIAMETER_MM / 2)
    return crosses_midline, enclosure_gap([sample], spec)


def without_legacy_drive(assembly):
    return [part for part in assembly if not part.group.endswith(' drive') or
            part.name.endswith((' crowned tread', ' wheel hub'))]


def side_belt_assembly(assembly, spec, body=MOTOR_FACE_TO_REAR_MM, tail=MOTOR_WIRE_TAIL_MM,
                       diameter=MOTOR_BODY_DIAMETER_MM, *, pulley_fit=None, motor_angle_deg=MOTOR_ANGLE_DEG):
    parts = without_legacy_drive(assembly)
    parts.append(box('PCB3 power board nominal space', 'Inner chassis', 'board', Vec(27, 0, -8), (1.6, 52, 40), 14))
    for side in (1, -1):
        parts.extend(side_drive(spec, side, belt_center(), body, tail, diameter, pulley_fit=pulley_fit,
                                motor_angle_deg=motor_angle_deg))
    return parts


def analyze(wall, body, tail):
    spec = Spec(wall=wall)
    baseline = fit_ballast(trial_assembly(spec)[0], 'center')
    keep = without_legacy_drive(baseline)
    # Match the PCB3 52 x 40 mm outline and reserve connector/lead access on the front of PCB1.
    pcb_reserve = box('PCB3 and harness clearance volume', 'Inner chassis', 'spacer', PCB3_CENTER, PCB3_WITH_HARNESS_MM)
    fixed = [part for part in keep if part.group == 'Inner chassis' and part.name != TRAY_NAME]
    largest_pack = battery_pack(PACK_MAXIMUM)
    obstacles = [*fixed, *battery_tray_envelopes(), largest_pack, pcb_reserve]
    center = belt_center()
    closest = {}
    for diameter, candidate_wall, offset in product((238.8, 240.0, 241.2), (2.0, 3.0, 3.3),
                                                    (-BELT_ADJUST_MM, 0.0, BELT_ADJUST_MM)):
        case = Spec(diameter=diameter, wall=candidate_wall)
        left = side_drive(case, 1, center + offset, body, tail)
        right = side_drive(case, -1, center + offset, body, tail)
        label = (diameter, candidate_wall, offset)
        distances = {
            'shell': (enclosure_gap(left + right, case), 'rigid transmission / shell'),
            'between_sides': min((box_distance(p, q), f'{p.name} / {q.name}') for p, q in product(left, right)),
            'fixed_parts': min((box_distance(p, q), f'{p.name} / {q.name}')
                               for p, q in product(left + right, obstacles)),
        }
        for key, (value, parts) in distances.items():
            if key not in closest or value < closest[key]['gap_mm']:
                closest[key] = {'gap_mm': value, 'parts': parts, 'diameter_wall_slot_mm': label}
    overlap, direct_gap = direct_drive_symmetric_overlap(spec, body)
    wrap = pi - 2 * asin((WHEEL_PITCH_RADIUS - PINION_PITCH_RADIUS) / center)
    parts = side_belt_assembly(baseline, spec, body, tail)
    check_meshes(parts)
    report = {
        'checked_cases': 27,
        'symmetric_direct_motors_both_cross_midline': overlap,
        'direct_motor_shell_gap_mm': round(direct_gap, 2),
        'belt_drive': {'motor_teeth': PINION_TEETH, 'wheel_teeth': WHEEL_TEETH, 'belt_teeth': BELT_TEETH,
                       'belt_pitch_length_mm': BELT_TEETH * PITCH_MM, 'ratio': WHEEL_TEETH / PINION_TEETH,
                       'pitch_center_mm': round(center, 3), 'motor_adjustment_mm': BELT_ADJUST_MM,
                       'pinion_wrap_deg': round(degrees(wrap), 2), 'pinion_teeth_engaged': round(PINION_TEETH * wrap / (2 * pi), 2)},
        'assumed_motor_face_to_rear_mm': body, 'assumed_motor_wire_tail_mm': tail,
        'minimum_clearances': closest,
    }
    return parts, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wall-mm', type=float, choices=(2.0, 3.0), default=3.0)
    parser.add_argument('--face-to-rear-mm', type=float, default=MOTOR_FACE_TO_REAR_MM)
    parser.add_argument('--wire-tail-mm', type=float, default=MOTOR_WIRE_TAIL_MM)
    parser.add_argument('--output', type=Path, help='Write the packaging study as a glTF 2.0 binary')
    args = parser.parse_args()
    if any(not isfinite(value) or value <= 0.0 for value in (args.face_to_rear_mm, args.wire_tail_mm)):
        parser.error('Motor and wire lengths must be finite and positive')
    parts, report = analyze(args.wall_mm, args.face_to_rear_mm, args.wire_tail_mm)
    print(json.dumps(report, indent=2))
    if min(item['gap_mm'] for item in report['minimum_clearances'].values()) <= 0:
        return 1
    if args.output:
        export_glb(parts, args.output)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
