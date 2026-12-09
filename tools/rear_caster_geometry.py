"""Printable rear caster bracket for the existing battery tray, in millimetres."""

from dataclasses import replace
from math import pi

from build_mechanical_model import (
    TRAY_BOTTOM, TRAY_FLOOR, TRAY_REAR_MOUNT, Z, Vec, ball, box, cylinder, normal_at, solid_boxes, translate_part,
)
from head_mount_geometry import CASTER_BALL_DIAMETER, CASTER_FLANGE, CASTER_MOUNT_HEIGHT, CASTER_PROTRUSION, CASTER_SCREW_PITCH


NOMINAL_SHIM_MM = 1.0
SHIM_HEIGHTS_MM = (0.5, 1.0)
MAX_SHIM_STACK_MM = 1.5
SHIM_STACKS_MM = (0., *SHIM_HEIGHTS_MM, MAX_SHIM_STACK_MM)
TRAY_EDGE_X = -58.5
GROUP = 'Rear caster'
SECOND_MOUNT_Y_MM = 6.0
M3_LENGTH_MM = 12.0
M3_NUT_THICKNESS_MM = 1.8
M3_NUT_WIDTH_MM = 5.5
M3_NUT_SEAT_DEPTH_MM = 3.0
M2_LENGTH_MM = 8.0
M2_HEAD_MM = (4.0, 1.6)
M2_NUT_WIDTH_MM = 4.0
M2_NUT_THICKNESS_MM = 1.6
CASTER_PAD_THICKNESS_MM = 3.5
CASTER_EAR_RADIUS_MM = 2.8


def rear_caster_shim(thickness):
    return solid_boxes('Rear caster adjustment shim', GROUP,
                       [((TRAY_EDGE_X + .15, -50.1), (-4, 10.5), (0, thickness))],
                       [((-56.7, -53.3), (y - 1.7, y + 1.7), (-1, thickness + 1))
                        for y in (0, SECOND_MOUNT_Y_MM)], 'spacer')[0]


def rear_caster_bracket(spec):
    n = normal_at(spec.inside, spec.rear_contact_x, 0, False)
    tangential = Vec(-n.z, 0, n.x)
    flange = n * (spec.inside - CASTER_MOUNT_HEIGHT) + Vec(0, 0, NOMINAL_SHIM_MM)
    mount_x, mount_y = TRAY_REAR_MOUNT
    solids = [((-4.9, 4.9), (-4, 4), (-17, 0)),
              ((-6.2, 6.2), (-10, 10), (-20, -20 + CASTER_PAD_THICKNESS_MM)),
              ((-3.35, 4.9), (-4, 10.5), (-8, 0))]
    cuts = [((-1.7, 1.7), (-1.7, 1.7), (-11, .1)),
            ((-2.85, 2.85), (-4.2, 2.9), (-5.9, -M3_NUT_SEAT_DEPTH_MM)),
            ((-1.7, 1.7), (SECOND_MOUNT_Y_MM - 1.7, SECOND_MOUNT_Y_MM + 1.7), (-8.1, .1)),
            ((-2.85, 2.85), (SECOND_MOUNT_Y_MM - 2.9, 10.6), (-5.9, -M3_NUT_SEAT_DEPTH_MM))]
    for offset in (-CASTER_SCREW_PITCH / 2, CASTER_SCREW_PITCH / 2):
        cuts.append(((-1.2, 1.2), (offset - 1.2, offset + 1.2), (-20.1, -16.4)))
    bracket, _ = solid_boxes('Rear caster bracket', GROUP, solids, cuts)

    def place(v):
        top = Vec(mount_x + v.x, mount_y + v.y, TRAY_BOTTOM + v.z)
        bottom = flange + tangential * v.x + Vec(0, v.y, 0) - n * (v.z + 20)
        # Keep the nut and the caster flange regions rigid with a tapered transition between them.
        blend = min(1, max(0, (-8 - v.z) / 8))
        return top * (1 - blend) + bottom * blend

    return replace(bracket, vertices=[place(v) for v in bracket.vertices], mass_center=place(bracket.mass_center))


def rear_caster_parts(spec, shim_mm=NOMINAL_SHIM_MM):
    n = normal_at(spec.inside, spec.rear_contact_x, 0, False)
    u, v = Vec(-n.z, 0, n.x), Vec(0, 1, 0)
    contact = n * spec.inside + Vec(0, 0, NOMINAL_SHIM_MM - shim_mm)
    ball_radius = CASTER_BALL_DIAMETER / 2
    bracket = translate_part(rear_caster_bracket(spec), Vec(0, 0, -shim_mm))
    shim = [translate_part(rear_caster_shim(shim_mm), Vec(0, 0, TRAY_BOTTOM - shim_mm))] if shim_mm else []
    cup_end = CASTER_MOUNT_HEIGHT - CASTER_FLANGE[2]
    return [bracket, *shim, *rear_tray_fasteners(shim_mm), *rear_flange_fasteners(contact, n),
            ball('Rear caster contact ball', GROUP, 'shell_parts', contact - n * ball_radius,
                 ball_radius, 4 / 3 * pi * ball_radius ** 3 * .001),
            box('Rear caster flange envelope', GROUP, 'spacer',
                contact - n * (CASTER_MOUNT_HEIGHT - CASTER_FLANGE[2] / 2), CASTER_FLANGE, .25, (u, v, n * -1)),
            cylinder('Rear caster cup envelope', GROUP, 'spacer',
                     contact - n * ((cup_end + CASTER_PROTRUSION) / 2), n, 6.05, cup_end - CASTER_PROTRUSION,
                     bore=ball_radius + .10)]


def rear_tray_fasteners(shim_mm):
    mount_x, mount_y = TRAY_REAR_MOUNT
    nut_seat = TRAY_BOTTOM - shim_mm - M3_NUT_SEAT_DEPTH_MM
    for index, offset in enumerate((0, SECOND_MOUNT_Y_MM), 1):
        x, y = mount_x, mount_y + offset
        name = f'Rear caster M3 {index}'
        yield cylinder(name + ' head', GROUP, 'metal', Vec(x, y, TRAY_FLOOR + 1.5), Z, 2.8, 3, .35)
        yield cylinder(name + ' shaft', GROUP, 'metal', Vec(x, y, TRAY_FLOOR - M3_LENGTH_MM / 2),
                       Z, 1.5, M3_LENGTH_MM)
        yield box(name + ' nut', GROUP, 'metal', Vec(x, y, nut_seat - M3_NUT_THICKNESS_MM / 2),
                  (M3_NUT_WIDTH_MM, M3_NUT_WIDTH_MM, M3_NUT_THICKNESS_MM), .35)


def rear_flange_fasteners(contact, normal):
    y_axis = Vec(0, 1, 0)
    head_seat = CASTER_MOUNT_HEIGHT - CASTER_FLANGE[2]
    nut_seat = CASTER_MOUNT_HEIGHT + CASTER_PAD_THICKNESS_MM
    diameter, height = M2_HEAD_MM
    for index, offset in enumerate((-CASTER_SCREW_PITCH / 2, CASTER_SCREW_PITCH / 2), 1):
        datum = contact + y_axis * offset
        name = f'Rear caster M2 {index}'
        yield cylinder(name + ' head', GROUP, 'metal', datum - normal * (head_seat - height / 2),
                       normal, diameter / 2, height, .12)
        yield cylinder(name + ' shaft', GROUP, 'metal', datum - normal * (head_seat + M2_LENGTH_MM / 2),
                       normal, 1.0, M2_LENGTH_MM)
        yield box(name + ' nut', GROUP, 'metal', datum - normal * (nut_seat + M2_NUT_THICKNESS_MM / 2),
                  (4.7, M2_NUT_WIDTH_MM, M2_NUT_THICKNESS_MM), .12,
                  (y_axis.cross(normal), y_axis, normal))


def rear_caster_clearance(spec, parts):
    contact_ball = next(part for part in parts if part.name == 'Rear caster contact ball')
    gaps = {part.name: spec.inside - max(vertex.length() for vertex in part.vertices)
            for part in parts if part is not contact_ball}
    reach = contact_ball.mass_center.length() + CASTER_BALL_DIAMETER / 2 - spec.inside
    return gaps, reach


def rear_caster_fastener_fit(shim_mm):
    tray_stack = TRAY_FLOOR - TRAY_BOTTOM + shim_mm + M3_NUT_SEAT_DEPTH_MM + M3_NUT_THICKNESS_MM
    flange_stack = CASTER_FLANGE[2] + CASTER_PAD_THICKNESS_MM + M2_NUT_THICKNESS_MM
    return {
        'm3_exposed_thread_mm': M3_LENGTH_MM - tray_stack,
        'm2_exposed_thread_mm': M2_LENGTH_MM - flange_stack,
        'm2_head_to_flange_ear_edge_mm': CASTER_EAR_RADIUS_MM - M2_HEAD_MM[0] / 2,
    }
