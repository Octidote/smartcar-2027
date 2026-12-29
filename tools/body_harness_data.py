"""Route trial wire envelopes from the installed board and motor datums."""

from dataclasses import dataclass
import json
from math import acos, ceil, cos, pi, sin, tan

from build_mechanical_model import PCB_TOP, ROOT, Part, Vec, X, basis, box, pcb_prism
from check_motor_packaging import MOTOR_ANGLE_DEG, MotorEnvelope, belt_center, side_drive, wheel_datum


CONTROLLER_POWER_LEAD = 'PCB3 J402 control to core allowance'
CONTROLLER_ENCODER_LEAD = 'PCB4 J503 feedback to core allowance'
CONTROLLER_GUIDE_XY = (20.35, -.7)


@dataclass(frozen=True)
class Lead:
    name: str
    material: str
    radius: float
    bend: float
    points: tuple
    own_services: tuple = ()


def rounded_path(points, radius):
    points = [v if isinstance(v, Vec) else Vec(*v) for v in points]
    path, length = [points[0]], 0.0
    for a, b, c in zip(points, points[1:], points[2:]):
        incoming, outgoing = (b - a).unit(), (c - b).unit()
        angle = acos(max(-1., min(1., incoming.dot(outgoing))))
        if angle < 1e-7:
            continue
        offset = radius * tan(angle / 2)
        start, end = b - incoming * offset, b + outgoing * offset
        if (start - path[-1]).dot(incoming) <= 0 or offset >= (c - b).length():
            raise ValueError(f'Insufficient straight length around {b} for R{radius:g}')
        radial = (outgoing - incoming * incoming.dot(outgoing)).unit()
        center = start + radial * radius
        steps = ceil(angle / (pi / 24))
        length += (start - path[-1]).length() + radius * angle
        path.append(start)
        for index in range(1, steps):
            t = index * angle / steps
            path.append(center + (incoming * sin(t) - radial * cos(t)) * radius)
        path.append(end)
    return path + [points[-1]], length + (points[-1] - path[-1]).length()


def tube(lead, path, radius):
    vertices, faces = [], []
    sides = 20
    directions = [(q - p).unit() for p, q in zip(path, path[1:])]
    tangents = [directions[0], *(a + b for a, b in zip(directions, directions[1:])), directions[-1]]
    for p, tangent in zip(path, tangents, strict=True):
        normal = tangent.unit()
        if not vertices:
            u, _, _ = basis(normal)
        u = (u - normal * u.dot(normal)).unit()
        v = normal.cross(u)
        index = len(vertices)
        for k in range(sides):
            angle = k * 2 * pi / sides
            vertices.append(p + (u * cos(angle) + v * sin(angle)) * radius)
        if index:
            for k in range(sides):
                left, right = index + k, index + (k + 1) % sides
                faces.append((left - sides, right - sides, right, left))
    faces.extend((tuple(reversed(range(sides))), tuple(range(len(vertices) - sides, len(vertices)))))
    return Part(lead.name, 'Inner harness', lead.material, vertices, faces, 0.0, path[0])


def encoder_adapter_geometry(host_ph=False, marking_tabs=False):
    name = '编码器转接板-防误插机械接口.json' if host_ph else '编码器转接板-机械接口.json'
    path = ROOT / 'hardware' / 'PCB' / name
    data = json.loads(path.read_text(encoding='utf-8-sig'))
    size = data['size_mm']
    if size != [34, 29] or set(data['connectors']) != {'J501', 'J502', 'J503'}:
        raise ValueError('Encoder adapter layout changed. Review the housing before fitting it.')
    if host_ph and data.get('connector_pitch_mm') != {'J501': 2.5, 'J502': 2.5, 'J503': 2.0}:
        raise ValueError('Encoder adapter connector pitch no longer matches the keyed harness.')
    board_center = Vec(0, 0, -0.5)
    surface = board_center.z + 0.8
    group = 'Inner harness'
    parts = [box('Encoder adapter PCB', group, 'board', board_center, (*size, 1.6))]
    if marking_tabs:
        # PCB4 marking-trial Gerber, relative to the original 34 x 29 mm outline center.
        tab = [(-17, 11.9), (-19, 10.5), (-28.3, 10.5), (-29, 9.8),
               (-29, -0.8), (-28.3, -1.5), (-19, -1.5), (-17, -3.5)]
        parts.append(pcb_prism('PCB4 marking tab', group, tab, board_center, surface - 1.6, surface, 0.44))
    service, ports, solder = {}, {}, []
    for ref, (x, y, angle) in data['connectors'].items():
        if angle != 0:
            raise ValueError(f'Review encoder adapter connector angle: {ref}')
        name = f'Encoder adapter {ref}'
        is_host = ref == 'J503'
        if host_ph and is_host:
            width, depth, height, mated, pitch = 21.9, 4.5, 6, 8, 2
        else:
            width, depth, height, mated, pitch = (27.4 if is_host else 12.4), 5.75, 7, 9.8, 2.5
        parts.append(box(f'{name} body', group, 'chip', Vec(x, y, surface + height / 2), (width, depth, height)))
        service[f'{name} wiring and withdrawal'] = box(f'{name} wiring and withdrawal', group, 'spacer',
                                                      Vec(x,y,surface + 10), (width + .8, depth + .8, 20))
        ports[ref] = Vec(x, y, surface + mated)
        pins = 10 if is_host else 4
        solder.append(box(f'{name} rear solder allowance', group, 'spacer',
                          Vec(x, y, surface - 2.5), ((pins - 1) * pitch + 2.4, 2.4, 1.8)))
    return parts, service, ports, solder


def harness_geometry(spec, pcb1, pcb3, pcb3_front, encoder_ports=None, with_encoder_carrier=False,
                     motor=MotorEnvelope(), motor_angle_deg=MOTOR_ANGLE_DEG):
    def pcb1_port(ref):
        center = pcb1[f'PCB1 {ref} connector body'].mass_center
        return Vec(center.x, center.y, PCB_TOP + 9.8)

    def pcb3_port(ref, height):
        center = pcb3[f'PCB3 {ref} body'].mass_center
        return Vec(pcb3_front + height, center.y, center.z)

    def motor_port(side, dx):
        allowance = side_drive(spec, side, belt_center(), motor.body_mm, motor.tail_mm, motor.diameter_mm,
                               motor_angle_deg=motor_angle_deg)[1]
        _, _, axle, _ = wheel_datum(spec, side)
        return allowance.mass_center + axle * 2.5 + X * dx

    j1, j104 = (pcb1_port(ref) for ref in ('J1', 'J104'))
    j401, j403, j404, j405 = (pcb3_port(ref, height) for ref, height in (
        ('J401', 21), ('J403', 9.8), ('J404', 16.5), ('J405', 16.5)))
    splice = box('Insulated battery split allowance', 'Inner harness', 'chip', Vec(-62, 2, -40), (10, 20, 10))
    interlock = ((j104.x, j104.y, -7), (j104.x, -36, -7))
    if with_encoder_carrier:
        interlock = ((j104.x, j104.y, -13), (22, -12.3, -9.6), (21.4, -22, -7.8), (21.4, -36, -7.8))
    leads = [
        Lead('PCB3 J401 to battery split', 'battery', 3.0, 9., (
            j401, (70, 0, j401.z), (70, 0, 28), (-62, 0, 28), (-62, 0, -35)),
            ('PCB3 J401 wiring and withdrawal',)),
        Lead('PCB1 J1 to battery split', 'pulley', 1.9, 6., (
            j1, (j1.x, j1.y, 2), (-62, j1.y, 2), (-62, 8, -14), (-62, 8, -35)),
            ('PCB1 J1 wiring and withdrawal',)),
        Lead('PCB1 J104 to PCB3 J403', 'drive', 2.2, 6., (
            j104, *interlock, (52, -38, -7), (52, -30, j403.z),
            (52, j403.y, j403.z), j403), ('PCB1 J104 wiring and withdrawal', 'PCB3 J403 wiring and withdrawal')),
    ]
    motor_up = motor_port(1, 3.8)
    motor_down = motor_port(-1, 3.8)
    leads.extend((
        Lead('PCB3 J404 to left motor', 'magnets', 2.2, 8., (
            j404, (61, j404.y, j404.z), (61, j404.y, 41), (61, 58, 41), (48, 84, 11),
            (motor_up.x, 98, 2), motor_up), ('PCB3 J404 wiring and withdrawal', 'Left encoder lead bend allowance')),
        Lead('PCB3 J405 to right motor', 'magnets', 2.2, 8., (
            j405, (66, j405.y, j405.z), (66, j405.y, -40), (65, -61, -40), (57, -85, -22),
            (motor_down.x + 12, -96, motor_down.z), motor_down),
            ('PCB3 J405 wiring and withdrawal', 'Right encoder lead bend allowance')),
    ))
    for side, label in ((1, 'Left'), (-1, 'Right')):
        port = motor_port(side, -3.8)
        points = (port, (port.x - 8, side * 100, 2), (6, side * 78, 7))
        own = (f'{label} encoder lead bend allowance',)
        if encoder_ports:
            ref = 'J501' if side == 1 else 'J502'
            end = encoder_ports[ref]
            points += ((6, side * 34, 21), (end.x, side * 25, 23), (end.x, end.y, 23), end)
            own += (f'Encoder adapter {ref} wiring and withdrawal',)
            name = f'{label} encoder to {ref}'
        else:
            points += ((6, side * 27, 7), (2, side * 15, 7), (-9, side * 12, 7))
            name = f'{label} encoder to conversion envelope'
        leads.append(Lead(name, 'lens', 2.0, 7., points, own))
    return leads, splice


def controller_harness_geometry(pcb3, pcb3_front, encoder_ports):
    """Reserve the two controller-side bundles up to the edge of the provisional core volume."""
    center = pcb3['PCB3 J402 body'].mass_center
    j402 = Vec(pcb3_front + 9.8, center.y, center.z)
    j503 = encoder_ports['J503']
    x, y = CONTROLLER_GUIDE_XY
    return [
        Lead(CONTROLLER_POWER_LEAD, 'control', 2.1, 7., (
            j402, (50, 0, j402.z), (51, -16, -4), (51, -32, -4), (50, -32, 17),
            (x, -32, 17), (x, y, 17), (x, y, -11.8), (-3, y, -11.8)),
            ('PCB3 J402 wiring and withdrawal',)),
        Lead(CONTROLLER_ENCODER_LEAD, 'feedback', 2.9, 7., (
            j503, (0, 0, 18.8), (19.3, 7.1, 18.8), (19.3, 7.1, 8), (21.5, 7.1, -1),
            (21.5, 7.1, -11.4), (-3, 7.1, -11.4)),
            ('Encoder adapter J503 wiring and withdrawal',)),
    ]
