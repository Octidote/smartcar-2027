"""Generate the editable millimetre-scale mechanical packaging model and verify clearance."""

from array import array
import argparse
from collections import Counter
from dataclasses import dataclass, replace
from itertools import product
import json
from math import asin, atan2, ceil, cos, degrees, hypot, isfinite, pi, radians, sin, sqrt, tan
from pathlib import Path
from struct import pack
import sys

from head_mount_geometry import (
    CASTER_ANGLES, CASTER_BALL_DIAMETER, CASTER_FLANGE, CASTER_MOUNT_HEIGHT, CASTER_PROTRUSION,
    CASTER_SCREW_PITCH, HEAD_CELL_SIZE, HEAD_STANDOFF_HEIGHT, INNER_BRIDGE_BOTTOM, INNER_BRIDGE_MAST_HOLE,
    INNER_BRIDGE_MAST_X, INNER_BRIDGE_MAST_Y, INNER_BRIDGE_TOP, INNER_MAGNET_REFERENCE_WALL, MAGNET_FACE_X,
    MAGNET_FLOOR_MM, MAGNET_MAX_SHIMS, MAGNET_MOUNT_X, MAGNET_SHIM_MM, TOP_WASHER_HEIGHT, CasterJoint,
    HeadMagnetSeat, InnerMagnetSeat, caster_joint_blanks, head_deck_blanks, inner_bridge_blanks,
    inner_magnet_blanks, magnet_seat_blanks, magnet_shim_blanks,
)


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = ROOT / 'hardware' / '结构' / '珠走玉盘-机械布局_v7.glb'
NOMINAL_SHELL_DIAMETERS_MM = (240.0, 250.0)
# Task IV.1, 2026-12-17. Tolerances are for inspection, not new supported shells.
SHELL_DIAMETER_LIMIT_MM = 290.0
ASSEMBLED_HEIGHT_LIMIT_MM = 370.0
BODY_INTERFACE = ROOT / 'hardware' / 'PCB' / '壳内主板-机械接口.json'
HEAD_INTERFACE = ROOT / 'hardware' / 'PCB' / '头部采样板-机械接口.json'
TRAY_NAME = 'Lower battery tray'
PCB_FRAME_NAME = 'Main electronics tray'
PACK_NAME = 'Tattu 3S 850 mAh reference volume'
TRAY_BOTTOM = -69.3
TRAY_FLOOR = -65.3
LINER_THICKNESS = 1.0
PACK_CENTER_X = -19.0
PACK_NOMINAL = (60.0, 30.0, 23.0)
PACK_MAXIMUM = (65.0, 32.0, 25.0)
TRAY_BRIDGE_MOUNT = (-31.0, 21.0)
TRAY_DRIVE_MOUNT = (15.0, 11.0)
TRAY_REAR_MOUNT = (-55.0, 0.0)
STRAP_X = (-42.0, -21.0)
STRAP_SLOT_LENGTH = 11.5
STRAP_SLOT_WIDTH = 2.7
STRAP_RECESS_DEPTH = 1.3
STRAP_Y = 21.2
TRAY_MOUNT_CLEARANCE = 3.5
BALLAST_Z_MM = -77.5
SHELL_DENSITY_G_PER_MM3 = 0.0012
PCB_CENTER = (-15.0, 0.0, -30.5)
PCB_THICKNESS = 1.6062
FRAME_BOTTOM = -34.5
FRAME_TOP = -32.1
PCB_BOTTOM = PCB_CENTER[2] - PCB_THICKNESS / 2
PCB_TOP = PCB_CENTER[2] + PCB_THICKNESS / 2
PCB_EDGE_Y = 19.5
CLIP_CRADLE_TOP = PCB_TOP + 0.4
CLIP_THICKNESS = 2.4
CLIP_WIDTH = 7.5
CLIP_MOUNT_X = 27.0
CLIP_MOUNT_Y = 22.4
CLIP_INNER_Y = 18.35
MAST_X = -19.0
MAST_Y = 20.3
CONNECTOR_ENVELOPES = {
    'C158012': (7.4, 5.75, 7.0), 'C144400': (27.4, 5.75, 7.0),
    'C144395': (12.4, 5.75, 7.0), 'C160390': (6.0, 4.25, 3.6),
}


@dataclass(frozen=True)
class Vec:
    x: float
    y: float
    z: float

    def __iter__(self):
        return iter((self.x, self.y, self.z))

    def __add__(self, other):
        return Vec(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other):
        return self + other * -1

    def __mul__(self, scale):
        return Vec(self.x * scale, self.y * scale, self.z * scale)

    def dot(self, other):
        return self.x * other.x + self.y * other.y + self.z * other.z

    def cross(self, other):
        return Vec(self.y * other.z - self.z * other.y,
                   self.z * other.x - self.x * other.z,
                   self.x * other.y - self.y * other.x)

    def length(self):
        return sqrt(self.dot(self))

    def unit(self):
        return self * (1 / self.length())


X = Vec(1, 0, 0)
Z = Vec(0, 0, 1)
ORIGIN = Vec(0, 0, 0)


@dataclass(frozen=True)
class Spec:
    diameter: float = 240.0
    wall: float = 3.0
    wheel_radius: float = 22.5
    wheel_half_width: float = 6.0
    wheel_shoulder: float = 0.65
    tire_preload: float = 0.35
    front_contact_x: float = 20.0
    wheel_contact_y: float = 36.0
    rear_contact_x: float = -52.0
    adjust_mm: float = 3.0
    slot_length: float = 10.0
    slot_width: float = 3.4
    head_roller_pitch: float = 26.0
    magnet_radius: float = 5.0
    magnet_thickness: float = 3.0

    def wheel_tangent(self, normal):
        return (X - normal * X.dot(normal)).unit()

    @property
    def outside(self):
        return self.diameter / 2

    @property
    def inside(self):
        return self.outside - self.wall

    @property
    def shell_mass_g(self):
        return 4 * pi / 3 * (self.outside ** 3 - self.inside ** 3) * SHELL_DENSITY_G_PER_MM3


PALETTE = {
    'clear': (0.42, 0.72, 0.82, 0.18), 'cutaway': (0.72, 0.83, 0.89, 1.0),
    'rubber': (0.046, 0.065, 0.082, 1.0), 'drive': (0.03, 0.39, 0.55, 1.0),
    'metal': (0.45, 0.55, 0.59, 1.0), 'shell_parts': (0.76, 0.83, 0.84, 1.0),
    'pulley': (0.92, 0.57, 0.17, 1.0), 'battery': (0.96, 0.67, 0.22, 1.0),
    'board': (0.045, 0.37, 0.24, 1.0), 'chip': (0.10, 0.17, 0.21, 1.0),
    'magnets': (0.63, 0.22, 0.20, 1.0), 'spacer': (0.27, 0.33, 0.37, 1.0),
    'optic': (0.065, 0.08, 0.11, 1.0), 'lens': (0.30, 0.20, 0.38, 1.0),
    'control': (0.01, 0.63, 0.68, 1.0), 'feedback': (0.51, 0.29, 0.8, 1.0),
}


@dataclass
class Part:
    name: str
    group: str
    material: str
    vertices: list
    faces: list
    mass_g: float
    mass_center: Vec

    def bounds(self):
        coords = tuple(zip(*self.vertices_as_tuples()))
        return tuple((min(axis), max(axis)) for axis in coords)

    def vertices_as_tuples(self):
        return [tuple(v) for v in self.vertices]


def normal_at(radius, x, y, top):
    z = sqrt(radius * radius - x * x - y * y)
    return Vec(x, y, z if top else -z) * (1 / radius)


def basis(axis):
    z = axis.unit()
    cross_seed = X if abs(z.x) < 0.8 else Z
    y = z.cross(cross_seed).unit()
    return y.cross(z), y, z


def local_vertex(origin, axes, x, y, z):
    return origin + axes[0] * x + axes[1] * y + axes[2] * z


def box(name, group, material, origin, size, mass=0.0, axes=(X, Vec(0, 1, 0), Z)):
    v = [local_vertex(origin, axes, x, y, z)
         for z in (-size[2] / 2, size[2] / 2)
         for x, y in ((-size[0] / 2, -size[1] / 2), (size[0] / 2, -size[1] / 2),
                      (size[0] / 2, size[1] / 2), (-size[0] / 2, size[1] / 2))]
    faces = [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4),
             (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    return Part(name, group, material, v, faces, mass, origin)


def slotted_carrier(name, group, origin, axes, s):
    slot_centers = (-7.0, 7.0)
    xs = [-11.5, *(center + side * s.slot_width / 2
                   for center in slot_centers for side in (-1, 1)), 11.5]
    ys = [-13.5, -s.slot_length / 2, s.slot_length / 2, 13.5]
    depth = 3.5
    vertices, faces, ids = [], [], {}

    def face(points):
        indices = []
        for point in points:
            if point not in ids:
                ids[point] = len(vertices)
                vertices.append(local_vertex(origin, axes, *point))
            indices.append(ids[point])
        faces.append(tuple(indices))

    cells = {(i, j) for i, j in product(range(len(xs) - 1), range(len(ys) - 1))
             if (i, j) not in {(1, 1), (3, 1)}}
    for i, j in sorted(cells):
        corners = [(xs[i], ys[j]), (xs[i + 1], ys[j]),
                   (xs[i + 1], ys[j + 1]), (xs[i], ys[j + 1])]
        top = [(*point, depth) for point in corners]
        bottom = [(*point, -depth) for point in corners]
        face(top)
        face(reversed(bottom))
        for k, neighbor in enumerate(((i, j - 1), (i + 1, j), (i, j + 1), (i - 1, j))):
            if neighbor not in cells:
                next_k = (k + 1) % 4
                face((bottom[k], bottom[next_k], top[next_k], top[k]))
    return Part(name, group, 'drive', vertices, faces, 10, origin)


def battery_pack(size, name=PACK_NAME, mass=80):
    center = Vec(PACK_CENTER_X, 0, TRAY_FLOOR + LINER_THICKNESS + size[2] / 2)
    return box(name, 'Inner chassis', 'battery', center, size, mass)


def tray_geometry():
    # Bounds are in the vehicle's assembly datum, in millimetres.
    bottom, floor = TRAY_BOTTOM, TRAY_FLOOR
    positive = [
        ((-58.5, 19), (-15.35, 15.35), (bottom, floor)),
        ((-50, -9.6), (-24.9, 24.9), (bottom, floor)),
        ((13.85, 17.25), (-8, 8), (floor, floor + 5.5)),
    ]
    for span, lateral in [((-55.0, -52.05), (8.8, 14.6)), ((-48, -10.3), (16.45, 18.85))]:
        lo, hi = lateral
        positive.append((span, (lo, hi), (floor, floor + 5.0)))
        positive.append((span, (-hi, -lo), (floor, floor + 5.0)))

    through = (bottom - 1, floor + 1)
    cuts = []
    for x in STRAP_X:
        slot_x = (x - STRAP_SLOT_LENGTH / 2, x + STRAP_SLOT_LENGTH / 2)
        for y in (-STRAP_Y, STRAP_Y):
            slot_y = (y - STRAP_SLOT_WIDTH / 2, y + STRAP_SLOT_WIDTH / 2)
            cuts.append((slot_x, slot_y, through))
        cuts.append((slot_x, (-STRAP_Y, STRAP_Y), (bottom - 1, bottom + STRAP_RECESS_DEPTH)))
    mount_centers = [(x, side * y) for (x, y), side in
                     product((TRAY_BRIDGE_MOUNT, TRAY_DRIVE_MOUNT), (-1, 1))]
    for x, y in [*mount_centers, TRAY_REAR_MOUNT]:
        half = TRAY_MOUNT_CLEARANCE / 2
        cuts.append(((x - half, x + half), (y - half, y + half), through))
    return positive, cuts


def battery_tray():
    return solid_boxes(TRAY_NAME, 'Inner chassis', *tray_geometry())


def solid_boxes(name, group, positive, cuts, material='drive'):
    """Create one manifold solid from the union of boxes minus box-shaped openings."""
    edges = [sorted({round(value, 6) for shape in positive + cuts for value in shape[axis]}) for axis in range(3)]
    features = [range(len(axis) - 1) for axis in edges]

    def inside(point, shapes):
        return any(all(lo < q < hi for q, (lo, hi) in zip(point, shape)) for shape in shapes)

    cells = set()
    for i, j, k in product(*features):
        mid = [(edges[a][t] + edges[a][t + 1]) / 2 for a, t in enumerate((i, j, k))]
        if inside(mid, positive) and not inside(mid, cuts):
            cells.add((i, j, k))

    corners = ((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0),
               (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))
    adjacent = (((0, 0, -1), (3, 2, 1, 0)), ((0, 0, 1), (4, 5, 6, 7)),
                ((0, -1, 0), (0, 1, 5, 4)), ((1, 0, 0), (1, 2, 6, 5)),
                ((0, 1, 0), (2, 3, 7, 6)), ((-1, 0, 0), (3, 0, 4, 7)))
    vertices, faces, indices, bounds = [], [], {}, []
    volume = 0.0
    for i, j, k in sorted(cells):
        cell_bounds = tuple((edges[a][t], edges[a][t + 1]) for a, t in enumerate((i, j, k)))
        bounds.append(cell_bounds)
        (x0, x1), (y0, y1), (z0, z1) = cell_bounds
        volume += (x1 - x0) * (y1 - y0) * (z1 - z0)
        for (di, dj, dk), face in adjacent:
            if (i + di, j + dj, k + dk) in cells:
                continue
            face_indices = []
            for index in face:
                dx, dy, dz = corners[index]
                point = (i + dx, j + dy, k + dz)
                if point not in indices:
                    indices[point] = len(vertices)
                    vertices.append(Vec(*(edges[a][t] for a, t in enumerate(point))))
                face_indices.append(indices[point])
            faces.append(tuple(face_indices))
    connected = {next(iter(cells))}
    frontier = list(connected)
    while frontier:
        i, j, k = frontier.pop()
        for (di, dj, dk), _ in adjacent:
            neighbor = (i + di, j + dj, k + dk)
            if neighbor in cells and neighbor not in connected:
                connected.add(neighbor)
                frontier.append(neighbor)
    assert connected == cells, f'{name} must be a single solid.'
    mass_center = ORIGIN
    for (x0, x1), (y0, y1), (z0, z1) in bounds:
        cell_volume = (x1 - x0) * (y1 - y0) * (z1 - z0)
        mass_center += Vec((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * (cell_volume / volume)
    return Part(name, group, material, vertices, faces, volume * 0.00128, mass_center), bounds


def symmetric_span(lo, hi, sign):
    return (lo, hi) if sign > 0 else (-hi, -lo)


def pcb_frame():
    # Internal span stays open below the connector tails and provides hand access to the board.
    base = (FRAME_BOTTOM, FRAME_TOP)
    positive = [
        ((-34.5, 37.0), (17.9, 25.7), base),
        ((-34.5, 37.0), (-25.7, -17.9), base),
        ((-34.5, -31.4), (-25.7, 25.7), base),
        ((31.4, 37.0), (-25.7, 25.7), base),
        ((-34.5, -31.3), (-5.0, 5.0), (FRAME_TOP, PCB_TOP)),
        ((31.3, 37.0), (-5.0, 5.0), (FRAME_TOP, PCB_TOP)),
    ]
    cuts = []
    for side in (-1, 1):
        # Shared bosses for the braces from the battery tray and the detachable magnet masts.
        mast_y = MAST_Y * side
        positive.append(((MAST_X - 3.6, MAST_X + 3.6),
                         (mast_y - 3.6, mast_y + 3.6), base))
        # Leave two front attachment points for the later power-stage bracket.
        cuts.extend([
            square_slot(MAST_X, mast_y, 3.5, FRAME_BOTTOM, FRAME_TOP),
            square_slot(33.6, side * 10.0, 3.4, FRAME_BOTTOM, FRAME_TOP),
        ])
        for x in (-CLIP_MOUNT_X, CLIP_MOUNT_X):
            y = side * CLIP_MOUNT_Y
            positive.extend([
                ((x - 3.75, x + 3.75), symmetric_span(18.3, 20.2, side),
                 (FRAME_TOP, PCB_BOTTOM)),
                ((x - 5.1, x + 5.1), symmetric_span(19.9, 25.7, side),
                 (FRAME_TOP, CLIP_CRADLE_TOP)),
                ((x - 5.1, x - 4.0), symmetric_span(20.2, 25.7, side),
                 (CLIP_CRADLE_TOP, CLIP_CRADLE_TOP + 1.6)),
                ((x + 4.0, x + 5.1), symmetric_span(20.2, 25.7, side),
                 (CLIP_CRADLE_TOP, CLIP_CRADLE_TOP + 1.6)),
            ])
            cuts.append(square_slot(x, y, 3.4, FRAME_BOTTOM, CLIP_CRADLE_TOP))
    part, cells = solid_boxes(PCB_FRAME_NAME, 'Inner chassis', positive, cuts)
    offset = Vec(PCB_CENTER[0], PCB_CENTER[1], 0)
    return translate_part(part, offset), cells


def square_slot(x, y, width, floor, ceiling):
    half = width / 2
    return (x - half, x + half), (y - half, y + half), (floor - 0.1, ceiling + 0.1)


def pcb_retainer():
    upper = CLIP_CRADLE_TOP + CLIP_THICKNESS
    positive = [((-CLIP_WIDTH / 2, CLIP_WIDTH / 2), (CLIP_INNER_Y, 26.2),
                 (CLIP_CRADLE_TOP, upper))]
    cuts = [square_slot(0, CLIP_MOUNT_Y, 3.4, CLIP_CRADLE_TOP, upper)]
    part, _ = solid_boxes('Main PCB retainer', 'Inner chassis', positive, cuts, 'shell_parts')
    return part


def translate_part(part, offset):
    return Part(part.name, part.group, part.material, [vertex + offset for vertex in part.vertices],
                part.faces, part.mass_g, part.mass_center + offset)


def body_interface():
    spec = json.loads(BODY_INTERFACE.read_text(encoding='utf-8-sig'))
    assert spec['pcbId'] == 'df6d071872b34b46'
    assert len(spec['outline']) >= 8 and len(spec['outline']) % 2 == 0
    return spec


def main_pcb():
    values = body_interface()['outline']
    return pcb_prism('Main PCB1 actual outline', 'Inner chassis', list(zip(values[::2], values[1::2])),
                     Vec(*PCB_CENTER), PCB_BOTTOM, PCB_TOP, 15)


def pcb_prism(name, group, outline, center, bottom, top, mass):
    """Build a board mesh in XY with the supplied world-space Z limits."""
    if outline[0] == outline[-1]:
        outline = outline[:-1]
    twice_area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(outline, outline[1:] + outline[:1]))
    if twice_area < 0:
        outline = outline[::-1]

    def cross(a, b, c):
        ax, ay = outline[a]
        bx, by = outline[b]
        cx, cy = outline[c]
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)

    pending = list(range(len(outline)))
    triangles = []
    while len(pending) > 3:
        for index, b in enumerate(pending):
            a, c = pending[index - 1], pending[(index + 1) % len(pending)]
            if cross(a, b, c) <= 1e-8:
                continue
            if any(min(cross(a, b, p), cross(b, c, p), cross(c, a, p)) >= -1e-8
                   for p in pending if p not in (a, b, c)):
                continue
            triangles.append((a, b, c))
            pending.remove(b)
            break
        else:
            raise ValueError('PCB outline cannot be triangulated.')
    triangles.append(tuple(pending))
    vertices = [Vec(x + center.x, y + center.y, z) for z in (bottom, top) for x, y in outline]
    n = len(outline)
    faces = [tuple(reversed(tri)) for tri in triangles]
    faces += [tuple(i + n for i in tri) for tri in triangles]
    for a in range(n):
        b = (a + 1) % n
        faces.append((a, b, b + n, a + n))
    return Part(name, group, 'board', vertices, faces, mass, center)


def assembly_retainers():
    base = pcb_retainer()
    for x, side in product((-CLIP_MOUNT_X, CLIP_MOUNT_X), (-1, 1)):
        offset_x = x + PCB_CENTER[0]
        name = f'{base.name} {x:+g}/{side:+d}'
        if side > 0:
            yield translate_part(replace(base, name=name), Vec(offset_x, 0, 0))
            continue
        vertices = [Vec(offset_x - v.x, -v.y, v.z) for v in base.vertices]
        center = Vec(offset_x - base.mass_center.x, -base.mass_center.y, base.mass_center.z)
        yield Part(name, base.group, base.material, vertices, base.faces, base.mass_g, center)


def body_connectors():
    for ref, (x, y, angle, supplier) in body_interface()['positions'].items():
        if ref.startswith('J'):
            size = CONNECTOR_ENVELOPES[supplier]
            a = radians(angle)
            axes = (Vec(cos(a), sin(a), 0), Vec(-sin(a), cos(a), 0), Z)
            center = Vec(x + PCB_CENTER[0], y, PCB_TOP + size[2] / 2)
            yield box(f'PCB1 {ref} connector body', 'Inner chassis', 'shell_parts', center, size, axes=axes)


def head_interface():
    interface = json.loads(HEAD_INTERFACE.read_text(encoding='utf-8-sig'))
    assert interface['pcbId'] == '2c80224f17b3390c'
    assert len(interface['mounts']) == 4 and len(interface['optics']) == 8
    return interface


def head_deck(s, bar_mount_y=None):
    positive, cutout, _ = head_deck_blanks(s.outside, s.head_roller_pitch, head_interface()['mounts'], bar_mount_y)
    part, occupied = solid_boxes('Head lower deck', 'Outer head', positive, cutout)
    return part, occupied


def caster_adapter(joint, ref, washer=False, face_down=False):
    blank, holes = caster_joint_blanks(washer)
    part, _ = solid_boxes(ref, 'Outer head', blank, holes, 'drive' if washer else 'shell_parts')
    vertices = [Vec(*joint.adapter_xyz(v.x, v.y, v.z, washer)) for v in part.vertices]
    center = Vec(*joint.adapter_xyz(*part.mass_center, washer=washer))
    axial = joint.axial_height(0, joint.bottom) - CASTER_MOUNT_HEIGHT
    if face_down:
        vertices = [Vec(v.x, -v.y, -v.z) for v in vertices]
        center = Vec(center.x, -center.y, -center.z)
    return replace(part, vertices=vertices, mass_center=center,
                   mass_g=part.mass_g * (TOP_WASHER_HEIGHT if washer else axial))


def head_magnet_holder(seat, side, face_down=False):
    blanks, cuts = magnet_seat_blanks(seat)
    part, _ = solid_boxes(f'Head magnet cartridge {side:+}', 'Outer head', blanks, cuts, 'drive')

    def place(v):
        x, y, z = seat.xyz(v.x, v.y, v.z, side)
        return Vec(x, -z, y) if face_down else Vec(x, y, z)

    return replace(part, vertices=[place(v) for v in part.vertices], mass_center=place(part.mass_center))


def magnet_shim(thickness=MAGNET_SHIM_MM, group='Outer head'):
    blank, cuts = magnet_shim_blanks(thickness)
    shim, _ = solid_boxes('Magnet adjustment shim', group, blank, cuts, 'spacer')
    return shim


def inner_magnet_holder(seat, side, shim=0.0, face_down=False):
    part, _ = solid_boxes(f'Inner magnet cartridge {side:+}', 'Inner chassis', *inner_magnet_blanks(seat))

    def place(v):
        x, y, z = seat.xyz(*v, side, shim)
        return Vec(x, z, -y) if face_down else Vec(x, y, z)

    return replace(part, vertices=[place(v) for v in part.vertices], mass_center=place(part.mass_center))


def inner_magnet_bridge(face_down=False):
    bridge, _ = solid_boxes('Inner magnet bridge', 'Inner chassis', *inner_bridge_blanks())
    if face_down:
        return replace(bridge, vertices=[Vec(v.x, -v.y, -v.z) for v in bridge.vertices],
                       mass_center=Vec(bridge.mass_center.x, -bridge.mass_center.y, -bridge.mass_center.z))
    return bridge


def inner_shim_height(spec):
    return max(0.0, INNER_MAGNET_REFERENCE_WALL - spec.wall)


def inner_mast_slope():
    rise = INNER_BRIDGE_BOTTOM - FRAME_TOP
    return ((INNER_BRIDGE_MAST_X - PCB_CENTER[0] - MAST_X) / rise,
            (INNER_BRIDGE_MAST_Y - MAST_Y) / rise)


def inner_mast_wedge():
    thickness, radius, bore = 2.0, 3.6, 2.05
    dx, dy = inner_mast_slope()
    mass = pi * (radius ** 2 - bore ** 2) * thickness * 0.00127
    wedge = cylinder('Magnet mast angle washer', 'Inner chassis', 'spacer',
                     Vec(0, 0, thickness / 2), Z, radius, thickness, mass, bore)
    vertices = [Vec(v.x, v.y, v.z * (1 - (dx * v.x + dy * v.y) / thickness)) for v in wedge.vertices]
    return replace(wedge, vertices=vertices)


def ray_edges(origin, velocity, edges):
    """Return forward distances where a ray crosses the supplied polygon edges."""
    ox, oy = origin
    u, v = velocity
    for (x0, y0), (x1, y1) in edges:
        a, b = x1 - x0, y1 - y0
        determinant = u * b - v * a
        if abs(determinant) < 1e-10:
            continue
        distance = ((x0 - ox) * b - (y0 - oy) * a) / determinant
        fraction = ((x0 - ox) * v - (y0 - oy) * u) / determinant
        if distance >= -1e-7 and -1e-7 <= fraction <= 1 + 1e-7:
            yield distance


def drilled_head_pcb(z, interface):
    """Join the drilled center to the outer contour read from PCB2."""
    contour = interface['outline']
    contour_edges = list(zip(contour, contour[1:] + contour[:1]))
    radius = min(hypot(x, y) for x, y in contour) - 1
    positions = interface['mounts']
    _, hx, hy, drill, _ = next(mount for mount in positions if mount[1] > 0 and mount[2] > 0)
    assert all(abs(x) == hx and abs(y) == hy and hole == drill for _, x, y, hole, _ in positions)
    angles = {round(atan2(y, x), 10) for x, y in contour if x >= 0 and y >= 0}
    boundary = [(0.0, 0.0)] + [(radius * cos(phi), radius * sin(phi)) for phi in sorted(angles)]
    directions = {round((i * 2 * pi / 48) % (2 * pi), 10) for i in range(48)}
    directions |= {round(atan2(y - hy, x - hx) % (2 * pi), 10) for x, y in boundary}
    boundary_pairs = list(zip(boundary, boundary[1:] + boundary[:1]))
    vertices, indices, faces, rim = [], {}, [], []
    for angle in sorted(directions):
        u, v = cos(angle), sin(angle)
        t = min(ray_edges((hx, hy), (u, v), boundary_pairs))
        rim.append(((hx + t * u, hy + t * v), (hx + drill / 2 * u, hy + drill / 2 * v)))

    outer_rim = []
    for (x, y), _ in rim:
        if hypot(x, y) < radius - .04:
            outer_rim.append(None)
            continue
        length = hypot(x, y)
        dx, dy = x / length, y / length
        distance = min(ray_edges((0, 0), (dx, dy), contour_edges))
        outer_rim.append((dx * distance, dy * distance))

    def vertex(x, y, height):
        key = (round(x, 6), round(y, 6), height)
        if key not in indices:
            indices[key] = len(vertices)
            vertices.append(Vec(*key))
        return indices[key]

    for sx, sy in product((-1, 1), repeat=2):
        points = [(vertex(sx * x, sy * y, z - PCB_THICKNESS / 2),
                   vertex(sx * x, sy * y, z + PCB_THICKNESS / 2),
                   vertex(sx * ix, sy * iy, z - PCB_THICKNESS / 2),
                   vertex(sx * ix, sy * iy, z + PCB_THICKNESS / 2))
                  for (x, y), (ix, iy) in rim]
        for i, (a, b, c, d) in enumerate(points):
            j = (i + 1) % len(points)
            e, f, g, h = points[j]
            strip = [(e, a, c, g), (b, f, h, d), (g, c, d, h)]
            x0, y0 = rim[i][0]
            x1, y1 = rim[j][0]
            is_join = abs(x0) + abs(x1) < 1e-7 or abs(y0) + abs(y1) < 1e-7
            if not is_join:
                (ux, uy), (vx, vy) = outer_rim[i], outer_rim[j]
                bottom_u = vertex(sx * ux, sy * uy, z - PCB_THICKNESS / 2)
                top_u = vertex(sx * ux, sy * uy, z + PCB_THICKNESS / 2)
                bottom_v = vertex(sx * vx, sy * vy, z - PCB_THICKNESS / 2)
                top_v = vertex(sx * vx, sy * vy, z + PCB_THICKNESS / 2)
                strip.extend(((a, e, bottom_v, bottom_u), (b, top_u, top_v, f),
                              (bottom_u, bottom_v, top_v, top_u)))
            faces.extend(strip if sx * sy > 0 else [tuple(reversed(face)) for face in strip])
    return Part('Head PCB2 actual drilling', 'Outer head', 'board', vertices, faces, 14, Vec(0, 0, z))


def head_casters(s):
    for index, angle in enumerate(CASTER_ANGLES, 1):
        joint = CasterJoint(s.outside, s.head_roller_pitch, angle)
        name = f'Head roller {index}'
        ball_radius = CASTER_BALL_DIAMETER / 2
        center = Vec(*joint.xyz(0, 0, ball_radius))
        normal = Vec(*joint.xyz(0, 0, 1)) - Vec(*joint.xyz(0, 0, 0))
        radial = Vec(*joint.xyz(1, 0, 0)) - Vec(*joint.xyz(0, 0, 0))
        tangent = normal.cross(radial)
        yield ball(name + ' plastic ball', 'Outer head', 'shell_parts', center, ball_radius, 0.65)
        flange_center = Vec(*joint.xyz(0, 0, CASTER_MOUNT_HEIGHT - CASTER_FLANGE[2] / 2))
        yield box(name + ' caster flange envelope', 'Outer head', 'spacer', flange_center, CASTER_FLANGE, 0.25,
                  (radial, tangent, normal))
        cup_end = CASTER_MOUNT_HEIGHT - CASTER_FLANGE[2]
        cup_mid = (CASTER_PROTRUSION + cup_end) / 2
        yield cylinder(name + ' caster cage envelope', 'Outer head', 'spacer',
                       Vec(*joint.xyz(0, 0, cup_mid)), normal, 5.9, cup_end - CASTER_PROTRUSION, 0,
                       CASTER_BALL_DIAMETER / 2 + 0.1)
        yield caster_adapter(joint, name + ' lower wedge')
        yield caster_adapter(joint, name + ' upper nut seat', washer=True)


def turn_profile(name, group, material, origin, axis, profile, mass=0.0,
                 steps=64, phi_start=0.0, phi_end=2 * pi, cut_pairs=(), radial_direction=None):
    if radial_direction is None:
        axes = basis(axis)
    else:
        axial = axis.unit()
        axes = (radial_direction, axial.cross(radial_direction), axial)
    full = abs(phi_end - phi_start - 2 * pi) < 1e-8
    count = steps if full else steps + 1
    vertices, rings, faces = [], [], []
    for radius, z in profile:
        # Keep one vertex at the pole so the mesh opens cleanly in CAD tooling.
        if radius < 1e-8:
            rings.append([len(vertices)] * count)
            vertices.append(local_vertex(origin, axes, 0, 0, z))
            continue
        start = len(vertices)
        for i in range(count):
            phi = phi_start + (phi_end - phi_start) * i / steps
            vertices.append(local_vertex(origin, axes, radius * cos(phi), radius * sin(phi), z))
        rings.append(list(range(start, start + count)))
    for i, ring in enumerate(rings):
        opposite = rings[(i + 1) % len(rings)]
        for j in range(steps):
            k = (j + 1) % count
            face = tuple(dict.fromkeys((ring[j], ring[k], opposite[k], opposite[j])))
            if len(face) > 2:
                faces.append(face)
    for ia, ib, ic, id_ in cut_pairs:
        left = tuple(dict.fromkeys(rings[i][0] for i in (ia, ib, ic, id_)))
        right = tuple(dict.fromkeys(rings[i][-1] for i in (id_, ic, ib, ia)))
        if len(left) > 2:
            faces.append(left)
        if len(right) > 2:
            faces.append(right)
    return Part(name, group, material, vertices, faces, mass, origin)


def cylinder(name, group, material, origin, axis, radius, length, mass=0.0, bore=0.0):
    half = length / 2
    return turn_profile(name, group, material, origin, axis,
                        [(bore, -half), (radius, -half), (radius, half), (bore, half)], mass, 40)


def shaft(name, group, material, start, end, radius, mass=0.0):
    delta = end - start
    return cylinder(name, group, material, (start + end) * 0.5, delta, radius, delta.length(), mass)


def pcb2_optical_spacer():
    # Fit the existing 5 mm standoff seat, with print clearance for the M2.5 screw.
    return cylinder('PCB2 optical spacer 4 mm', 'Outer head', 'shell_parts', Vec(0, 0, 2), Z, 2.5, 4, bore=1.4)


def ball(name, group, material, origin, radius, mass=0.0):
    steps = 20
    profile = [(radius * sin(pi - i * pi / steps), radius * cos(pi - i * pi / steps))
               for i in range(steps + 1)]
    return turn_profile(name, group, material, origin, Z, profile, mass, 40)


def shell_half(name, s, upper, cutaway=False):
    start = pi / 2 if upper else pi
    stop = 0.0 if upper else pi / 2
    n = 36
    angles = [start + (stop - start) * i / n for i in range(n + 1)]
    outer = [(s.outside * sin(t), s.outside * cos(t)) for t in angles]
    inner = [(s.inside * sin(t), s.inside * cos(t)) for t in reversed(angles)]
    k = n + 1
    border = [(i, i + 1, 2 * k - i - 2, 2 * k - i - 1) for i in range(n)]
    args = dict(steps=72, phi_start=0.32, phi_end=3.50, cut_pairs=border) if cutaway else dict(steps=120)
    return turn_profile(name, 'Shell cutaway' if cutaway else 'Shell complete',
                        'cutaway' if cutaway else 'clear', ORIGIN, Z, outer + inner, **args)


def belt_segments(parts, name, group, hub, pinion, axis, hub_radius, pinion_radius):
    delta = pinion - hub
    direction = delta.unit()
    transverse = axis.cross(direction).unit()
    q = (hub_radius - pinion_radius) / delta.length()
    for side in (-1, 1):
        normal = direction * q + transverse * (side * sqrt(1 - q * q))
        a, b = hub + normal * hub_radius, pinion + normal * pinion_radius
        parts.append(shaft(f'{name} belt span {side:+}', group, 'rubber', a, b, 1.0, 0.6))


def drive(parts, s, side):
    label = 'Left' if side == 1 else 'Right'
    group = f'{label} drive'
    n = normal_at(s.inside, s.front_contact_x, side * s.wheel_contact_y, False)
    forward = s.wheel_tangent(n)
    axle = forward.cross(n).unit() * side
    hub = n * (s.inside - s.wheel_radius + s.tire_preload)
    width = s.wheel_half_width
    tread = [(s.wheel_radius - s.wheel_shoulder * (i / 4) ** 2, width * i / 4)
             for i in range(-4, 5)]
    # Include the shell-normal tread vertex so mesh phase cannot change the preload check.
    parts.append(turn_profile(f'{label} crowned tread', group, 'rubber', hub, axle,
                              [(12.0, -width), *tread, (12.0, width)], 16, radial_direction=n))
    parts.append(cylinder(f'{label} wheel hub', group, 'drive', hub, axle, 12, 13, 8, 2.0))

    hub_pulley = hub + axle * 12
    motor_pulley = hub_pulley - n * 35 + forward * 22
    motor_center = motor_pulley - axle * 12
    parts.append(cylinder(f'{label} hub pulley envelope', group, 'pulley', hub_pulley, axle, 10.5, 4, 5))
    parts.append(cylinder(f'{label} motor pulley envelope', group, 'pulley', motor_pulley, axle, 4.5, 4, 2))
    parts.append(cylinder(f'{label} interchangeable motor envelope', group, 'metal',
                          motor_center, axle, 11, 18, 21))
    parts.append(shaft(f'{label} wheel axle', group, 'metal', hub - axle * 8, hub_pulley, 2, 1))
    parts.append(shaft(f'{label} motor shaft envelope', group, 'metal', motor_center, motor_pulley, 1.5, 1))
    belt_segments(parts, label, group, hub_pulley, motor_pulley, axle, 10.5, 4.5)

    adjust_mid = hub + axle * 8 - n * 14
    parts.append(slotted_carrier(f'{label} adjustable axle carrier', group, adjust_mid,
                                 (forward, forward.cross(axle), axle * -1), s))
    mount_x, mount_y = TRAY_DRIVE_MOUNT
    fixed_anchor = Vec(mount_x, side * mount_y, TRAY_BOTTOM)
    parts.append(shaft(f'{label} chassis support', group, 'spacer', fixed_anchor, adjust_mid - n * 4, 3, 4))
    parts.append(shaft(f'{label} motor mount envelope', group, 'drive',
                       adjust_mid - n * 4, motor_center + axle * 8, 3.2, 4))
    return n * s.inside, (hub_pulley - motor_pulley).length()


def rear_support(s):
    normal = normal_at(s.inside, s.rear_contact_x, 0, False)
    center = normal * (s.inside - 8)
    group = 'Inner chassis'
    parts = (
        ball('Rear support ball', group, 'metal', center, 8, 8),
        shaft('Rear support adjustment mount', group, 'drive',
              center - normal * 5, Vec(*TRAY_REAR_MOUNT, TRAY_BOTTOM), 5, 9),
    )
    return parts, normal * s.inside


def make_assembly(s):
    parts = []
    front_left, belt_distance = drive(parts, s, 1)
    front_right, _ = drive(parts, s, -1)
    lower = 'Inner chassis'
    tray, _ = battery_tray()
    parts.append(tray)
    parts.append(battery_pack(PACK_NOMINAL))
    liner_center = Vec(PACK_CENTER_X, 0, TRAY_FLOOR + LINER_THICKNESS / 2)
    parts.append(box('Battery insulating liner', lower, 'rubber', liner_center, (63, 30, LINER_THICKNESS), 1))
    parts.append(box('Battery lead bend allowance', lower, 'spacer', Vec(-59, 0, -54), (14, 15, 13)))
    frame, _ = pcb_frame()
    parts.extend((frame, main_pcb(), *assembly_retainers(), *body_connectors()))
    parts.append(box('RT1180 module provisional volume', lower, 'chip',
                     Vec(PCB_CENTER[0], 0.6, PCB_TOP + 7.4), (38, 20, 10), 12))
    bridge_x, bridge_y = TRAY_BRIDGE_MOUNT
    for side in (-1, 1):
        a = Vec(bridge_x, side * bridge_y, TRAY_FLOOR)
        b = Vec(PCB_CENTER[0] + MAST_X, side * MAST_Y, FRAME_BOTTOM)
        parts.append(shaft(f'Tray bridge {side:+}', lower, 'metal', a, b, 2.1, 4))
        parts.append(shaft(f'Magnet bridge mast {side:+}', lower, 'spacer',
                           Vec(b.x, b.y, FRAME_TOP),
                           Vec(INNER_BRIDGE_MAST_X, side * INNER_BRIDGE_MAST_Y, INNER_BRIDGE_BOTTOM), 2.7, 12))
        parts.append(box(f'Removable ballast envelope {side:+}', lower, 'metal',
                         Vec(-13, side * 8, BALLAST_Z_MM), (36, 9, 10)))

    rear_parts, rear_contact = rear_support(s)
    parts.extend(rear_parts)
    parts.append(inner_magnet_bridge())

    head = 'Outer head'
    datum = CasterJoint(s.outside, s.head_roller_pitch, 0)
    seat = HeadMagnetSeat(s.outside, s.magnet_radius, s.magnet_thickness)
    inner_seat = InnerMagnetSeat(s.outside, s.magnet_radius, s.magnet_thickness)
    shim_height = inner_shim_height(s)
    parts.extend(head_casters(s))
    for side in (-1, 1):
        n = Vec(side * seat.sine, 0, seat.cosine)
        half = s.magnet_thickness / 2
        inner_magnet = Vec(side * inner_seat.face_x, 0, inner_seat.face_z + shim_height - MAGNET_FLOOR_MM - half / seat.cosine)
        outer_magnet = Vec(MAGNET_FACE_X * side, 0, seat.base_z + MAGNET_FLOOR_MM + half / seat.cosine)
        parts.append(cylinder(f'Inner keyed magnet {side:+}', lower, 'magnets', inner_magnet,
                              n, s.magnet_radius, s.magnet_thickness, 2))
        parts.append(cylinder(f'Outer keyed magnet {side:+}', head, 'magnets', outer_magnet,
                              n, s.magnet_radius, s.magnet_thickness, 2))
        parts.append(inner_magnet_holder(inner_seat, side, shim_height))
        if shim_height:
            spacer = replace(magnet_shim(shim_height, lower), name=f'Inner magnet shim {side:+}')
            parts.append(translate_part(spacer, Vec(side * MAGNET_MOUNT_X, 0, INNER_BRIDGE_TOP)))
        parts.append(head_magnet_holder(seat, side))

    interface = head_interface()
    deck, _ = head_deck(s)
    parts.append(deck)
    pcb_z = datum.top + HEAD_STANDOFF_HEIGHT + PCB_THICKNESS / 2
    for ref, x, y, _, _ in interface['mounts']:
        parts.append(cylinder(f'Head PCB standoff {ref}', head, 'shell_parts',
                              Vec(x, y, datum.top + HEAD_STANDOFF_HEIGHT / 2),
                              Z, 2.5, HEAD_STANDOFF_HEIGHT, .7, 1.3))
    parts.append(drilled_head_pcb(pcb_z, interface))
    cell_z = datum.top + .8 + HEAD_CELL_SIZE[2] / 2
    parts.append(box('Head cell envelope', head, 'battery', Vec(-1, -1, cell_z), HEAD_CELL_SIZE, 16))
    parts.append(box('Head MCU and radio envelope', head, 'chip', Vec(-13, 0, pcb_z + 4.3), (27, 19, 7), 9))
    parts.append(box('Camera reserve envelope', head, 'chip', Vec(18, 0, pcb_z + 9.8), (24, 24, 18), 8))
    for ref, x, y, angle, window_height in interface['windows']:
        phi = radians(angle)
        radial = Vec(cos(phi), sin(phi), 0)
        tangent = Z.cross(radial)
        window = Vec(x, y, pcb_z + PCB_THICKNESS / 2 + window_height)
        axes = (radial, tangent, Z)
        parts.append(box(f'{ref} side-view photodiode', head, 'optic', window - radial, (2, 3, 1), .04, axes))
        parts.append(box(f'{ref} 850 nm window envelope', head, 'lens', window,
                         (.02, .9, .75), 0, axes))

    for upper in (True, False):
        half = 'Upper' if upper else 'Lower'
        parts.append(shell_half(half + ' removable PC hemisphere', s, upper))
        parts.append(shell_half(half + ' shell cutaway reference', s, upper, True))

    return parts, (front_left, front_right, rear_contact), belt_distance


def box_distance(a, b):
    return bounds_distance(a.bounds(), b.bounds())


def bounds_distance(a, b):
    gaps = [max(0, lo_a - hi_b, lo_b - hi_a)
            for (lo_a, hi_a), (lo_b, hi_b) in zip(a, b)]
    return sqrt(sum(gap * gap for gap in gaps))


def check_frame_interface():
    spec = body_interface()
    _, cells = pcb_frame()
    locators = [((x - CLIP_WIDTH / 2, x + CLIP_WIDTH / 2),
                 symmetric_span(18.3, PCB_EDGE_Y, side))
                for x, side in product((-CLIP_MOUNT_X, CLIP_MOUNT_X), (-1, 1))]
    fastener_noses = [((x - CLIP_WIDTH / 2, x + CLIP_WIDTH / 2),
                      symmetric_span(CLIP_INNER_Y, PCB_EDGE_Y, side))
                     for x, side in product((-CLIP_MOUNT_X, CLIP_MOUNT_X), (-1, 1))]

    def rectangle(x, y, dx, dy, angle=0):
        a = radians(angle)
        hx = (abs(cos(a)) * dx + abs(sin(a)) * dy) / 2
        hy = (abs(sin(a)) * dx + abs(cos(a)) * dy) / 2
        return ((x - hx, x + hx), (y - hy, y + hy))

    pads = [rectangle(x, y, dx, dy, angle)
            for _, _, x, y, dx, dy, angle, _ in spec['pads']]
    holes = [rectangle(x, y, diameter, diameter) for x, y, diameter in spec['vias']]
    contact_clearance = min(bounds_distance(foot, pad)
                            for foot, pad in product(locators, pads + holes))
    assert contact_clearance >= 0.5, contact_clearance
    # The keep-out includes a solder fillet extending 1.45 mm from each tail center.
    tails = [rectangle(x, y, 2.9, 2.9) for _, _, x, y, _, _, _, drilled in spec['pads'] if drilled]
    assert sum(ref.startswith('J') and drilled for ref, _, _, _, _, _, _, drilled in spec['pads']) == 22
    tail_clearance = min(bounds_distance(cell[:2], tail) for cell, tail in product(cells, tails))
    assert tail_clearance >= 0.9, tail_clearance
    connector_housings = [rectangle(x, y, CONNECTOR_ENVELOPES[code][0], 6.4, angle)
                          for ref, (x, y, angle, code) in spec['positions'].items()
                          if ref.startswith('J') and code != 'C160390']
    plug_clearance = min(bounds_distance(nose, housing)
                         for nose, housing in product(fastener_noses, connector_housings))
    assert plug_clearance >= 0.6, plug_clearance

    values = spec['outline']
    outline = list(zip(values[::2], values[1::2]))
    if outline[-1] != outline[0]:
        outline.append(outline[0])
    mast_radius = 3.0  # 2.7 mm body plus its tilt at the crossing and fit allowance.
    mast_clearance = float('inf')
    for z, side in product((PCB_BOTTOM, PCB_TOP), (-1, 1)):
        fraction = (z - FRAME_TOP) / (INNER_BRIDGE_BOTTOM - FRAME_TOP)
        x = MAST_X + ((INNER_BRIDGE_MAST_X - PCB_CENTER[0]) - MAST_X) * fraction
        y = side * (MAST_Y + (INNER_BRIDGE_MAST_Y - MAST_Y) * fraction)
        for (x0, y0), (x1, y1) in zip(outline, outline[1:]):
            vx, vy = x1 - x0, y1 - y0
            t = min(1, max(0, ((x - x0) * vx + (y - y0) * vy) / (vx * vx + vy * vy)))
            distance = sqrt((x - x0 - vx * t) ** 2 + (y - y0 - vy * t) ** 2)
            mast_clearance = min(mast_clearance, distance - mast_radius)
    assert mast_clearance >= 0.7, mast_clearance
    return {'pad_and_via_gap_mm': round(contact_clearance, 2), 'solder_tail_gap_mm': round(tail_clearance, 2),
            'retainer_to_connector_gap_mm': round(plug_clearance, 2),
            'magnet_mast_to_pcb_gap_mm': round(mast_clearance, 2)}


def check_head_optical_edge(interface, elevation):
    """Check only shadowing by the FR-4 across the specified lens-position envelope."""
    contour = interface['outline']
    edges = list(zip(contour, contour[1:] + contour[:1]))
    tangent = tan(radians(elevation))
    for ref, x, y, angle, height in interface['windows']:
        phi = radians(angle)
        radial, transverse = (cos(phi), sin(phi)), (-sin(phi), cos(phi))
        for offset, side, lift, heading in product((-.15, 0, .15), (-.28, 0, .28),
                                                   (-.15, 0, .15), (-22.5, -11.25, 0, 11.25, 22.5)):
            origin = (x + offset * radial[0] + side * transverse[0],
                      y + offset * radial[1] + side * transverse[1])
            yaw = radians(angle + heading)
            velocity = (cos(yaw), sin(yaw))
            enter = (height + lift) / tangent
            leave = (height + lift + PCB_THICKNESS) / tangent
            top = (origin[0] + enter * velocity[0], origin[1] + enter * velocity[1])
            top_radius = hypot(*top)
            top_limit = min(ray_edges((0, 0), (top[0] / top_radius, top[1] / top_radius), edges))
            assert top_radius > top_limit, ('FR-4 shadows the ray at the top surface', ref, elevation, heading)
            assert not any(enter <= distance <= leave for distance in ray_edges(origin, velocity, edges)), (
                'FR-4 edge shadows the ray', ref, elevation, heading)


def head_shell_optical_limit(interface, spec, lens_plane_z):
    """Find the steepest outward ray that avoids crossing the spherical shell."""
    limits = {}
    for ref, x, y, angle, height in interface['windows']:
        # Reuse the PCB optical edge check's placement envelope and sector samples.
        phi = radians(angle)
        radial, transverse = Vec(cos(phi), sin(phi), 0), Vec(-sin(phi), cos(phi), 0)
        limit = 90.0
        for offset, side, lift, heading in product((-.15, 0, .15), (-.28, 0, .28),
                                                   (-.15, 0, .15), (-22.5, -11.25, 0, 11.25, 22.5)):
            origin = Vec(x, y, lens_plane_z + height + lift) + radial * offset + transverse * side
            yaw = radians(angle + heading)
            outward = origin.x * cos(yaw) + origin.y * sin(yaw)
            # At tangency, the forward projection is minus the distance from the origin to the tangent point.
            tangent = sqrt(origin.dot(origin) - spec.outside ** 2)
            angle_limit = atan2(outward, origin.z) + asin(tangent / hypot(outward, origin.z))
            limit = min(limit, degrees(angle_limit))
        limits[ref] = round(limit, 2)
    return limits


def head_shell_distance_screen(interface, spec, pcb_top, emitter_height):
    """Screen horizontal range from the optical window along the sampled rays."""
    if not isfinite(emitter_height) or not 0 <= emitter_height < spec.outside:
        raise ValueError('Emitter height must be finite, nonnegative and below the sphere centre.')
    rows = []
    for rise in (0, 4):
        limits = head_shell_optical_limit(interface, spec, pcb_top + rise)
        # Enclose the lower tangent and higher window from the placement envelope.
        window_to_emitter = spec.outside + pcb_top + rise + max(window[4] for window in interface['windows']) + .15 - emitter_height
        low_angle = min(limits.values()) - .005  # Avoid rounding the angle bound upward.
        rows.append({'pcb_rise_mm': rise, 'minimum_tangent_angle_deg': round(low_angle, 3),
                     'screening_distance_from_window_mm': ceil(100 * window_to_emitter / tan(radians(low_angle))) / 100})
    return rows


def check_head_mount(parts, s, bar_mount_y=None):
    interface = head_interface()
    _, _, slots = head_deck_blanks(s.outside, s.head_roller_pitch, interface['mounts'])
    deck = next(part for part in parts if part.name == 'Head lower deck')
    pcb = next(part for part in parts if part.name == 'Head PCB2 actual drilling')
    cell = next(part for part in parts if part.name == 'Head cell envelope')
    assert len(slots) == 6
    assert abs(pcb.bounds()[2][0] - deck.bounds()[2][1] - HEAD_STANDOFF_HEIGHT) < 1e-7
    free_height = pcb.bounds()[2][0] - cell.bounds()[2][1]
    assert free_height >= 1.0, 'Battery or its strap is taller than the head standoffs.'
    caster_parts = [part for part in parts if part.name.startswith('Head roller ')]
    casing_gap = min(v.length() - s.outside for part in caster_parts if 'plastic ball' not in part.name
                     for v in part.vertices)
    assert casing_gap > 1.4, casing_gap
    _, occupied = head_deck(s, bar_mount_y)
    for angle in CASTER_ANGLES:
        joint = CasterJoint(s.outside, s.head_roller_pitch, angle)
        for washer, t, span in ((False, 1, (6.8, 10)), (True, 0, (3.6, 9.8))):
            for u, v in product((-span[0], span[0]), (-span[1], span[1])):
                x, y, z = joint.adapter_xyz(u, v, t, washer)
                assert any(x0 <= x <= x1 and y0 <= y <= y1 and z0 - 1e-6 <= z <= z1 + 1e-6
                           for (x0, x1), (y0, y1), (z0, z1) in occupied), (
                    'Caster adapter overhangs the deck', degrees(angle), x, y)
    lens = next(part for part in parts if part.name == 'D1 850 nm window envelope')
    elevations = (15, 30, 45, 47, 55)
    for elevation in elevations:
        check_head_optical_edge(interface, elevation)
    field_elevation = degrees(atan2(s.outside + lens.mass_center.z, 250))
    shell_limits = head_shell_optical_limit(interface, s, pcb.bounds()[2][1])
    head_vertices = [v for part in parts if part.group == 'Outer head' for v in part.vertices]
    lowest_z = min(v.z for v in head_vertices)
    # This design treats the head as a compact top-mounted assembly. Check every outer-head part.
    assert lowest_z > 0, ('Outer head extends below the shell equator', lowest_z)
    polar_extent = max(degrees(atan2(hypot(v.x, v.y), v.z)) for v in head_vertices)
    return {
        'caster_type': 'Pololu 950 interface',
        'caster_mount_tilt_deg': round(degrees(asin(s.head_roller_pitch / s.outside)), 2),
        'caster_envelope_to_shell_mm': round(casing_gap, 2),
        'm2_caster_holes': len(slots),
        'pcb_mount_holes': len(interface['mounts']),
        'vertical_space_over_head_cell_mm': round(free_height, 2),
        'deck_and_six_printed_adapters_solid_petg_g': round(
            deck.mass_g + sum(part.mass_g for part in caster_parts if part.name.endswith(('lower wedge', 'upper nut seat'))), 2),
        'pcb_optical_edge_tested_deg_down_from_horizontal': elevations,
        'pcb_optical_edge_tested_yaw_deg': [-22.5, -11.25, 0, 11.25, 22.5],
        'floor_elevation_at_250_mm_deg': round(field_elevation, 1),
        'shell_tangent_elevation_by_window_deg': shell_limits,
        'shell_ray_margin_at_250_mm_deg': round(min(shell_limits.values()) - field_elevation, 1),
        'outer_head_lowest_above_equator_mm': round(lowest_z, 2),
        'outer_head_max_polar_angle_deg': round(polar_extent, 2),
        'outer_head_overall_height_mm': round(s.outside + max(v.z for v in head_vertices), 2),
    }


def projected_support_margin(center, feet):
    # Orient each triangle edge toward its third point and test the projected load centroid.
    margins = []
    for i, p in enumerate(feet):
        q, r = feet[(i + 1) % 3], feet[(i + 2) % 3]
        edge = Vec(q.x - p.x, q.y - p.y, 0)
        normal = Z.cross(edge).unit()
        if normal.dot(r - p) < 0:
            normal = normal * -1
        margins.append(normal.dot(center - p))
    return min(margins)


def center_of_mass(parts):
    total = sum(part.mass_g for part in parts)
    moment = ORIGIN
    for part in parts:
        moment += part.mass_center * part.mass_g
    return total, moment * (1 / total)


def check_meshes(parts):
    for part in parts:
        edges = Counter((face[i - 1], vertex) for face in part.faces
                        for i, vertex in enumerate(face))
        assert all(count == 1 and edges[b, a] == 1 for (a, b), count in edges.items()), part.name
        volume = 0.0
        for face in part.faces:
            a = part.vertices[face[0]] - part.mass_center
            for i in range(1, len(face) - 1):
                b, c = (part.vertices[face[j]] - part.mass_center for j in (i, i + 1))
                assert (b - a).cross(c - a).length() > 1e-9, part.name
                volume += a.dot(b.cross(c)) / 6
        assert volume > 0, (part.name, volume)


def check_assembly(parts, s, contact_points, belt_distance):
    check_meshes(parts)
    named = {part.name: part for part in parts}
    physical = [part for part in parts if not part.group.startswith('Shell')]
    head = [part for part in physical if part.group == 'Outer head']
    internal = [part for part in physical if part.group != 'Outer head']
    rolling = {'Left crowned tread', 'Right crowned tread', 'Rear support ball'}
    inner_clearance = {part.name: s.inside - max(v.length() for v in part.vertices)
                       for part in internal if part.name not in rolling}
    assert min(inner_clearance.values()) >= 0.5, inner_clearance

    tread = [max(v.length() for v in named[side + ' crowned tread'].vertices) - s.inside
             for side in ('Left', 'Right')]
    assert all(abs(overlap - s.tire_preload) < 0.01 for overlap in tread), tread
    for part in head:
        assert min(vertex.length() for vertex in part.vertices) >= s.outside - 0.001, part.name
    for i in range(1, 4):
        roller = named[f'Head roller {i} plastic ball']
        assert abs(roller.mass_center.length() - CASTER_BALL_DIAMETER / 2 - s.outside) < .001
    seat = HeadMagnetSeat(s.outside, s.magnet_radius, s.magnet_thickness)
    inner_seat = InnerMagnetSeat(s.outside, s.magnet_radius, s.magnet_thickness)
    shim_height = inner_shim_height(s)
    # The lowest face is tangent to the shell; two shims lower it vertically from the deck.
    magnet_holder_gap = (seat.base_z - s.outside * seat.cosine - MAGNET_MAX_SHIMS * MAGNET_SHIM_MM) * seat.cosine
    assert magnet_holder_gap > 0.5, magnet_holder_gap
    for side in (-1, 1):
        magnet = named[f'Outer keyed magnet {side:+}']
        for vertex in magnet.vertices:
            u = side * vertex.x - MAGNET_FACE_X
            height = vertex.z - seat.base_z + u * seat.sine / seat.cosine
            assert abs(u) <= s.magnet_radius + .35 and abs(vertex.y) <= s.magnet_radius + .35
            assert MAGNET_FLOOR_MM - .001 <= height <= MAGNET_FLOOR_MM + seat.pocket_height
        inner_magnet = named[f'Inner keyed magnet {side:+}']
        for vertex in inner_magnet.vertices:
            u = side * vertex.x - inner_seat.face_x
            depth = inner_seat.face_z + shim_height - vertex.z - u * inner_seat.sine / inner_seat.cosine
            assert abs(u) <= s.magnet_radius + .35 and abs(vertex.y) <= s.magnet_radius + .35
            assert MAGNET_FLOOR_MM - .001 <= depth <= inner_seat.pocket_top
    cup_cast_gap = min(box_distance(named[f'Head magnet cartridge {side:+}'], caster)
                        for side in (-1, 1) for caster in head if caster.name.startswith('Head roller'))
    assert cup_cast_gap >= 1.2, cup_cast_gap  # Allow 1 mm around the walls for the tie strap.
    mast_slope = inner_mast_slope()
    mast_bolt_clearance = min(INNER_BRIDGE_MAST_HOLE / 2 - (INNER_BRIDGE_TOP - INNER_BRIDGE_BOTTOM) * abs(slope) -
                              1.5 * sqrt(1 + slope ** 2) for slope in mast_slope)
    assert mast_bolt_clearance > 0.1, mast_bolt_clearance

    pairs = [(f'{side} {moving}', PACK_NAME) for side, moving in
             product(('Left', 'Right'), ('crowned tread', 'interchangeable motor envelope'))]
    pair_gaps = {f'{a} vs {b}': box_distance(named[a], named[b]) for a, b in pairs}
    assert min(pair_gaps.values()) > 0.6, pair_gaps
    tray, occupied = battery_tray()
    largest_pack = battery_pack(PACK_MAXIMUM, mass=0)
    pack_bounds = largest_pack.bounds()
    tray_pack_gap = min(bounds_distance(pack_bounds, cell) for cell in occupied)
    assert tray_pack_gap > 0, 'The maximum pack touches the hard tray.'
    moving_bounds = [named[f'{side} crowned tread'].bounds() for side in ('Left', 'Right')]
    tray_tire_gap = min(bounds_distance(tire, cell) for tire, cell in product(moving_bounds, occupied))
    max_pack_tire_gap = min(bounds_distance(tire, pack_bounds) for tire in moving_bounds)
    tray_to_pcb_gap = box_distance(largest_pack, named[PCB_FRAME_NAME])
    assert tray_tire_gap >= 0.6 and max_pack_tire_gap >= 1.0, (tray_tire_gap, max_pack_tire_gap)
    assert tray_to_pcb_gap >= 4 and STRAP_SLOT_LENGTH > 10 and STRAP_RECESS_DEPTH >= 1.2
    lead = named['Battery lead bend allowance']
    assert not any(bounds_distance(lead.bounds(), cell) == 0 for cell in occupied)

    outer_height = s.outside + max(v.z for part in head for v in part.vertices)
    height_all_tilts_bound = s.outside + max(v.length() for part in head for v in part.vertices)
    assert s.diameter <= SHELL_DIAMETER_LIMIT_MM and height_all_tilts_bound <= ASSEMBLED_HEIGHT_LIMIT_MM

    internal_mass, internal_com = center_of_mass(internal)
    head_mass, head_com = center_of_mass(head)
    margin = projected_support_margin(internal_com, contact_points)
    assert margin > 3, (internal_com, margin)

    shell_mass = s.shell_mass_g
    # Until real weights are measured, this scenario is a comparison of packaging assumptions.
    z_moment = internal_mass * internal_com.z + head_mass * head_com.z
    com_z = z_moment / (internal_mass + head_mass + shell_mass)
    target = -7.0
    extra = max(0.0, (target * (internal_mass + head_mass + shell_mass) - z_moment) / (BALLAST_Z_MM - target))
    worst_alt_shell_move = max(abs((s.diameter + d) / 2 - wall - s.inside)
                             for d, wall in product((-1.2, 1.2), (1.7, 2.3, 2.7, 3.3)))
    assert worst_alt_shell_move <= s.adjust_mm, worst_alt_shell_move
    usable_slot_half_travel = (s.slot_length - 3.0) / 2
    assert s.adjust_mm <= usable_slot_half_travel and s.slot_width >= 3.0

    core_gap = min(box_distance(named['RT1180 module provisional volume'], part)
                   for part in internal if part.name.startswith('PCB1 '))
    assert core_gap >= 0.75, core_gap
    return {
        'checked_closed_meshes': len(parts),
        'nominal_shell_diameter_mm': s.diameter, 'wall_mm': s.wall,
        'orientation_independent_height_bound_mm': round(height_all_tilts_bound, 2),
        'standing_height_mm': round(outer_height, 2),
        'closest_rigid_inner_part': min(inner_clearance, key=inner_clearance.get),
        'closest_rigid_inner_gap_mm': round(min(inner_clearance.values()), 2),
        'tread_compliance_overlap_mm': [round(value, 3) for value in tread],
        'part_clearances_lower_bounds_mm': {name: round(gap, 2) for name, gap in pair_gaps.items()},
        'battery_tray': {
            'outside_mm': [round(hi - lo, 2) for lo, hi in tray.bounds()],
            'solid_petg_mass_g': round(tray.mass_g, 2),
            'pack_max_length_width_height_mm': PACK_MAXIMUM,
            'static_tire_gap_to_tray_mm': round(tray_tire_gap, 2),
            'static_tire_gap_to_largest_pack_mm': round(max_pack_tire_gap, 2),
            'vertical_space_over_largest_pack_mm': round(tray_to_pcb_gap, 2),
        },
        'pcb_frame': {
            **check_frame_interface(),
            'bare_frame_mass_g': round(named[PCB_FRAME_NAME].mass_g, 2),
            'mass_of_four_retainers_g': round(4 * pcb_retainer().mass_g, 2),
            'rt1180_placeholder_to_nearest_connector_mm': round(core_gap, 2),
        },
        'head_mount': check_head_mount(parts, s),
        'wheel_contact_track_mm': 2 * s.wheel_contact_y,
        'belt_pulley_center_distance_mm': round(belt_distance, 2),
        'nominal_magnet_face_gap_mm': round((named['Outer keyed magnet +1'].mass_center -
                                            named['Inner keyed magnet +1'].mass_center)
                                           .dot(Vec(seat.sine, 0, seat.cosine)) - s.magnet_thickness, 2),
        'inner_magnet_shim_mm': round(shim_height, 2),
        'inner_magnet_cartridge_minimum_shell_gap_mm': round(min(inner_clearance[f'Inner magnet cartridge {side:+}']
                                                                for side in (-1, 1)), 2),
        'inner_bridge_m3_over_angle_clearance_mm': round(mast_bolt_clearance, 2),
        'head_magnet_cartridge_minimum_shell_gap_with_two_shims_mm': round(magnet_holder_gap, 2),
        'head_magnet_cartridge_minimum_caster_gap_before_tie_mm': round(cup_cast_gap, 2),
        'radial_adjustment_allowance_mm': s.adjust_mm,
        'm3_slot_geometric_half_travel_mm': usable_slot_half_travel,
        'maximum_shift_for_shell_variants_mm': round(worst_alt_shell_move, 2),
        'minimum_static_chassis_support_margin_mm': round(margin, 2),
        'mass_estimates_g': {'solid_pc_shell': round(shell_mass, 1), 'head': round(head_mass, 1),
                             'inner_chassis_without_ballast': round(internal_mass, 1)},
        'estimated_whole_robot_cg_height_relative_to_center_mm': round(com_z, 2),
        'estimated_added_ballast_for_7mm_below_center_g': round(extra, 1),
        'shell_mass_comparison_g': {str(wall): round((4 * pi / 3) *
            (s.outside ** 3 - (s.outside - wall) ** 3) * 0.0012, 1) for wall in (2.0, 3.0)},
    }


def export_glb(parts, path):
    buffers, accessors, meshes, nodes = [], [], [], []
    payload = bytearray()

    def accessor(data, component_type, count, kind, minimum, maximum, target):
        while len(payload) % 4:
            payload.append(0)
        offset = len(payload)
        items = array('f' if component_type == 5126 else 'I', data)
        if sys.byteorder != 'little':
            items.byteswap()
        payload.extend(items.tobytes())
        buffers.append({'buffer': 0, 'byteOffset': offset, 'byteLength': len(payload) - offset, 'target': target})
        accessors.append({'bufferView': len(buffers) - 1, 'componentType': component_type,
                          'count': count, 'type': kind, 'min': minimum, 'max': maximum})
        return len(accessors) - 1

    materials = []
    material_ids = {}
    for material, rgba in PALETTE.items():
        material_ids[material] = len(materials)
        materials.append({'name': material, 'alphaMode': 'BLEND' if rgba[3] < 1 else 'OPAQUE',
                          'doubleSided': rgba[3] < 1,
                          'pbrMetallicRoughness': {'baseColorFactor': rgba,
                                                  'metallicFactor': 0.28 if material in ('metal', 'pulley') else 0.0,
                                                  'roughnessFactor': 0.36}})

    def gltf_axes(v):
        # Convert the model's +Z up and millimetres to glTF's +Y up and metres.
        return (v.x * 0.001, v.z * 0.001, -v.y * 0.001)

    groups = {}
    for part in parts:
        origin = part.mass_center
        points = [gltf_axes(v - origin) for v in part.vertices]
        mins, maxs = map(list, zip(*[(min(axis), max(axis)) for axis in zip(*points)]))
        index_data = [index for polygon in part.faces for j in range(1, len(polygon) - 1)
                      for index in (polygon[0], polygon[j], polygon[j + 1])]
        pos = accessor([value for point in points for value in point], 5126, len(points), 'VEC3', mins, maxs, 34962)
        indices = accessor(index_data, 5125, len(index_data), 'SCALAR', [min(index_data)], [max(index_data)], 34963)
        meshes.append({'name': part.name, 'primitives': [{'attributes': {'POSITION': pos},
                        'indices': indices, 'material': material_ids[part.material]}]})
        nodes.append({'name': part.name, 'translation': gltf_axes(origin), 'mesh': len(meshes) - 1,
                      'extras': {'mass_estimate_g': part.mass_g}})
        groups.setdefault(part.group, []).append(len(nodes) - 1)

    roots = {}
    for group, children in groups.items():
        roots[group] = len(nodes)
        nodes.append({'name': group, 'children': children})
    cutaway = [index for group, index in roots.items() if group != 'Shell complete']
    complete = [index for group, index in roots.items() if group != 'Shell cutaway']
    output = {'asset': {'version': '2.0', 'generator': 'Smartcar mechanical packaging model'},
              'scene': 0, 'scenes': [{'name': 'Cutaway assembly', 'nodes': cutaway},
                                     {'name': 'Complete assembly', 'nodes': complete}],
              'nodes': nodes, 'meshes': meshes, 'materials': materials,
              'accessors': accessors, 'buffers': [{'byteLength': len(payload)}], 'bufferViews': buffers}
    header = json.dumps(output, separators=(',', ':')).encode()
    header += b' ' * ((-len(header)) % 4)
    payload.extend(b'\0' * ((-len(payload)) % 4))
    path.write_bytes(pack('<4sII', b'glTF', 2, 28 + len(header) + len(payload)) +
                     pack('<I4s', len(header), b'JSON') + header +
                     pack('<I4s', len(payload), b'BIN\0') + payload)


def export_stl(part, path):
    check_meshes([part])
    lower_corner = Vec(*(lo for lo, _ in part.bounds()))
    facets = [(face[0], face[j], face[j + 1]) for face in part.faces for j in range(1, len(face) - 1)]
    with path.open('wb') as stream:
        header = f'Smartcar 2027 {part.name}, mm'.encode('ascii')
        stream.write(header.ljust(80, b' '))
        stream.write(pack('<I', len(facets)))
        for indices in facets:
            a, b, c = (part.vertices[i] - lower_corner for i in indices)
            normal = (b - a).cross(c - a).unit()
            stream.write(pack('<12fH', *normal, *a, *b, *c, 0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--diameter-mm', type=float, choices=NOMINAL_SHELL_DIAMETERS_MM, default=Spec.diameter)
    parser.add_argument('--wall-mm', type=float, default=Spec.wall)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--tray-stl', type=Path, help='Also export the printable tray in millimetres.')
    parser.add_argument('--pcb-frame-stl', type=Path, help='Export the main PCB frame in millimetres.')
    parser.add_argument('--pcb-retainer-stl', type=Path, help='Export one of the four identical PCB retainers.')
    parser.add_argument('--head-deck-stl', type=Path, help='Export the head deck with PCB and caster slots.')
    parser.add_argument('--head-caster-wedge-stl', type=Path, help='Export the lower caster wedge flat-side down.')
    parser.add_argument('--head-caster-seat-stl', type=Path, help='Export the upper caster nut seat flat-side down.')
    parser.add_argument('--pcb2-optical-spacer-stl', type=Path, help='Export one 4 mm ring for the PCB2 height comparison.')
    parser.add_argument('--emitter-height-mm', type=float, help='Screen original and raised head with this measured emitter height.')
    parser.add_argument('--head-magnet-holder-stl', type=Path, help='Export one outer magnet cartridge, entries up.')
    parser.add_argument('--head-magnet-shim-stl', type=Path, help='Export one 0.4 mm magnet mount shim.')
    parser.add_argument('--inner-magnet-holder-stl', type=Path, help='Export one shell-side cartridge, entries up.')
    parser.add_argument('--inner-magnet-bridge-stl', type=Path, help='Export the inner bridge deck-down.')
    parser.add_argument('--inner-magnet-shim-stl', type=Path, help='Export one 1.0 mm shim for the 2 mm shell.')
    parser.add_argument('--inner-mast-wedge-stl', type=Path, help='Export one angle washer for the bridge rods.')
    args = parser.parse_args()
    if not 1.7 <= args.wall_mm <= 3.3:
        parser.error('Supported packaging-study wall range is 1.7 to 3.3 mm.')
    if not args.check_only and args.diameter_mm != Spec.diameter and args.output is None:
        parser.error('Supply an explicit --output for the alternative shell diameter')
    spec = Spec(diameter=args.diameter_mm, wall=args.wall_mm)
    assembly, contacts, belt_distance = make_assembly(spec)
    result = check_assembly(assembly, spec, contacts, belt_distance)
    if args.emitter_height_mm is not None:
        pcb = next(part for part in assembly if part.name == 'Head PCB2 actual drilling')
        try:
            result['head_shell_distance_screen'] = head_shell_distance_screen(
                head_interface(), spec, pcb.bounds()[2][1], args.emitter_height_mm)
        except ValueError as error:
            parser.error(str(error))
    if not args.check_only:
        export_glb(assembly, args.output or DEFAULT_OUTPUT)
    if args.tray_stl:
        tray, _ = battery_tray()
        export_stl(tray, args.tray_stl)
    if args.pcb_frame_stl:
        frame, _ = pcb_frame()
        export_stl(frame, args.pcb_frame_stl)
    if args.pcb_retainer_stl:
        export_stl(pcb_retainer(), args.pcb_retainer_stl)
    if args.head_deck_stl:
        deck, _ = head_deck(spec)
        export_stl(deck, args.head_deck_stl)
    joint = CasterJoint(spec.outside, spec.head_roller_pitch, 0)
    if args.head_caster_wedge_stl:
        export_stl(caster_adapter(joint, 'Head caster lower wedge', face_down=True), args.head_caster_wedge_stl)
    if args.head_caster_seat_stl:
        export_stl(caster_adapter(joint, 'Head caster upper nut seat', washer=True), args.head_caster_seat_stl)
    if args.head_magnet_holder_stl:
        seat = HeadMagnetSeat(spec.outside, spec.magnet_radius, spec.magnet_thickness)
        export_stl(head_magnet_holder(seat, 1, face_down=True), args.head_magnet_holder_stl)
    if args.pcb2_optical_spacer_stl:
        export_stl(pcb2_optical_spacer(), args.pcb2_optical_spacer_stl)
    if args.head_magnet_shim_stl:
        export_stl(magnet_shim(), args.head_magnet_shim_stl)
    if args.inner_magnet_holder_stl:
        seat = InnerMagnetSeat(spec.outside, spec.magnet_radius, spec.magnet_thickness)
        export_stl(inner_magnet_holder(seat, 1, face_down=True), args.inner_magnet_holder_stl)
    if args.inner_magnet_bridge_stl:
        export_stl(inner_magnet_bridge(face_down=True), args.inner_magnet_bridge_stl)
    if args.inner_magnet_shim_stl:
        export_stl(magnet_shim(1.0, 'Inner chassis'), args.inner_magnet_shim_stl)
    if args.inner_mast_wedge_stl:
        export_stl(inner_mast_wedge(), args.inner_mast_wedge_stl)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
