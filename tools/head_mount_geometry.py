"""Mechanical interfaces for the removable head, in millimetres."""

from dataclasses import dataclass
from math import cos, pi, sin, sqrt


CASTER_BALL_DIAMETER = 9.525
CASTER_MOUNT_HEIGHT = 10.1
CASTER_SCREW_PITCH = 13.5
CASTER_FLANGE = (12.1, 19.1, 1.5)
CASTER_PROTRUSION = 1.5
CASTER_PLATE_THICKNESS = 2.8
HEAD_DECK_BOTTOM = 12.0
HEAD_STANDOFF_HEIGHT = 10.0
HEAD_CELL_SIZE = (36, 22, 8)
CASTER_ANGLES = (0, 2 * pi / 3, 4 * pi / 3)
CASTER_CLEARANCE = 2.6
TOP_WASHER_HEIGHT = 3.1
MAGNET_MOUNT_X = 14
MAGNET_FACE_X = 12.5
MAGNET_FLOOR_MM = 0.8
MAGNET_BASE_GAP_MM = 1.30
MAGNET_SHIM_MM = 0.4
MAGNET_MAX_SHIMS = 2
INNER_MAGNET_REFERENCE_WALL = 3.0
INNER_MAGNET_COVER_GAP = 1.22
INNER_BRIDGE_TOP = 105.0
INNER_BRIDGE_BOTTOM = INNER_BRIDGE_TOP - 4.0
INNER_BRIDGE_MAST_X = -21.0
INNER_BRIDGE_MAST_Y = 11.0
INNER_BRIDGE_MAST_HOLE = 4.1


@dataclass(frozen=True)
class CasterJoint:
    """Map the ball-caster drawing's tangent plane onto the sphere."""

    radius: float
    contact_pitch: float
    angle: float

    @property
    def sine(self):
        return self.contact_pitch / self.radius

    @property
    def cosine(self):
        return sqrt(1 - self.sine ** 2)

    @property
    def bottom(self):
        return self.radius + HEAD_DECK_BOTTOM

    @property
    def top(self):
        return self.bottom + CASTER_PLATE_THICKNESS

    def xyz(self, u, v, w):
        radial = u * self.cosine + (self.radius + w) * self.sine
        z = (self.radius + w) * self.cosine - u * self.sine
        return radial * cos(self.angle) - v * sin(self.angle), radial * sin(self.angle) + v * cos(self.angle), z

    def axial_height(self, u, z):
        return (z + u * self.sine) / self.cosine - self.radius

    def adapter_xyz(self, u, v, t, washer=False):
        if washer:
            a = self.axial_height(u, self.top)
            b = self.axial_height(0, self.top) + TOP_WASHER_HEIGHT
        else:
            a = CASTER_MOUNT_HEIGHT
            b = self.axial_height(u, self.bottom)
        return self.xyz(u, v, a + t * (b - a))


@dataclass(frozen=True)
class HeadMagnetSeat:
    radius: float
    magnet_radius: float
    magnet_thickness: float

    @property
    def sine(self):
        return MAGNET_FACE_X / self.radius

    @property
    def cosine(self):
        return sqrt(1 - self.sine ** 2)

    @property
    def base_z(self):
        return self.radius * self.cosine + MAGNET_BASE_GAP_MM / self.cosine

    @property
    def height(self):
        return self.radius + HEAD_DECK_BOTTOM - self.base_z

    @property
    def pocket_height(self):
        return self.magnet_thickness / self.cosine + 0.35

    def xyz(self, u, v, height, side):
        # The magnetic face follows the tangent plane; the nut and deck seat are horizontal.
        start = MAGNET_FLOOR_MM + self.pocket_height
        end = self.height - 6.1
        tilt_weight = min(1, max(0, (end - height) / (end - start)))
        return (side * (MAGNET_FACE_X + u), side * v,
                self.base_z + height - u * self.sine / self.cosine * tilt_weight)


def magnet_seat_blanks(seat):
    height = seat.height
    pocket_top = MAGNET_FLOOR_MM + seat.pocket_height
    transition_end = height - 6.1
    if not 4.1 < pocket_top < transition_end:
        raise ValueError('The magnet pocket and M3 nut must fit below the deck')
    # Side-entry cartridge. Print the closed back on the bed, with the two slots facing up.
    half_depth = 6.8
    half_width = 6.65
    half_pocket = seat.magnet_radius + 0.35
    box_x = (-half_width, half_width)
    box_y = (-half_depth, half_depth)
    mount_x = MAGNET_MOUNT_X - MAGNET_FACE_X
    levels = (0.0, pocket_top, transition_end, height)
    solids = [(box_x, box_y, (low, high)) for low, high in zip(levels, levels[1:])]
    cuts = [((-half_pocket, half_pocket), (-half_pocket, half_depth + 0.1), (MAGNET_FLOOR_MM, pocket_top)),
            ((mount_x - 2.9, mount_x + 2.9), (-3.45, half_depth + 0.1), (height - 4.65, height - 2.0)),
            ((mount_x - 1.7, mount_x + 1.7), (-1.7, 1.7), (height - 6.0, height + 0.1))]
    # The 2.5 mm tie closes the entry under the nut and stays out of the shell-facing plane.
    for x in ((-half_width - 0.1, -half_width + 0.35), (half_width - 0.35, half_width + 0.1)):
        cuts.append((x, (-half_depth - 0.1, half_depth + 0.1), (1.02, 3.88)))
    return solids, cuts


def magnet_shim_blanks(thickness=MAGNET_SHIM_MM):
    return ([((-3.8, 3.8), (-3.8, 3.8), (0, thickness))],
            [((-1.7, 1.7), (-1.7, 1.7), (-0.1, thickness + 0.1))])


@dataclass(frozen=True)
class InnerMagnetSeat:
    outer_radius: float
    magnet_radius: float
    magnet_thickness: float

    @property
    def sine(self):
        return MAGNET_FACE_X / self.outer_radius

    @property
    def cosine(self):
        return sqrt(1 - self.sine ** 2)

    @property
    def face_x(self):
        free_radius = self.outer_radius - INNER_MAGNET_REFERENCE_WALL - INNER_MAGNET_COVER_GAP
        return free_radius * self.sine

    @property
    def face_z(self):
        free_radius = self.outer_radius - INNER_MAGNET_REFERENCE_WALL - INNER_MAGNET_COVER_GAP
        return free_radius * self.cosine

    @property
    def height(self):
        return self.face_z - INNER_BRIDGE_TOP

    @property
    def pocket_top(self):
        return MAGNET_FLOOR_MM + self.magnet_thickness / self.cosine + 0.35

    def xyz(self, u, v, depth, side, shim):
        # The two side-loading mouths face opposite directions in the assembly.
        end = self.height - 1.8
        tilt_weight = min(1, max(0, (end - depth) / (end - self.pocket_top)))
        return (side * (self.face_x + u), -side * v,
                self.face_z + shim - depth - u * self.sine / self.cosine * tilt_weight)


def inner_magnet_blanks(seat):
    height = seat.height
    bolt_depth = 5.3
    if height - bolt_depth - seat.pocket_top < 0.6:
        raise ValueError('Inner magnet and mounting screw need a solid separator')
    half_width, half_depth = 6.65, 6.8
    half_pocket = seat.magnet_radius + 0.35
    bolt_x = MAGNET_MOUNT_X - seat.face_x
    heights = (0.0, seat.pocket_top, height - 1.8, height)
    shell = [((-half_width, half_width), (-half_depth, half_depth), (lo, hi))
             for lo, hi in zip(heights, heights[1:])]
    cuts = [((-half_pocket, half_pocket), (-half_pocket, half_depth + 0.1), (MAGNET_FLOOR_MM, seat.pocket_top)),
            ((bolt_x - 2.9, bolt_x + 2.9), (-3.45, half_depth + 0.1), (height - 5.2, height - 1.8)),
            ((bolt_x - 1.7, bolt_x + 1.7), (-1.7, 1.7), (height - bolt_depth, height + 0.1))]
    for x in ((-half_width - 0.1, -half_width + 0.35), (half_width - 0.35, half_width + 0.1)):
        cuts.append((x, (-half_depth - 0.1, half_depth + 0.1), (1.02, 3.88)))
    return shell, cuts


def inner_bridge_blanks(bar_mount_y=None):
    plate = (INNER_BRIDGE_BOTTOM, INNER_BRIDGE_TOP)
    ribs = (INNER_BRIDGE_BOTTOM - 3.2, INNER_BRIDGE_BOTTOM)
    solid = [((-26, 23), (-12, 12), plate)]
    for side in (-1, 1):
        solid.append(((-26, -15), tuple(sorted((7 * side, 15 * side))), plate))
        solid.append(((-16, 20), tuple(sorted((6.5 * side, 9 * side))), ribs))
    through = (ribs[0] - 0.2, plate[1] + 0.2)
    holes = []
    for side in (-1, 1):
        magnet_mount = (side * MAGNET_MOUNT_X, 0, 3.4) if bar_mount_y is None else (0, side * bar_mount_y, 3.4)
        for x, y, diameter in ((INNER_BRIDGE_MAST_X, side * INNER_BRIDGE_MAST_Y, INNER_BRIDGE_MAST_HOLE),
                               magnet_mount):
            half = diameter / 2
            holes.append(((x - half, x + half), (y - half, y + half), through))
    return solid, holes


def caster_joint_blanks(washer=False):
    half_u, half_v = (3.6, 9.8) if washer else (6.8, 10.0)
    blank = [((-half_u, half_u), (-half_v, half_v), (0, 1))]
    holes = []
    half = CASTER_CLEARANCE / 2
    for v in (-CASTER_SCREW_PITCH / 2, CASTER_SCREW_PITCH / 2):
        holes.append(((-half, half), (v - half, v + half), (-0.1, 1.1)))
    return blank, holes


def head_deck_blanks(radius, pitch, mount_centers, bar_mount_y=None):
    joints = [CasterJoint(radius, pitch, angle) for angle in CASTER_ANGLES]
    low, high = joints[0].bottom, joints[0].top
    thickness = (low, high)
    positive = [
        ((-25.5, 37.2), (-16.25, 16.25), thickness),
        ((-27.6, -1.7), (13.7, 37.2), thickness),
        ((-27.6, -1.7), (-37.2, -13.7), thickness),
    ]
    # The wide strips between the foot and the PCB posts carry magnet preload. Open the center wings.
    cuts = [((25.5, 38), (11.5, 17), (low - 0.2, high + 0.2)),
            ((25.5, 38), (-17, -11.5), (low - 0.2, high + 0.2))]
    for edge, start in ((-22, 30.4), (-16.7, 33.6)):
        x = (-28, edge)
        cuts.extend([(x, (start, 38), (low - 0.2, high + 0.2)),
                     (x, (-38, -start), (low - 0.2, high + 0.2))])
    bolt_slots = []
    half = CASTER_CLEARANCE / 2
    for joint in joints:
        for v in (-CASTER_SCREW_PITCH / 2, CASTER_SCREW_PITCH / 2):
            corners = [joint.xyz(u, v + side, joint.axial_height(u, z))
                       for u in (-half, half) for side in (-half, half) for z in (low, high)]
            xs, ys, _ = zip(*corners)
            bounds = ((min(xs) - 0.16, max(xs) + 0.16),
                      (min(ys) - 0.16, max(ys) + 0.16), (low - 0.2, high + 0.2))
            cuts.append(bounds)
            bolt_slots.append(bounds[:2])
    for _, x, y, drill, _ in mount_centers:
        half_mount = (drill + 0.1) / 2
        cuts.append(((x - half_mount, x + half_mount), (y - half_mount, y + half_mount), (low - .2, high + .2)))
    for side in (-1, 1):
        x, y = (side * MAGNET_MOUNT_X, 0) if bar_mount_y is None else (0, side * bar_mount_y)
        cuts.append(((x - 1.7, x + 1.7), (y - 1.7, y + 1.7), (low - .2, high + .2)))
        cuts.append(((x - 3.0, x + 3.0), (y - 3.0, y + 3.0), (high - 1.2, high + .2)))
    for x in (-7.5, 6.5):
        for y in (-13.5, 11.5 if bar_mount_y is None else 13.5):
            cuts.append(((x - 4.75, x + 4.75), (y - 1.1, y + 1.1), (low - .2, high + .2)))
    return positive, cuts, bolt_slots
