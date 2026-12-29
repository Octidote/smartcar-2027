"""Centred magnetic head and two-wheel carrier. Quasi-static, pitch plane only.

Units: mm, g, N. X forward, +Z up on the carrier. Positive pitch lowers +X.
The shell is concentric. All six contacts are frictionless, no motor torque,
no dynamical or material verification. A negative reaction invalidates the
assumed contact set. Discrete engineering scenarios, never purchase limits.
"""
import argparse
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
from hashlib import sha256
from math import atan2, cos, degrees, hypot, isfinite, pi, radians, sin, sqrt
import json

from build_ballast_tray import PACK_X, STEEL_CAPACITY_G, STOCK_FLOOR, STOCK_MM
from build_mechanical_model import ROOT, Spec, Vec, box
from check_bar_magnet_alignment import charge_points, estimate as legacy_pull
from size_magnet_coupling import MU_0
from size_drivetrain import grade_from_envelope

FOLDER = ROOT/'hardware/结构/小磁座试样'
LEDGER = FOLDER/'估重明细.json'
OUTPUT = FOLDER/'磁力与轮压估算.json'
G = 9.80665e-3  # N/g
SPEC = Spec(wall=2.)
Z_INNER = 114.2
HALF_PITCH = 12.5
BAL_Z = STOCK_FLOOR + STOCK_MM[2]/2
assert (SPEC.inside, SPEC.outside, SPEC.front_contact_x, SPEC.wheel_contact_y,
        SPEC.rear_contact_x, SPEC.head_roller_pitch) == (118, 120, 20, 36, -52, 26)
assert abs(BAL_Z + 84.8) < 1e-6


@dataclass(frozen=True)
class Setup:
    width: float = 10.
    thickness: float = 2.
    br: float = 1.345
    gap: float = 8.


NOMINAL = Setup()
CORNERS = {'tight': Setup(10.1, 2.1, 1.37, 7.5), 'nominal': NOMINAL,
           'wide': Setup(9.9, 1.9, 1.32, 8.5)}


@dataclass(frozen=True)
class Load:
    fx: float
    fy: float
    fz: float
    my: float
    mz: float


@lru_cache(maxsize=256)
def face(geometry, outer, panels, yaw):
    """Two opposite magnetizations along local Z. Same ordering in each layer."""
    z = Z_INNER + (geometry.gap+geometry.thickness/2 if outer else -geometry.thickness/2)
    dims = (geometry.width, geometry.width, geometry.thickness)
    pieces = ((sign, box('flat', 'M', 'metal', Vec(sign*HALF_PITCH, 0, z), dims))
              for sign in (-1, 1))
    return tuple(charge_points(pieces, panels, yaw))


@lru_cache(maxsize=8192)
def interaction(geometry=NOMINAL, pitch=0., yaw=0., offset=0., panels=2):
    """Force on the head in carrier axes and moment about sphere centre.

    Yaw then translation along carrier Y, followed by polar slip about the
    centre. mz is about the shifted local centre for pitch=0.
    """
    if not all(isfinite(q) and q > 0 for q in asdict(geometry).values()) or panels < 1:
        raise ValueError('Positive magnet sizes, gap, Br and quadrature order required')
    a = radians(pitch)
    c, s = cos(a), sin(a)
    inner = face(geometry, False, panels, 0.)
    outer = face(geometry, True, panels, yaw)
    fx = fy = fz = my = mz = 0.
    for x0, y0, z0, q in outer:
        x, y, z = c*x0+s*z0, y0+offset, -s*x0+c*z0
        ax = ay = az = 0.
        for xx, yy, zz, qq in inner:
            dx, dy, dz = x-xx, y-yy, z-zz
            r2 = dx*dx + dy*dy + dz*dz
            weight = q*qq/(r2*sqrt(r2))
            ax += weight*dx
            ay += weight*dy
            az += weight*dz
        fx += ax
        fy += ay
        fz += az
        my += z*ax-x*az
        mz += x*ay-y0*ax
    scale = geometry.br**2*1e-6/(4*pi*MU_0)
    return Load(*(scale*v for v in (fx, fy, fz, my, mz)))


@dataclass(frozen=True)
class Mass:
    g: float
    mx: float
    mz: float

    @staticmethod
    def read(q):
        x, _, z = q['moment_g_mm']
        return Mass(q['grams'], x, z)

    def with_part(self, g, x, z):
        return Mass(self.g+g, self.mx+g*x, self.mz+g*z)


def supports(h, v, u, z):
    """h/v give the net +X/+down load inside. u/z are the required head support."""
    ax, bx = 20/118, 52/118
    cf, cr = sqrt(1-ax*ax-(36/118)**2), sqrt(1-bx*bx)
    det = ax*cr+bx*cf
    pair = (cr*h+bx*v)/det
    rear = (ax*v-cf*h)/det
    alpha, beta = 26/120, sqrt(1-(26/120)**2)
    front = (z/beta+2*u/alpha)/3
    other = (z/beta-u/alpha)/3
    return dict(each_wheel_n=pair/2, rear_n=rear, head_front_n=front, head_each_back_n=other)


def state(inside, head, slip_deg, field):
    """Sum torque on both bodies to eliminate the internal magnetic forces."""
    a = radians(slip_deg)
    c, s = cos(a), sin(a)
    combined_x = inside.mx+c*head.mx+s*head.mz
    combined_z = inside.mz-s*head.mx+c*head.mz
    if combined_z >= 0:
        raise ValueError('Centred lower equilibrium not available')
    theta = atan2(combined_x, -combined_z)
    phi = theta+a
    gravity_head = G*(cos(phi)*head.mx+sin(phi)*head.mz)
    residual = field.my+gravity_head
    # Field is the force on the outside body. The inverse acts inside.
    h = G*inside.g*sin(theta)-field.fx
    v = G*inside.g*cos(theta)+field.fz
    u = -G*head.g*sin(phi)-(c*field.fx-s*field.fz)
    z = G*head.g*cos(phi)-(s*field.fx+c*field.fz)
    normals = supports(h, v, u, z)
    return dict(pitch_deg=degrees(theta), slip_deg=slip_deg, head_pitch_deg=degrees(phi),
                residual_nmm=residual, combined_moment_gmm=hypot(combined_x, combined_z),
                pulls_up_n=-field.fz, **normals,
                contact_set_possible=min(normals.values()) > 0)


def equilibrium(inside, head, geometry=NOMINAL, panels=2):
    """Only the local restoring branch at zero yaw within +/- 1.5 deg."""
    if min(inside.g, head.g) <= 0:
        raise ValueError('Require positive, separately weighed masses')
    def evaluate(a):
        return state(inside, head, a, interaction(geometry, a, panels=panels))
    lo, hi = -1.5, 1.5
    if not evaluate(lo)['residual_nmm'] > 0 > evaluate(hi)['residual_nmm']:
        raise ValueError('No restoring root in the studied interval')
    for _ in range(25):
        mid = (lo+hi)*.5
        trial = evaluate(mid)
        if trial['residual_nmm'] > 0:
            lo = mid
        else:
            hi = mid
    result = evaluate((lo+hi)*.5)
    if abs(result['residual_nmm']) > .00001:
        raise ArithmeticError('Pitch torque residual')
    return result


def sample(masses, name, idx, ballast=0, station='rear', extra=0, x=-71., z=2.):
    rows = masses[idx]
    if rows['mount'] != 'straight' or not rows['small']:
        raise ValueError('No 2D assumption for the diagonally mounted magnetic pair')
    inside = Mass.read(rows['inner'])
    if rows['station'] != station:
        # Old 26 degree scene has the 7 mm spacers in their central position.
        assert rows['angle'] == 26 and station == 'rear'
        spacer = next(p for p in rows['parts'] if p['id'] == 78)
        inside = inside.with_part(-spacer['grams'], -27.35, -89.3).with_part(spacer['grams'], -3.15, -89.3)
    inside = inside.with_part(ballast, PACK_X[station], BAL_Z).with_part(extra, x, z)
    head = Mass.read(rows['head'])
    return {'id': name, 'row': idx, 'angle': rows['angle'], 'station': station, 'extra_g': extra,
            'ballast_g': ballast, 'extra_xz_mm': [x,z] if extra else None, 'inside': asdict(inside), 'head': asdict(head),
            'cases': {k: equilibrium(inside, head, setup) for k, setup in CORNERS.items()}}


def flex(n):
    """Crude fixed-base pair, no joints, only magnetic axial force offset."""
    inertia = pi*(5**4-4**4)/64
    modulus, length, arm = 70000., 133.1, 34.
    angle = n*arm*length/(2*modulus*inertia)
    return {'n': n, 'angle_deg': degrees(angle), 'shift_x_mm': angle*length/2,
            'shift_at_seat_mm': angle*arm}


def report():
    masses = json.loads(LEDGER.read_bytes())['scenarios']
    samples = [sample(masses, 'legacy_empty', 1, station='center'),
               sample(masses, 'legacy_max', 1, STEEL_CAPACITY_G),
               sample(masses, 'moved_empty', 5), sample(masses, 'moved_45', 5, 45),
               sample(masses, 'moved_max', 5, STEEL_CAPACITY_G),
               sample(masses, 'center_max', 4, STEEL_CAPACITY_G, 'center'),
               sample(masses, 'extra_20', 5, extra=20),
               sample(masses, 'extra_20_and_45', 5, 45, extra=20),
               sample(masses, 'front_20_and_max', 5, STEEL_CAPACITY_G, extra=20, x=28, z=-36)]
    yaw = [{'corner': label, 'deg': angle, 'dy_mm': shift, **asdict(interaction(g, 0, angle, shift))}
           for label, g in CORNERS.items() for angle in (0, 10, 20) for shift in (0, 1)]
    # Interpolation for the offline worksheet. Also verify at higher quadrature order here.
    coarse = [interaction(NOMINAL, d) for d in (0, 1, 3, 6)]
    fine = [interaction(NOMINAL, d, panels=4) for d in (0, 1, 3, 6)]
    delta = {key: max(abs(getattr(a,key)-getattr(b,key)) for a, b in zip(coarse, fine))
             for key in ('fx','fz','my')}
    if max(delta['fx'], delta['fz']) > .0003 or delta['my'] > .015:
        raise ArithmeticError('Increase magnet quadrature order')
    fields = {}
    for name, geometry in CORNERS.items():
        degs = [i/40 for i in range(61)]+[1.75,2,2.5,3,4,5,6,7,8,9,10]
        fields[name] = [dict(deg=d, **asdict(interaction(geometry, d))) for d in degs]
    # Face-gap input permits +/-0.2 mm. Include those endpoints and
    # magnetic-property spread at each separate gauge setting.
    ranges = {}
    for name, geom in CORNERS.items():
        candidates = [-interaction(replace(g, gap=geom.gap+dx)).fz
                      for g in CORNERS.values() for dx in (-.2, 0, .2)]
        ranges[name] = [min(candidates), max(candidates)]
    drive = ROOT/'hardware/结构/传动后移试样/后移复核.json'
    info = json.loads(drive.read_bytes())
    contact = info['axes']['rolling'][0]
    if (abs(contact['straight_axial_mm_per_m']) > 1e-7 or info['degree'] != 14 or
            any(row['angle'] != 14 for row in samples[2:])):
        raise ValueError('Check drive axes and rerun the mass ledger')
    return {'drive': {'sha256': sha256(drive.read_bytes()).hexdigest(), 'axis': contact,
                      'outer': SPEC.outside, 'inner': SPEC.inside, 'shell_g': SPEC.shell_mass_g,
                      'cap_sine': grade_from_envelope(SPEC.outside, 15, 130)[0]},
            'notice': '2D 无摩擦假设。直装，240×2，未做实物验证。反力为负表示假定接触组合不能维持。',
            'ledger_sha256': sha256(LEDGER.read_bytes()).hexdigest(),
            'setups': {k: asdict(q) for k, q in CORNERS.items()},
            'old_pull_n': legacy_pull(2, 0, 0, 0, 0, panels=4)[0],
            'g_per_gram': G, 'max_steel_g': STEEL_CAPACITY_G, 'reference_z_mm': BAL_Z,
            'angles': yaw, 'force_samples': ranges, 'pitch': fields, 'cases': samples, 'refinement': delta,
            'flex': [flex(-q[0]['fz']) for q in fields.values()]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true')
    args = parser.parse_args()
    r = report()
    def rounded(x):
        if isinstance(x, float):
            return round(x, 9)
        if isinstance(x, dict):
            return {k: rounded(v) for k, v in x.items()}
        if isinstance(x, list):
            return [rounded(v) for v in x]
        return x
    data = json.dumps(rounded(r), ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    if args.write:
        OUTPUT.write_text(data, 'utf8', newline='\n')
    if data != OUTPUT.read_text('utf8'):
        raise ValueError('Rerun with --write')
    print('Straight, no camera, three geometries. All values are estimates.')
    for q in r['cases']:
        print(q['id'], *(f"{e['pitch_deg']:+.2f} deg / rear {e['rear_n']:+.3f} N" for e in q['cases'].values()))


if __name__ == '__main__':
    main()
