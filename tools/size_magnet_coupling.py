"""Screen the removable head's two magnet pairs at the assembly's face gaps."""

from dataclasses import dataclass
from math import acos, pi, sqrt

from build_mechanical_model import Spec, Vec, make_assembly
from head_mount_geometry import HeadMagnetSeat, MAGNET_MAX_SHIMS, MAGNET_SHIM_MM


MU_0 = 4 * pi * 1e-7
REMANENCE_T = 1.30
TARGET_N = 15.0
GAP_ALLOWANCE_MM = 0.5


@dataclass(frozen=True)
class Magnet:
    width_mm: float
    thickness_mm: float
    length_mm: float | None = None

    def label(self):
        if self.length_mm is None:
            return f'D{self.width_mm:g} x {self.thickness_mm:g}'
        return f'{self.width_mm:g} x {self.length_mm:g} x {self.thickness_mm:g}'

    def face_integral_mm2(self, gap, intervals):
        # Convolve the two faces. The area of overlap weights each lateral offset.
        if self.length_mm is None:
            radius = self.width_mm / 2

            def radial_integrand(offset):
                u = offset / self.width_mm
                overlap = 2 * radius**2 * (acos(u) - u * sqrt(1 - u*u))
                return overlap * offset * gap / (gap*gap + offset*offset)**1.5

            return 2 * pi * simpson(radial_integrand, self.width_mm, intervals)

        length = self.length_mm

        def strip_integrand(offset):
            # Integrate the triangular overlap weight in the length direction analytically.
            a = sqrt(gap*gap + offset*offset)
            strip = gap * length**2 / (a*a * (sqrt(a*a + length*length) + a))
            return (self.width_mm - offset) * strip

        return 4 * simpson(strip_integrand, self.width_mm, intervals)

    def pair_force_n(self, gap, remanence=REMANENCE_T, intervals=400):
        # The facing surfaces attract. The two near-to-back terms repel.
        t = self.thickness_mm
        face, mixed, back = (self.face_integral_mm2(gap + layers*t, intervals)
                             for layers in (0, 1, 2))
        return remanence**2 / (4 * pi * MU_0) * (face - 2*mixed + back) * 1e-6


def simpson(fn, length, intervals):
    step = length / intervals
    inside = sum(weight * sum(fn(i * step) for i in range(start, intervals, 2))
                 for start, weight in ((1, 4), (2, 2)))
    return step / 3 * (fn(0) + inside + fn(length))


def assembly_gaps(spec):
    parts, _, _ = make_assembly(spec)
    center = {part.name: part.mass_center for part in parts}
    seat = HeadMagnetSeat(spec.outside, spec.magnet_radius, spec.magnet_thickness)
    normal = Vec(seat.sine, 0, seat.cosine)
    delta = center['Outer keyed magnet +1'] - center['Inner keyed magnet +1']
    unshimmed = delta.dot(normal) - spec.magnet_thickness
    shimmed = unshimmed - MAGNET_MAX_SHIMS * MAGNET_SHIM_MM * normal.z
    return unshimmed, shimmed, normal.z


def head_force_n(magnet, gap, normal_z, remanence=REMANENCE_T):
    return 2 * normal_z * magnet.pair_force_n(gap, remanence)


def target_gap_mm(magnet, normal_z):
    tight, wide = 0.5, 30.0
    if head_force_n(magnet, tight, normal_z) < TARGET_N:
        return '<0.5'
    while wide - tight > 0.001:
        gap = (tight + wide) / 2
        if head_force_n(magnet, gap, normal_z) >= TARGET_N:
            tight = gap
        else:
            wide = gap
    return f'{tight:.2f}'


def main():
    spec = Spec()
    magnets = (Magnet(2 * spec.magnet_radius, spec.magnet_thickness),
               Magnet(10, 5), Magnet(12, 6), Magnet(15, 5), Magnet(15, 8),
               Magnet(10, 5, 15), Magnet(10, 6, 20), Magnet(10, 8, 20))
    shells = {wall: assembly_gaps(Spec(wall=wall)) for wall in (2, 3)}
    for wall, (unshimmed, shimmed, _) in shells.items():
        print(f'{wall} mm shell: {unshimmed:.2f} mm unshimmed, {shimmed:.2f} mm shimmed')
    print(f'Uniform magnetization, Br={REMANENCE_T:.2f} T, two independent pairs.')
    _, conservative_gap, normal_z = shells[3]
    print('Magnet (mm)     2 mm shell   3 mm shell   3 mm + allowance   15 N gap')
    print('                zero / max   zero / max   at max shims       mm')
    for magnet in magnets:
        estimates = [head_force_n(magnet, gap, projection)
                     for zero, shimmed, projection in shells.values() for gap in (zero, shimmed)]
        a, b, c, d = estimates
        with_allowance = head_force_n(magnet, conservative_gap + GAP_ALLOWANCE_MM, normal_z)
        print(f'{magnet.label():15} {a:4.1f} / {b:4.1f}  {c:4.1f} / {d:4.1f}'
              f'       {with_allowance:5.1f} N        {target_gap_mm(magnet, normal_z):>5}')


if __name__ == '__main__':
    main()
