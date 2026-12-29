"""Estimate head pull and restoring torque with all four bar magnets installed."""

from itertools import product
from math import cos, pi, radians, sin, sqrt

from build_bar_magnet_mount import holder
from build_mechanical_model import Spec
from head_mount_geometry import MAGNET_MAX_SHIMS, MAGNET_SHIM_MM
from size_magnet_coupling import GAP_ALLOWANCE_MM, MU_0, REMANENCE_T


# Three-point Gauss-Legendre quadrature within each rectangular panel.
GAUSS = ((-sqrt(3/5), 5/9), (0, 8/9), (sqrt(3/5), 5/9))


def integration_axis(panels):
    for i in range(panels):
        for point, weight in GAUSS:
            yield (i + (point + 1) / 2) / panels, weight / (2 * panels)


def charge_points(polarized_magnets, panels, yaw_deg=0, lift_mm=0, shift_y_mm=0):
    """Sample the two pole faces per magnet with signed area weights in mm²."""
    angle = radians(yaw_deg)
    c, s = cos(angle), sin(angle)
    quadrature = tuple(integration_axis(panels))
    samples = []
    for polarity, magnet in polarized_magnets:
        for pole, offset in ((-1, 0), (1, 4)):
            origin = magnet.vertices[offset]
            width = magnet.vertices[offset + 1] - origin
            length = magnet.vertices[offset + 3] - origin
            area = width.cross(length).length()
            for (u, wu), (v, wv) in product(quadrature, repeat=2):
                p = origin + width * u + length * v
                samples.append((p.x * c - p.y * s, p.x * s + p.y * c + shift_y_mm,
                                p.z + lift_mm, polarity * pole * area * wu * wv))
    return samples


def head_load(outer, inner, remanence=REMANENCE_T, shift_y_mm=0):
    """Sum vertical attraction and torque about the translated head yaw axis."""
    pull = torque = 0.0
    for ox, oy, oz, oq in outer:
        for ix, iy, iz, iq in inner:
            dx, dy, dz = ox - ix, oy - iy, oz - iz
            r2 = dx*dx + dy*dy + dz*dz
            interaction = oq * iq / (r2 * sqrt(r2))
            pull -= interaction * dz
            torque += interaction * (ox * dy - (oy - shift_y_mm) * dx)
    # Areas and distances are in mm. Convert to N and N·mm.
    scale = remanence**2 * 1e-6 / (4 * pi * MU_0)
    return pull * scale, torque * scale


def estimate(wall, shims, yaw_deg, extra_gap_mm, shift_y_mm, panels=4):
    spec = Spec(wall=wall)
    _, inner = holder(spec, True)
    _, outer = holder(spec, False)
    lift = extra_gap_mm - shims * MAGNET_SHIM_MM
    outer_field = charge_points(zip((-1, 1), outer, strict=True), panels, yaw_deg, lift, shift_y_mm)
    inner_field = charge_points(zip((-1, 1), inner, strict=True), panels)
    return head_load(outer_field, inner_field, shift_y_mm=shift_y_mm)


def main():
    print('Historical layout only. Use check_head_balance.py for the load and pitch screen.')
    print(f'Bar magnets, Br={REMANENCE_T:.2f} T. Positive yaw should produce negative torque.')
    print('Wall    Shims    Yaw    Added gap    Side offset    Pull      Torque')
    print('mm                deg       mm           mm           N         N.mm')
    cases = ((0, 0, 0), (10, 0, 0), (10, GAP_ALLOWANCE_MM, 1), (20, GAP_ALLOWANCE_MM, 1))
    for wall, shims, (yaw, gap, offset) in product((2., 3.), range(MAGNET_MAX_SHIMS + 1), cases):
        pull, torque = estimate(wall, shims, yaw, gap, offset)
        print(f'{wall:3.0f}      {shims:1d}       {yaw:2d}      {gap:4.1f}         {offset:4.1f}        {pull:5.2f}    {torque:7.2f}')


if __name__ == '__main__':
    main()
