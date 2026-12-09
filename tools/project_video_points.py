"""Project manually marked video points into surveyed field coordinates."""

import argparse
import csv
from itertools import product
from math import asin, atan2, hypot, isfinite
from pathlib import Path

from align_odometry_video import VIDEO, read_csv
from check_odometry_trace import numbers


CONTROL = ("split", "u_px", "v_px", "x_m", "y_m")
MARKERS = ("center", "rear", "front")
POINTS = ("video_ms", "video_margin_ms", *(f"{name}_{axis}_px" for name in MARKERS for axis in ("u", "v")))


def solve(rows):
    n = len(rows)
    for col in range(n):
        pivot = max(range(col, n), key=lambda i: abs(rows[i][col]))
        if abs(rows[pivot][col]) < 1e-9:
            raise ValueError("Reference points are degenerate or too closely spaced")
        rows[col], rows[pivot] = rows[pivot], rows[col]
        factor = rows[col][col]
        rows[col] = [value / factor for value in rows[col]]
        for i in range(n):
            if i != col:
                factor = rows[i][col]
                rows[i] = [value - factor * other for value, other in zip(rows[i], rows[col], strict=True)]
    return [row[-1] for row in rows]


def fit_projection(control, max_residual):
    fits = [numbers(row, *CONTROL[1:]) for row in control if row["split"] == "fit"]
    checks = [numbers(row, *CONTROL[1:]) for row in control if row["split"] == "check"]
    if len(fits) != 4 or len(checks) < 2 or len(control) != len(fits) + len(checks):
        raise ValueError("Use four fitted rectangle corners and at least two independent interior check points")
    xs, ys = sorted({p[2] for p in fits}), sorted({p[3] for p in fits})
    if len(xs) != 2 or len(ys) != 2 or {(p[2], p[3]) for p in fits} != set(product(xs, ys)):
        raise ValueError("Fit points must be the corners of the surveyed rectangle")
    if len({p[:2] for p in fits + checks}) != len(control) or len({p[2:] for p in fits + checks}) != len(control):
        raise ValueError("Reference measurements cannot repeat")
    if any(not xs[0] < x < xs[1] or not ys[0] < y < ys[1] for _, _, x, y in checks):
        raise ValueError("Check points must lie inside the surveyed rectangle")
    u0 = sum(p[0] for p in fits) / 4
    v0 = sum(p[1] for p in fits) / 4
    scale = max(hypot(u - u0, v - v0) for u, v, _, _ in fits)
    matrix = []
    for u, v, x, y in fits:
        u, v = (u - u0) / scale, (v - v0) / scale
        matrix.extend(([u, v, 1.0, 0.0, 0.0, 0.0, -x * u, -x * v, x],
                       [0.0, 0.0, 0.0, u, v, 1.0, -y * u, -y * v, y]))
    a, b, c, d, e, f, g, h = solve(matrix)

    def project(u, v):
        u, v = (u - u0) / scale, (v - v0) / scale
        denom = g * u + h * v + 1.0
        if denom <= 1e-8:
            raise ValueError("Point is at or beyond the projection horizon")
        return (a * u + b * v + c) / denom, (d * u + e * v + f) / denom

    residuals = []
    for u, v, x, y in checks:
        px, py = project(u, v)
        residuals.append(hypot(px - x, py - y))
    residual = max(residuals)
    if residual > max_residual:
        raise ValueError(f"Independent reference error {residual:.6g} m exceeds the requested limit")
    return project, (xs, ys), residual


def marker(project, limits, uv, pixel_margin, plane_margin, camera, camera_margin, height, height_margin):
    u, v = uv

    def correct(ground, marker_z, camera_point):
        cx, cy, cz = camera_point
        x, y = ground
        fraction = 1.0 - marker_z / cz
        return cx + fraction * (x - cx), cy + fraction * (y - cy)

    ground = project(u, v)
    center = correct(ground, height, camera)
    projected = [project(u + du, v + dv) for du, dv in product((-pixel_margin, pixel_margin), repeat=2)]
    camera_corners = product(*(tuple(pos + sign * margin for sign in (-1, 1))
                               for pos, margin in zip(camera, camera_margin, strict=True)))
    corners = [correct(point, z, viewpoint) for point, z, viewpoint in product(
        projected, (height - height_margin, height + height_margin), camera_corners)]
    xs, ys = limits
    if any(not xs[0] <= x <= xs[1] or not ys[0] <= y <= ys[1] for x, y in projected + corners):
        raise ValueError("Marker or pixel uncertainty extends beyond the calibration rectangle")
    spread = hypot(max(abs(x - center[0]) for x, _ in corners), max(abs(y - center[1]) for _, y in corners))
    return center, spread + plane_margin


def convert(records, project, limits, camera, camera_margin, heights, pixel_margin, plane_margin, height_margin):
    result = []
    previous = -1.0
    for row in records:
        time, time_margin, *uv = numbers(row, *POINTS)
        if time < 0 or time <= previous or time_margin <= 0:
            raise ValueError("Video points need increasing timestamps and positive timing uncertainty")
        previous = time
        center, rear, front = (marker(project, limits, uv[i:i + 2], pixel_margin, plane_margin, camera, camera_margin, height,
                                      height_margin) for i, height in zip((0, 2, 4), heights, strict=True))
        dx, dy = (a - b for a, b in zip(front[0], rear[0], strict=True))
        length = hypot(dx, dy)
        marker_error = rear[1] + front[1]
        if length <= marker_error:
            raise ValueError("Rear and front markers are too close for the position uncertainty")
        result.append((time, time_margin, *center[0], atan2(dy, dx), center[1], asin(marker_error / length)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("points", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--camera-m", nargs=3, type=float, required=True, metavar=("X", "Y", "HEIGHT"))
    parser.add_argument("--camera-margin-m", nargs=3, type=float, required=True, metavar=("X", "Y", "HEIGHT"))
    parser.add_argument("--marker-heights-m", nargs=3, type=float, required=True, metavar=tuple(MARKERS))
    parser.add_argument("--marker-height-margin-m", type=float, required=True)
    parser.add_argument("--pixel-margin", type=float, required=True)
    parser.add_argument("--plane-margin-m", type=float, required=True)
    args = parser.parse_args()
    camera = args.camera_m
    heights = args.marker_heights_m
    height_margin = args.marker_height_margin_m
    camera_margin = args.camera_margin_m
    if not all(isfinite(v) for v in (*camera, *camera_margin, *heights, height_margin, args.pixel_margin, args.plane_margin_m)):
        parser.error("Use finite measurements and uncertainty bounds")
    if height_margin < 0 or min(camera_margin) < 0 or args.pixel_margin <= 0 or args.plane_margin_m <= 0 or any(
            h - height_margin < 0 or h + height_margin >= camera[2] - camera_margin[2] for h in heights):
        parser.error("Marker height intervals must be above the floor and below the camera")
    try:
        project, limits, residual = fit_projection(read_csv(args.reference, CONTROL), args.plane_margin_m)
        result = convert(read_csv(args.points, POINTS), project, limits, camera, camera_margin, heights,
                         args.pixel_margin, args.plane_margin_m, height_margin)
        with args.output.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(VIDEO)
            writer.writerows(result)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"Projected {len(result)} observations; largest independent floor reference error {residual:.6g} m")


if __name__ == "__main__":
    main()
