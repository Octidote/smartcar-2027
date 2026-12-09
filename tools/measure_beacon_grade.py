"""Estimate sampled uphill grades from calibrated side-on video of a ball crossing a beacon."""

import argparse
from itertools import product
import json
from math import atan2, degrees, hypot, isfinite
from pathlib import Path

from align_odometry_video import read_csv
from check_odometry_trace import numbers
from project_video_points import CONTROL, fit_projection


POINTS = ("trial", "frame", "u_px", "v_px")


def measure(reference, observations, args):
    # The shared projector's Y coordinate is height above the floor in this view.
    project, (xs, heights), residual = fit_projection(read_csv(reference, CONTROL), args.plane_margin_m)
    tracks = {}
    for row in read_csv(observations, POINTS):
        u, v = numbers(row, "u_px", "v_px")
        frame = int(row["frame"])
        trial = row["trial"].strip()
        if frame < 0 or not trial:
            raise ValueError("Every marked center needs a trial name and a nonnegative frame number")
        track = tracks.setdefault(trial, [])
        if track and frame <= track[-1][0]:
            raise ValueError(f"{trial}: marked frames must increase")
        corners = [project(u + du, v + dv) for du, dv in product((-args.pixel_margin, args.pixel_margin), repeat=2)]
        lo_x = min(x for x, _ in corners) - args.plane_margin_m
        hi_x = max(x for x, _ in corners) + args.plane_margin_m
        lo_z = min(z for _, z in corners) - args.plane_margin_m
        hi_z = max(z for _, z in corners) + args.plane_margin_m
        if lo_x < xs[0] or hi_x > xs[1] or lo_z < heights[0] or hi_z > heights[1]:
            raise ValueError(f"{trial}, frame {frame}: ball center extends beyond the calibration rectangle")
        track.append((frame, lo_x, hi_x, lo_z, hi_z))

    results = []
    for name, track in tracks.items():
        start, end = track[0], track[-1]
        if len(track) < 3 or start[2] > -args.extent_m or end[1] < args.extent_m:
            raise ValueError(f"{name}: need a complete left-to-right track beyond both ends of the beacon")
        if start[4] < end[3] or end[4] < start[3]:
            raise ValueError(f"{name}: start and end heights do not overlap; check the floor or calibration")
        if max(point[3] for point in track) <= max(start[4], end[4]):
            raise ValueError(f"{name}: the climb is smaller than the height uncertainty")
        steepest = (0.0, None)
        samples = [{"frame": start[0], "rise_upper_m": 0.0, "travel_lower_m": 0.0, "sampled_travel_upper_m": 0.0}]
        travel_hi = 0.0
        for a, b in zip(track, track[1:]):
            run_min, run_max = b[1] - a[2], b[2] - a[1]
            if run_min <= 0 or run_max > args.max_step_m:
                raise ValueError(f"{name}, frames {a[0]}–{b[0]}: movement must be resolved and within the maximum step")
            rise_max = max(0.0, b[4] - a[3])
            steepest = max(steepest, (degrees(atan2(rise_max, run_min)), [a[0], b[0]]),
                           key=lambda pair: pair[0])
            travel_hi += hypot(run_max, max(abs(b[4] - a[3]), abs(b[3] - a[4])))
            samples.append({"frame": b[0], "rise_upper_m": max(0.0, b[4] - start[3]),
                            "travel_lower_m": b[1] - start[2], "sampled_travel_upper_m": travel_hi})
        results.append({"trial": name, "points": len(track), "uphill_secant_upper_deg": steepest[0],
                        "steepest_frames": steepest[1], "energy_samples": samples})
    if len(results) < 3:
        raise ValueError("Mark at least three complete crossings")
    grade = max(row["uphill_secant_upper_deg"] for row in results) + args.between_points_deg
    if grade >= 90:
        raise ValueError("Grade plus between-point allowance reaches 90 degrees; improve the measurement")
    return {"measured_path_grade_deg": grade, "largest_reference_residual_m": residual,
            "between_points_allowance_deg": args.between_points_deg, "trials": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("observations", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pixel-margin", type=float, required=True)
    parser.add_argument("--plane-margin-m", type=float, required=True)
    parser.add_argument("--max-step-m", type=float, required=True)
    parser.add_argument("--between-points-deg", type=float, required=True)
    parser.add_argument("--extent-m", type=float, default=0.17,
                        help="Minimum horizontal distance beyond the beacon center at each end")
    args = parser.parse_args()
    values = (args.pixel_margin, args.plane_margin_m, args.max_step_m, args.between_points_deg, args.extent_m)
    if (not all(isfinite(v) for v in values) or min(values) <= 0
            or args.extent_m < 0.13 or args.between_points_deg >= 90):
        parser.error("Use positive finite allowances, an angular allowance below 90 degrees and extent at least 0.13 m")
    try:
        report = measure(args.reference, args.observations, args)
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2)
            stream.write("\n")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"{len(report['trials'])} crossings; measured_path_grade_deg = {report['measured_path_grade_deg']:.2f}")


if __name__ == "__main__":
    main()
