"""Convert paired scale readings into the drivetrain's measured mass profile."""

import argparse
import csv
import json
from math import hypot, isfinite
from pathlib import Path
from statistics import median


COLUMNS = ("axis", "trial", "a_mm", "b_mm", "empty_a_g", "loaded_a_g", "empty_b_g", "loaded_b_g")


def read_trials(path, scale_error, support_error, carrier_mass):
    axes = {"x": {}, "z": {}}
    reaction_error = 2 * scale_error
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if tuple(rows.fieldnames or ()) != COLUMNS:
            raise ValueError(f"Expected {','.join(COLUMNS)}")
        for row in rows:
            axis = row["axis"]
            trial = (row["trial"] or "").strip()
            if None in row or axis not in axes or not trial or trial in axes[axis]:
                raise ValueError(f"Use x/z and a unique trial per axis in row {rows.line_num}")
            try:
                a, b, empty_a, loaded_a, empty_b, loaded_b = (float(row[name]) for name in COLUMNS[2:])
            except (TypeError, ValueError) as error:
                raise ValueError(f"Invalid scale reading or support coordinate in row {rows.line_num}") from error
            if (not all(map(isfinite, (a, b, empty_a, loaded_a, empty_b, loaded_b))) or
                    not isfinite(b - a) or b - a <= 2 * support_error or min(empty_a, empty_b) < 0):
                raise ValueError(f"Invalid support order or scale readings in row {rows.line_num}")
            left, right = loaded_a - empty_a, loaded_b - empty_b
            if min(left, right) <= reaction_error:
                raise ValueError(f"A support may be unloaded in row {rows.line_num}; spread the supports or recheck tare")
            paired_mass = left + right
            if not isfinite(paired_mass) or abs(paired_mass - carrier_mass) > 5 * scale_error:
                raise ValueError(f"Support reactions do not match the independent carrier mass in row {rows.line_num}")

            fraction = right / paired_mass
            # The fraction increases with the right reaction and decreases with the left reaction.
            fraction_margin = reaction_error / paired_mass
            lower = a + (b - a) * (fraction - fraction_margin) - support_error
            upper = a + (b - a) * (fraction + fraction_margin) + support_error
            axes[axis][trial] = {"paired_mass_g": paired_mass, "cg_mm": a + (b - a) * fraction,
                                 "bounds_mm": (lower, upper)}
    return axes


def summarize(axes):
    report = {}
    for axis, trials in axes.items():
        if len(trials) < 3:
            raise ValueError(f"Measure at least three independent setups for axis {axis}")
        lower = max(trial["bounds_mm"][0] for trial in trials.values())
        upper = min(trial["bounds_mm"][1] for trial in trials.values())
        if lower > upper:
            raise ValueError(f"Axis {axis} repeats have no common CG interval; recheck the fixture and error bounds")
        center = median(trial["cg_mm"] for trial in trials.values())
        report[axis] = {"cg_mm": min(upper, max(lower, center)), "bounds_mm": [lower, upper], "trials": trials}
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("readings", type=Path)
    parser.add_argument("--shell-g", type=float, required=True, help="Bare shell mass with shell-side fasteners")
    parser.add_argument("--carrier-g", type=float, required=True, help="Independent carrier and head mass, excluding movable ballast")
    parser.add_argument("--scale-error-g", type=float, required=True, help="One-sided error of each scale reading")
    parser.add_argument("--support-error-mm", type=float, required=True, help="One-sided error of either support coordinate")
    parser.add_argument("--profile", type=Path, required=True, help="New JSON profile for size_drivetrain.py")
    args = parser.parse_args()
    if not (all(map(isfinite, (args.shell_g, args.carrier_g, 5 * args.scale_error_g, 2 * args.support_error_mm))) and
            0 < args.scale_error_g < min(args.shell_g, args.carrier_g) and args.support_error_mm > 0):
        parser.error("Use positive masses and error bounds, with the scale error below either independently weighed mass")
    try:
        axes = summarize(read_trials(args.readings, args.scale_error_g, args.support_error_mm, args.carrier_g))
        profile = {"shell_g": args.shell_g, "carrier_with_head_no_ballast_g": args.carrier_g,
                   "cg_x_mm": axes["x"]["cg_mm"], "cg_z_mm": axes["z"]["cg_mm"]}
        if hypot(profile["cg_x_mm"], profile["cg_z_mm"]) > 175:
            raise ValueError("Check that CG coordinates are millimetres from the sphere centre")
        with args.profile.open("x", encoding="utf-8") as stream:
            stream.write(json.dumps(profile, indent=2) + "\n")
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    print(json.dumps({"profile": str(args.profile), "scale_error_g": args.scale_error_g,
                      "support_error_mm": args.support_error_mm, "axes": axes}, indent=2))


if __name__ == "__main__":
    main()
