"""Check surveyed lamp and starting positions and export navigation profiles."""

import argparse
from itertools import combinations
import json
from math import hypot, isfinite, pi, radians
from pathlib import Path

from build_body_bench import BENCH_FOOTPRINT_AND_MARGIN_M, ODOMETRY_FIELDS, validate_odometry_profile


def numbers(record, fields, label):
    if not isinstance(record, dict) or record.keys() != fields.keys():
        raise ValueError(f"{label} needs exactly {', '.join(fields)}")
    for name, (low, high) in fields.items():
        value = record[name]
        if type(value) not in (int, float) or not isfinite(value) or not low <= value <= high:
            raise ValueError(f"{label}.{name} must be between {low} and {high}")
    return [record[key] for key in fields]


POINT = {"x_m": (0, 20), "y_m": (0, 20), "x_error_m": (0, 1), "y_error_m": (0, 1)}
HEADING = {"heading_deg": (-180, 180), "heading_error_deg": (0, 180)}
LAMP_RADIUS_M = 0.13
LAMP_EDGE_MIN_M = 0.50


def distance_interval(first, second):
    ax, ay, aex, aey = first
    bx, by, bex, bey = second
    dx, dy = abs(bx - ax), abs(by - ay)
    ex, ey = aex + bex, aey + bey
    return [hypot(max(0.0, dx - ex), max(0.0, dy - ey)), hypot(dx + ex, dy + ey)]


def survey(config, competition=False, *, order=None, pair_gap_m=None):
    if not isinstance(config, dict) or config.keys() != {"field", "start", "lamps"}:
        raise ValueError("Survey needs field, start and lamps")
    width, length, dimension_error, line_error = numbers(config["field"], {
        "width_m": (0.5, 20), "length_m": (0.5, 20), "dimension_error_m": (0, 1),
        "boundary_error_m": (0, 1)}, "field")
    # A far edge can be displaced by both its measured length and its local line deviation.
    boundary_margin = dimension_error + line_error
    dimensions_pass = not competition or all(5 <= edge - dimension_error and edge + dimension_error <= 7
                                             for edge in (width, length))

    def edge_clearances(x, y, x_error, y_error, radius=0.0):
        margin = boundary_margin + radius
        return {"x_min": x - x_error - margin, "x_max": width - x - x_error - margin,
                "y_min": y - y_error - margin, "y_max": length - y - y_error - margin}

    x, y, x_error, y_error, heading, heading_error = numbers(config["start"], POINT | HEADING, "start")
    position_error = hypot(x_error, y_error)
    # The build uses a circular position bound, so use that same bound to check the anchor here.
    start_reserve = min(edge_clearances(x, y, position_error, position_error,
                                         BENCH_FOOTPRINT_AND_MARGIN_M).values())
    start = {"start_x_m": x, "start_y_m": y, "start_heading_rad": radians(heading),
             "start_position_error_m": position_error, "start_heading_error_rad": radians(heading_error)}
    start_pass = (start_reserve > 0 and boundary_margin < min(width, length) / 2 and
                  position_error < ODOMETRY_FIELDS["max_position_error_m"][1] and start["start_heading_error_rad"] < pi)

    lamps = config["lamps"]
    if not isinstance(lamps, dict) or not lamps or not lamps.keys() <= {"1", "2", "3", "4", "5"}:
        raise ValueError("Assign physical lamp IDs 1–5, with at least one lamp for a practice survey")
    entries = []
    coordinates = {}
    for lamp_id, lamp in sorted(lamps.items()):
        point = numbers(lamp, POINT, f"lamp {lamp_id}")
        coordinates[lamp_id] = point
        edges = edge_clearances(*point, LAMP_RADIUS_M)
        gap = min(edges.values())
        entries.append({"lamp": int(lamp_id), "edge_clearance_lower_m": gap,
                        "side_clearances_lower_m": edges,
                        "meets_competition_clearance": gap >= LAMP_EDGE_MIN_M})

    lamp_pass = all(item["edge_clearance_lower_m"] >= (LAMP_EDGE_MIN_M if competition else 0.0) for item in entries)
    pairs = []
    for a, b in combinations(coordinates, 2):
        distance_low, distance_high = distance_interval(coordinates[a], coordinates[b])
        pairs.append({"lamps": [int(a), int(b)], "cover_gap_m": [distance_low - 2 * LAMP_RADIUS_M,
                                                               distance_high - 2 * LAMP_RADIUS_M]})
    covers_separated = all(pair["cover_gap_m"][0] >= 0.0 for pair in pairs)
    pair_pass = pair_gap_m is None or all(pair["cover_gap_m"][0] >= pair_gap_m for pair in pairs)
    if pair_gap_m is not None and not pairs:
        raise ValueError("A lamp-to-lamp gap check needs at least two lamps")
    report = {
        "pass": dimensions_pass and start_pass and lamp_pass and covers_separated and pair_pass,
        "competition_geometry": competition,
        "dimensions_pass": dimensions_pass, "start_pass": start_pass, "start_reserve_lower_m": start_reserve,
        "lamp_clearance_pass": lamp_pass, "lamps": entries, "lamp_pairs": pairs,
        "lamp_cover_separation_pass": covers_separated,
        "team_lamp_gap_floor_m": pair_gap_m, "team_lamp_gap_pass": pair_pass if pair_gap_m is not None else None,
        "field_profile": {"width_m": width, "length_m": length, "boundary_margin_m": boundary_margin},
        "start": start,
    }
    if order is not None:
        if len(order) != len(coordinates) or set(order) != coordinates.keys():
            raise ValueError("List every surveyed lamp ID exactly once in --order")
        route_ids = ("start", *order)
        route_points = {"start": [x, y, x_error, y_error], **coordinates}
        legs = [{"from": a, "to": b, "straight_m": distance_interval(route_points[a], route_points[b])}
                for a, b in zip(route_ids, route_ids[1:])]
        report["practice_order"] = {"order": order, "legs": legs,
                                    "straight_total_m": [sum(leg["straight_m"][i] for leg in legs) for i in (0, 1)]}
    return report


def write_json(path, content):
    with path.open("x", encoding="utf-8") as output:
        json.dump(content, output, indent=2, allow_nan=False)
        output.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("survey", type=Path)
    parser.add_argument("--competition", action="store_true", help="Check the 5–7 m sides and 0.50 m lamp clearance")
    parser.add_argument("--order", help="Practice order of surveyed physical lamp IDs, for example 24315")
    parser.add_argument("--team-lamp-gap-m", type=float, help="Optional clearance above the default of no overlap")
    parser.add_argument("--field-profile", type=Path, help="Write a new field profile for the RT1186 build")
    parser.add_argument("--odometry-base", type=Path, help="Previously calibrated odometry to use with the surveyed start")
    parser.add_argument("--odometry-profile", type=Path, help="Write a new odometry profile with the surveyed start")
    args = parser.parse_args()
    if (args.odometry_base is None) != (args.odometry_profile is None):
        parser.error("Specify both --odometry-base and --odometry-profile to export odometry")
    if args.team_lamp_gap_m is not None and (not isfinite(args.team_lamp_gap_m) or args.team_lamp_gap_m < 0):
        parser.error("--team-lamp-gap-m must be finite and nonnegative")

    try:
        report = survey(json.loads(args.survey.read_text(encoding="utf-8-sig")), args.competition,
                        order=args.order, pair_gap_m=args.team_lamp_gap_m)
        if report["pass"]:
            odometry = None
            if args.odometry_base:
                odometry = json.loads(args.odometry_base.read_text(encoding="utf-8"))
                if not isinstance(odometry, dict) or not report["start"].keys() <= odometry.keys():
                    raise ValueError("Use a complete RT1186 odometry profile as the base")
                odometry.update(report["start"])
                field = report["field_profile"]
                validate_odometry_profile(odometry, (field["width_m"], field["length_m"]), field["boundary_margin_m"])
            outputs = [path.resolve() for path in (args.field_profile, args.odometry_profile) if path is not None]
            if len(set(outputs)) != len(outputs) or any(path.exists() for path in outputs):
                raise ValueError("Output paths must be distinct new files")
            if args.field_profile:
                write_json(args.field_profile, report["field_profile"])
            if odometry is not None:
                write_json(args.odometry_profile, odometry)
    except (OSError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(not report["pass"])


if __name__ == "__main__":
    raise SystemExit(main())
