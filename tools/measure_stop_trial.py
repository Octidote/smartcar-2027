"""Reduce one synchronized stop capture to a row for calibrate_stop_envelope.py."""

import argparse
import csv
from hashlib import file_digest
import json
from math import asin, atan2, degrees, hypot, isfinite, pi, remainder
from pathlib import Path

from align_odometry_video import VIDEO, read_csv
from calibrate_stop_envelope import CAUSES, DIRECTION_FIELDS, FIELDS, MOTIONS, PER_CELL
from check_odometry_trace import numbers


EVENTS = ("event", "time_ms", "margin_ms")
REQUIRED_EVENTS = ("trigger", "left_torque_off", "right_torque_off", "stationary")


def capture_reference(video, events):
    with video.open("rb") as video_file, events.open("rb") as events_file:
        video_hash = file_digest(video_file, "sha256").hexdigest()
        events_hash = file_digest(events_file, "sha256").hexdigest()
    return f"video-sha256={video_hash} events-sha256={events_hash} | {video} | {events}"


def load_events(path):
    events = {}
    for row in read_csv(path, EVENTS):
        event = row["event"]
        time, margin = numbers(row, "time_ms", "margin_ms")
        if event not in REQUIRED_EVENTS or event in events or time < 0 or margin <= 0:
            raise ValueError("Use each named event once, with a nonnegative time and positive error")
        events[event] = (time, margin)
    if events.keys() != set(REQUIRED_EVENTS):
        raise ValueError("Both torque cutoffs, trigger and stationary evidence are required")
    trigger, left, right, stopped = (events[key] for key in REQUIRED_EVENTS)
    if min(left[0] - left[1], right[0] - right[1]) < trigger[0] + trigger[1] or (
            stopped[0] - stopped[1] < max(left[0] + left[1], right[0] + right[1])):
        raise ValueError("Event intervals must show trigger before torque cutoff and cutoff before rest")
    return trigger, left, right, stopped


def load_trajectory(path):
    points = []
    for row in read_csv(path, VIDEO):
        time, timing, x, y, heading, position, heading_margin = numbers(row, *VIDEO)
        if (time < 0 or timing <= 0 or position < 0 or not 0 <= heading_margin <= pi or
                (points and time - timing <= points[-1][0] + points[-1][1])):
            raise ValueError("Use increasing, nonoverlapping video timestamps and valid position bounds")
        points.append((time, timing, x, y, position, heading, heading_margin))
    return points


def path_lengths(points):
    chords = 0.0
    point_error = 0.0
    for a, b in zip(points, points[1:]):
        chords += hypot(b[2] - a[2], b[3] - a[3])
        point_error += a[4] + b[4]
    return chords, point_error


def coast_bounds(path, rest, events, unseen_path_fraction):
    _, left, right, stopped = events
    off_low = max(left[0] - left[1], right[0] - right[1])
    off_high = max(left[0] + left[1], right[0] + right[1])
    first = max(i for i, p in enumerate(path) if p[0] + p[1] <= off_low)
    upper_path = path[first:] + rest[1:]
    chords, error = path_lengths(upper_path)
    inner = [p for p in path if p[0] - p[1] >= off_high and p[0] + p[1] <= stopped[0] - stopped[1]]
    lower = sum(max(0.0, hypot(b[2] - a[2], b[3] - a[3]) - a[4] - b[4]) for a, b in zip(inner, inner[1:]))
    return {"torque_off_time_ms": [off_low, off_high],
            "until_rest_ms": [stopped[0] - stopped[1] - off_high, stopped[0] + stopped[1] - off_low],
            "coast_path_mm": [1000 * lower, 1000 * (chords + error) * (1 + unseen_path_fraction)],
            "upper_path_video_ms": [upper_path[0][0], upper_path[-1][0]],
            "certainly_coasting_video_points": len(inner)}


def entry_speed_bounds(points, trigger, unseen_path_fraction, acceleration_bound):
    segments = []
    for a, b in zip(points, points[1:]):
        chord = hypot(b[2] - a[2], b[3] - a[3])
        position_error = a[4] + b[4]
        duration = b[0] - a[0]
        time_error = a[1] + b[1]
        low = max(0.0, chord - position_error) * 1e6 / (duration + time_error)
        high = (chord + position_error) * (1 + unseen_path_fraction) * 1e6 / (duration - time_error)
        segments.append((low, high))

    low = min(segment[0] for segment in segments)
    high = max(segment[1] for segment in segments)
    if acceleration_bound is not None:
        # The last interval's average bounds some point in that interval.
        # Its earliest possible start gives the longest time to the trigger.
        span_s = (trigger[0] + trigger[1] - (points[-2][0] - points[-2][1])) / 1000
        change = acceleration_bound * span_s
        low = min(low, max(0.0, segments[-1][0] - change))
        high = max(high, segments[-1][1] + change)
    return low, high


def reduce_trial(points, events, speed_start_ms, speed_end_ms, max_gap_ms, unseen_path_fraction,
                 rest_hold_ms, rest_max_mm, entry_accel_bound=None):
    trigger, left, right, stopped = events
    before = [i for i, p in enumerate(points) if p[0] + p[1] <= trigger[0] - trigger[1]]
    after = [i for i, p in enumerate(points) if p[0] - p[1] >= stopped[0] + stopped[1]]
    speed = [p for p in points if p[0] - p[1] >= speed_start_ms and p[0] + p[1] <= speed_end_ms]
    if (len(speed) < 2 or not before or not after or speed_end_ms > trigger[0] - trigger[1] or
            speed[-1][0] > points[before[-1]][0]):
        raise ValueError("Need a measured steady-speed window before the trigger and video through confirmed rest")

    if trigger[0] + trigger[1] - (speed[-1][0] - speed[-1][1]) > max_gap_ms:
        raise ValueError("The steady-speed window must include a sample within the declared interval before trigger")
    rest_start = points[after[0]]
    rest_end = next((i for i in after[1:] if points[i][0] - points[i][1] >=
                     rest_start[0] + rest_start[1] + rest_hold_ms), None)
    if rest_end is None:
        raise ValueError("Video ends before the required stationary observation interval")
    rest = points[after[0]:rest_end + 1]
    rest_x, rest_y, rest_error = rest_start[2:5]
    for p in rest[1:]:
        displacement = hypot(p[2] - rest_x, p[3] - rest_y)
        position_error = rest_error + p[4]
        if displacement > position_error or displacement + position_error > rest_max_mm * 0.001:
            raise ValueError("Video does not confirm the stationary displacement bound after the declared stop")

    path = points[before[-1]:after[0] + 1]
    for section in (speed, path, rest):
        gaps = [b[0] + b[1] - a[0] + a[1] for a, b in zip(section, section[1:])]
        if max(gaps) > max_gap_ms:
            raise ValueError("Video gap exceeds the declared measurement interval")

    low_speed, high_speed = entry_speed_bounds(speed, trigger, unseen_path_fraction, entry_accel_bound)
    distance, path_error = path_lengths(path)
    path_upper = (distance + path_error) * (1 + unseen_path_fraction)
    # Add the residual path uncertainty from the rest confirmation to the bound.
    rest_distance, rest_error = path_lengths(rest)
    path_upper += (rest_distance + rest_error) * (1 + unseen_path_fraction)
    latest_off = max(left[0], right[0])
    latest_off_upper = max(left[0] + left[1], right[0] + right[1])
    measurements = (low_speed, high_speed, trigger[0], latest_off, latest_off_upper - latest_off + trigger[1],
                    distance * 1000, (path_upper - distance) * 1000)
    return measurements, path, coast_bounds(path, rest, events, unseen_path_fraction)


def measure_direction(path, trigger, yaw_rate_bound, arc_margin_deg):
    reference = path[0][5]
    dt_ms = trigger[0] + trigger[1] - (path[0][0] - path[0][1])
    reference_margin = path[0][6] + yaw_rate_bound * dt_ms / 1000
    peak = 0.0
    worst = 0.0
    for a, b in zip(path, path[1:]):
        dx, dy = b[2] - a[2], b[3] - a[3]
        distance = hypot(dx, dy)
        point_error = a[4] + b[4]
        if distance <= point_error:
            # Direction is unresolved inside the endpoint measurement discs.
            worst = 90.0
            continue
        deviation = degrees(abs(remainder(atan2(dy, dx) - reference, pi)))
        uncertainty = degrees(asin(point_error / distance) + reference_margin) + arc_margin_deg
        peak = max(peak, deviation)
        worst = max(worst, min(90.0, deviation + uncertainty))
    return peak, max(1e-6, worst - peak)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path, help="Metric video points on the same time axis as the electrical events")
    parser.add_argument("events", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cause", choices=CAUSES, required=True)
    parser.add_argument("--target-mm-s", required=True, type=int)
    parser.add_argument("--attempt", required=True, type=int, choices=range(1, PER_CELL + 1))
    parser.add_argument("--speed-window-ms", nargs=2, required=True, type=float, metavar=("START", "END"))
    parser.add_argument("--max-gap-ms", required=True, type=float)
    parser.add_argument("--entry-accel-bound-mm-s2", type=float,
                        help="Measured acceleration/deceleration magnitude bound through the trigger")
    parser.add_argument("--unseen-path-fraction", required=True, type=float,
                        help="Measured allowance for the path between video points")
    parser.add_argument("--rest-hold-ms", type=float, default=200,
                        help="Minimum video confirmation after the first certainly post-stop sample (default 200 ms)")
    parser.add_argument("--rest-max-mm", type=float, default=2,
                        help="Maximum allowed displacement from that first sample, including position error (default 2 mm)")
    parser.add_argument("--motion", choices=MOTIONS, help="Include a directional stop measurement")
    parser.add_argument("--yaw-bound-rad-s", type=float, help="Measured upper bound between the last pre-trigger frame and trigger")
    parser.add_argument("--arc-margin-deg", type=float, help="Measured angle allowance for curved travel between video points")
    parser.add_argument("--report-coast", action="store_true", help="Print the post-cutoff travel bounds as JSON")
    args = parser.parse_args()
    start, end = args.speed_window_ms
    if not all(map(isfinite, (start, end, args.max_gap_ms, args.unseen_path_fraction))) or not (
            0 <= start < end and args.target_mm_s > 0 and args.max_gap_ms > 0 and args.unseen_path_fraction >= 0):
        parser.error("Use finite positive limits and an increasing steady-speed window")
    if not (isfinite(args.rest_hold_ms) and isfinite(args.rest_max_mm) and
            args.rest_hold_ms >= args.max_gap_ms and args.rest_max_mm > 0):
        parser.error("The stationary hold must be at least the video gap limit, with positive displacement tolerance")
    if args.entry_accel_bound_mm_s2 is not None and not (
            isfinite(args.entry_accel_bound_mm_s2) and args.entry_accel_bound_mm_s2 > 0):
        parser.error("Use a finite positive entry acceleration bound")
    if args.motion:
        if (args.yaw_bound_rad_s is None or not isfinite(args.yaw_bound_rad_s) or args.yaw_bound_rad_s <= 0 or
                args.arc_margin_deg is None or not 0 < args.arc_margin_deg <= 90):
            parser.error("Directional export needs a positive yaw-rate bound and a positive arc allowance up to 90 degrees")
    elif args.yaw_bound_rad_s is not None or args.arc_margin_deg is not None:
        parser.error("Pass --motion to export the directional fields")
    try:
        events = load_events(args.events)
        measurements, path, coast = reduce_trial(load_trajectory(args.video), events, start, end,
                                          args.max_gap_ms, args.unseen_path_fraction, args.rest_hold_ms, args.rest_max_mm,
                                          args.entry_accel_bound_mm_s2)
        low, high, _, _, _, path_mm, path_margin_mm = measurements
        if not 0.9 * args.target_mm_s <= low <= high <= 1.1 * args.target_mm_s:
            raise ValueError(f"Measured speed bracket {low:.1f}–{high:.1f} mm/s exceeds the target's ±10% band")
        if path_mm <= 0 or path_margin_mm <= 0:
            raise ValueError("The video does not resolve a nonzero stop path and margin")
        direction = (args.motion, *measure_direction(path, events[0], args.yaw_bound_rad_s, args.arc_margin_deg)) if args.motion else ()
        source = capture_reference(args.video, args.events)
        with args.output.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow((*FIELDS, *DIRECTION_FIELDS) if direction else FIELDS)
            writer.writerow((args.cause, args.target_mm_s, args.attempt, source, *measurements, *direction))
        if args.report_coast:
            print(json.dumps(coast, indent=2, allow_nan=False))
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
