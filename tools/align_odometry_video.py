"""Match timestamped video measurements to a frozen RT1186 navigation trace."""

import argparse
from bisect import bisect_left
import csv
from math import isfinite, pi
from pathlib import Path

from check_odometry_trace import MEASUREMENTS, numbers
from read_navigation_trace import read_trace


ANCHORS = ("index", "video_ms", "video_margin_ms", "trace_margin_ms")
VIDEO = ("video_ms", "video_margin_ms", *MEASUREMENTS[2:])


def read_csv(path, fields):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != fields:
            raise ValueError(f"{path.name} needs columns {', '.join(fields)}")
        records = list(reader)
    if not records or any(None in row or any(value is None for value in row.values()) for row in records):
        raise ValueError(f"{path.name} contains no observations or irregular rows")
    return records


def anchor_intervals(trace, rows):
    times = {rec["index"]: rec["elapsed_ms"] for rec in trace}
    if len(rows) != 2:
        raise ValueError("Use two measured common events bracketing the video observations")
    anchors = []
    for row in rows:
        index = int(row["index"])
        video_ms, video_margin_ms, trace_margin_ms = numbers(row, *ANCHORS[1:])
        if index not in times or video_ms < 0 or video_margin_ms <= 0 or trace_margin_ms <= 0:
            raise ValueError("Anchor needs a valid trace index, video time, and positive timing margins")
        trace_ms = times[index]
        anchors.append((video_ms - video_margin_ms, video_ms + video_margin_ms,
                        trace_ms - trace_margin_ms, trace_ms + trace_margin_ms))
    start, end = anchors
    if start[1] >= end[0] or start[3] >= end[2]:
        raise ValueError("Anchor uncertainty intervals overlap or events are out of order")
    return start, end


def controller_time(sample_ms, anchors):
    start, end = anchors
    if not start[3] <= sample_ms <= end[2]:
        return None
    # Invert the bracketed clock mapping used for video-to-trace checks.
    fraction_low = (sample_ms - start[3]) / (end[3] - start[3])
    fraction_high = (sample_ms - start[2]) / (end[2] - start[2])
    return (start[0] + fraction_low * (end[0] - start[0]),
            start[1] + fraction_high * (end[1] - start[1]))


def align(trace, anchors, video, speed_limit, yaw_limit):
    start, end = anchors
    times = [rec["elapsed_ms"] for rec in trace]
    matched = []
    previous_sample = -1
    previous_video = -1.0
    for row in video:
        video_ms, uncertainty, x, y, heading, pos_margin, yaw_margin = numbers(row, *VIDEO)
        if video_ms <= previous_video or uncertainty <= 0 or pos_margin < 0 or not 0 <= yaw_margin <= pi:
            raise ValueError("Video times must increase with positive timing error and valid pose margins")
        previous_video = video_ms
        lo, hi = video_ms - uncertainty, video_ms + uncertainty
        if lo < start[1] or hi > end[0]:
            raise ValueError("Video observation is outside the confirmed interval between the anchors")

        # All times are bracketed, so affine interpolation is monotonic in
        # both trace endpoints and antitone in both video endpoints.
        frac_low = (lo - start[1]) / (end[1] - start[1])
        frac_high = (hi - start[0]) / (end[0] - start[0])
        trace_lo = start[2] + frac_low * (end[2] - start[2])
        trace_hi = start[3] + frac_high * (end[3] - start[3])
        if trace_lo < times[0] or trace_hi > times[-1]:
            raise ValueError("Observation uncertainty extends outside the frozen trace")
        midpoint = (trace_lo + trace_hi) / 2
        following = min(len(times) - 1, bisect_left(times, midpoint))
        chosen = min((max(0, following - 1), following), key=lambda i: abs(times[i] - midpoint))
        if chosen <= previous_sample:
            raise ValueError("Two observations select the same trace sample or time order is invalid")
        previous_sample = chosen
        record = trace[chosen]
        offset_s = max(abs(times[chosen] - trace_lo), abs(trace_hi - times[chosen])) / 1000
        matched.append((record["session"], record["index"], x, y, heading,
                        pos_margin + speed_limit * offset_s, min(pi, yaw_margin + yaw_limit * offset_s)))
    return matched


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("anchors", type=Path)
    parser.add_argument("video", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed-bound-mps", required=True, type=float)
    parser.add_argument("--yaw-bound-rad-s", required=True, type=float)
    args = parser.parse_args()
    if any(not isfinite(value) or value <= 0 for value in (args.speed_bound_mps, args.yaw_bound_rad_s)):
        parser.error("Use finite positive bounds on the actual speed and yaw rate")
    try:
        trace = read_trace(args.trace.read_bytes())
        anchors = anchor_intervals(trace, read_csv(args.anchors, ANCHORS))
        matched = align(trace, anchors, read_csv(args.video, VIDEO), args.speed_bound_mps, args.yaw_bound_rad_s)
        with args.output.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(MEASUREMENTS)
            writer.writerows(matched)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"Matched {len(matched)} video observations to session {trace[0]['session']}")


if __name__ == "__main__":
    main()
