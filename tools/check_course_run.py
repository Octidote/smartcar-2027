"""Score five-beacon practice runs and compare matched trials."""

import argparse
import csv
from hashlib import sha256
import json
from math import isfinite, pi
from pathlib import Path

from align_odometry_video import ANCHORS, VIDEO, anchor_intervals, controller_time, read_csv
from build_body_bench import read_field_profile
from check_odometry_trace import ODOM_VALID, edge_clearances, field_intervals, field_reserve, matched_field_status, numbers
from read_navigation_trace import read_trace


FIELDS = ("event", "lamp", "time_ms", "margin_ms", "source")
LAMPS = 5
DEFAULT_ORDER = tuple(range(1, LAMPS + 1))
STOP_EVENTS = ("stop_request", "drive_off", "stationary")
PAIR_FIELDS = ("pair", "layout", "order", "baseline_csv", "candidate_csv")
VIDEO_PAIR_FIELDS = (*PAIR_FIELDS, "field_profile", "baseline_video", "candidate_video",
                     "baseline_footprint_m", "candidate_footprint_m", "baseline_speed_bound_mps", "candidate_speed_bound_mps")
PASSAGE_PAIR_FIELDS = (*VIDEO_PAIR_FIELDS, "baseline_passage_video", "candidate_passage_video", "off_lag_ms")
BODY_STOPPED = 5
BODY_FAULT = 6
ODOM_ERROR_LIMIT = 3
HEAD_LOCK_FRAMES = 3
CONTROL_PERIOD_MS = 5
# BenchGuard in firmware/body/rt1186_bench.c, ordered by bit number.
GUARD_FLAGS = (
    "fault_n_low", "safe_loop_open", "not_armed", "imu_unhealthy_or_stale",
    "permission_withdrawn", "head_link_lost", "driver_power_lost", "encoder_invalid",
    "start_timeout", "wheel_loop_fault", "navigation_output_fault",
)
GUARD_KNOWN_MASK = (1 << len(GUARD_FLAGS)) - 1
# WheelFault in firmware/body/wheel_drive.h, ordered by code.
WHEEL_FAULTS = (
    "none", "config", "encoder", "reverse_timeout", "left_stall", "right_stall",
    "output", "left_wrong_direction", "right_wrong_direction",
)


def timed_events(order):
    return [(event, lamp) for lamp in order for event in ("on", "off")]


def lamp_order(value):
    if len(value) != LAMPS or set(value) != set("12345"):
        raise argparse.ArgumentTypeError("Use each of the lamp IDs 1–5 once, for example 24315")
    return tuple(map(int, value))


def prepare(path, order=DEFAULT_ORDER, include_stop=False):
    with path.open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        writer.writerows((*event, "", "", "") for event in timed_events(order))
        if include_stop:
            writer.writerows((event, "", "", "", "") for event in STOP_EVENTS)


def read_events(path, lamp_events, other_events):
    events = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError("Use the five-beacon event sheet")
        for row in reader:
            try:
                event = row["event"]
                lamp = int(row["lamp"]) if row["lamp"] else None
                if None in row or event not in (*lamp_events, *other_events):
                    raise ValueError("unexpected event or field")
                is_lamp_event = event in lamp_events
                if (is_lamp_event and lamp not in DEFAULT_ORDER) or (not is_lamp_event and lamp is not None):
                    raise ValueError(f"lamp IDs are 1–5 for {', '.join(lamp_events)}; leave other lamp cells empty")
                if not any(row[key] for key in FIELDS[2:]):
                    continue
                time, margin = float(row["time_ms"]), float(row["margin_ms"])
                if not all(isfinite(value) and value >= 0 for value in (time, margin)):
                    raise ValueError("timestamps and margins must be finite and nonnegative")
                if not (row["source"] or "").strip():
                    raise ValueError("completed events need a controller record or video reference")
                if events and time < events[-1][2]:
                    raise ValueError("events are out of time order")
                events.append((event, lamp, time, margin))
            except (TypeError, ValueError) as error:
                raise ValueError(f"Row {reader.line_num}: {error}") from error
    return events


def read_run(path):
    return read_events(path, ("on", "off"), ("abort", *STOP_EVENTS))


def interval(start, end):
    duration = end[2] - start[2]
    uncertainty = start[3] + end[3]
    return [max(0, duration - uncertainty), duration + uncertainty]


def sum_intervals(intervals):
    return [sum(bounds) for bounds in zip(*intervals, strict=True)]


def stop_summary(records, finish, limits=None):
    known = {}
    for record in records:
        action = record[0]
        if len(known) >= len(STOP_EVENTS) or action != STOP_EVENTS[len(known)]:
            raise ValueError("expected stop_request, drive_off, stationary in order after the final lamp")
        known[action] = record
    request, disable, rest = (known.get(event) for event in STOP_EVENTS)
    report = {
        "status": "recorded" if rest else "incomplete" if known else "unrecorded",
        "final_off_to_request_ms": interval(finish, request) if request else None,
        "request_to_drive_off_ms": interval(request, disable) if request and disable else None,
        "request_to_stationary_ms": interval(request, rest) if request and rest else None,
    }
    if limits is not None:
        results = {}
        for name, maximum in zip(("final_off_to_request_ms", "request_to_drive_off_ms", "request_to_stationary_ms"),
                                 limits, strict=True):
            measured = report[name]
            status = ("unrecorded" if measured is None else "pass" if measured[1] <= maximum
                      else "fail" if measured[0] > maximum else "inconclusive")
            results[name] = {"limit_ms": maximum, "status": status}
        report["acceptance"] = {"pass": all(result["status"] == "pass" for result in results.values()),
                                "checks": results}
    return report


def score(events, order=DEFAULT_ORDER, require_stop=False, stop_limits=None):
    expected = timed_events(order)
    lights = []
    switches = []
    for index, record in enumerate(events[:len(expected)]):
        if record[0] == "abort":
            if index != len(events) - 1:
                raise ValueError("abort must end an unfinished run")
            break
        if record[:2] != expected[index]:
            raise ValueError("unexpected lamp or duplicate event in controller sequence")
        if record[0] == "off":
            if record[2] <= events[index - 1][2]:
                raise ValueError("lamp off must be measurable after lamp on")
            light = {"lamp": record[1], "on_to_off_ms": interval(events[index - 1], record)}
            if lights:
                switches.append(interval(events[index - 2], events[index - 1]))
            light["from_previous_off_to_on_ms"] = switches[-1] if lights else None
            lights.append(light)
    complete = len(lights) == LAMPS
    finish = events[len(expected) - 1] if complete else None
    result = {
        "status": "complete" if complete else ("aborted" if events and events[-1][0] == "abort" else "incomplete"),
        "lamps_completed": len(lights),
        "lap_time_ms": interval(events[0], finish) if complete else None,
        "completed_lamp_time_ms": sum_intervals([light["on_to_off_ms"] for light in lights]) if lights else None,
        "completed_lamp_switch_time_ms": sum_intervals(switches) if switches else None,
        "lights": lights,
    }
    if require_stop or stop_limits is not None or len(events) > len(expected):
        result["stop"] = stop_summary(events[len(expected):], finish, stop_limits)
    return result


def verify_lamp_passages(events, video_events, off_lag_ms):
    """Match controller events to independently annotated video on the same clock."""
    if not isfinite(off_lag_ms) or off_lag_ms < 0:
        raise ValueError("Controller off lag must be finite and nonnegative")
    if not video_events:
        return {"pass": False, "status": "unrecorded", "lights": []}
    if video_events[0][0] != "move" or any(row[0] == "move" for row in video_events[1:]):
        raise ValueError("Passage video needs one move event followed by passage start/end pairs")
    movement = video_events[0]
    passages = {lamp: [] for lamp in DEFAULT_ORDER}
    pending = {}
    for record in video_events[1:]:
        action, lamp = record[:2]
        if action == "enter" and lamp not in pending:
            pending[lamp] = record
        elif action == "exit" and lamp in pending and record[2] > pending[lamp][2]:
            passages[lamp].append((pending.pop(lamp), record))
        else:
            raise ValueError(f"Lamp {lamp} needs ordered enter/exit pairs")
    if pending:
        raise ValueError("Passage video ends before a recorded lamp passage exits")

    start_verified = bool(events and events[0][0] == "on" and
                          movement[2] > events[0][2] and event_bounds(movement)[0] >= event_bounds(events[0])[1])
    lights = []
    for index, off in enumerate(events):
        if off[0] != "off":
            continue
        on = events[index - 1]
        lamp = off[1]
        off_low, off_high = event_bounds(off)
        confirmed = []
        possible = []
        for passage_index, (enter, exit) in enumerate(passages[lamp], 1):
            enter_low, enter_high = event_bounds(enter)
            exit_low, exit_high = event_bounds(exit)
            if (enter_high < exit_low and off_low >= max(event_bounds(on)[1], event_bounds(movement)[1], enter_high)
                    and off_high <= exit_low + off_lag_ms):
                confirmed.append(passage_index)
            if off_high >= enter_low and off_low <= exit_high + off_lag_ms:
                possible.append(passage_index)
        status = "verified" if len(confirmed) == len(possible) == 1 else "inconclusive" if possible else "unmatched"
        lights.append({"lamp": lamp, "off_time_ms": off[2], "off_bounds_ms": [off_low, off_high], "status": status,
                       "confirmed_passages": confirmed, "possible_passages": possible,
                       "video_passage_bounds_ms": [[event_bounds(enter), event_bounds(exit)]
                                                   for enter, exit in passages[lamp]]})
    return {"start_verified": start_verified, "first_movement_bounds_ms": event_bounds(movement),
            "first_light_bounds_ms": event_bounds(events[0]) if events and events[0][0] == "on" else None,
            "off_lag_ms": off_lag_ms, "passages_observed_by_lamp": {lamp: len(rows) for lamp, rows in passages.items()},
            "lights": lights,
            "pass": start_verified and len(lights) == LAMPS and all(light["status"] == "verified" for light in lights)}


def check_course_video(events, path, field, footprint, speed_bound):
    """Prove clearance over the controller-clock interval of a completed run."""
    if not all(isfinite(value) and value > 0 for value in (footprint, speed_bound)):
        raise ValueError("Video acceptance needs a positive footprint and speed bound")
    first_light = events[0]
    last_event = events[-1]
    start, end = event_bounds(first_light)[0], event_bounds(last_event)[1]
    if start < 0:
        raise ValueError("The first lamp timing interval extends before the shared capture clock")
    video = []
    for index, row in enumerate(read_csv(path, VIDEO), 1):
        time, margin, x, y, _, position_margin, heading_margin = numbers(row, *VIDEO)
        if (margin <= 0 or position_margin < 0 or not 0 <= heading_margin <= pi or time < 0 or
                (video and time - margin <= video[-1][0] + video[-1][1])):
            raise ValueError(f"Video sample {index} needs ordered time intervals and valid measurement errors")
        video.append((time, margin, x, y, position_margin))
    first_index = next((i for i in reversed(range(len(video))) if video[i][0] + video[i][1] <= start), None)
    last_index = next((i for i, sample in enumerate(video) if sample[0] - sample[1] >= end), None)
    if first_index is None or last_index is None or first_index >= last_index:
        return {"status": "incomplete_video_coverage", "pass": False, "required_controller_interval_ms": [start, end]}

    observations = []
    outside = []
    for index in range(first_index, last_index + 1):
        time, margin, x, y, position_margin = video[index]
        if (start <= time - margin and time + margin <= end and
                matched_field_status(x, y, position_margin, field, footprint)["result"] == "outside_or_touching"):
            outside.append(index + 1)
        # Refer every uncertain video observation to its nominal timestamp before
        # applying the between-sample travel bound.
        position_at_time_margin = position_margin + speed_bound * margin / 1000
        lower = edge_clearances(x, y, position_at_time_margin, position_at_time_margin, field, footprint)
        sample = {"index": index + 1, "elapsed_ms": time, "video_field": {"clearance_low_m": lower}}
        observations.append((sample, x, y, position_at_time_margin))
    clearance = field_intervals(observations, speed_bound)
    minimum = clearance["minimum_clearance"]
    passed = minimum["lower_m"] > 0
    return {"status": "clear" if passed else "outside_or_touching" if outside else "unconfirmed_clearance",
            "pass": passed, "required_controller_interval_ms": [start, end],
            "video_samples": len(observations), "footprint_m": footprint, "speed_bound_mps": speed_bound,
            "optically_observed_center_outside_or_touching": outside,
            "minimum_between_sample_clearance": minimum,
            "unconfirmed_intervals": [record for record in clearance["intervals"] if record["result"] != "clear"]}


def saved_ms(baseline, candidate):
    if baseline is None or candidate is None:
        return None
    return [baseline[0] - candidate[1], baseline[1] - candidate[0]]


def compare(path, require_stop, stop_limits=None):
    pairs = []
    seen_pairs, seen_captures, seen_videos, seen_passages = set(), set(), set(), set()
    completion = {"baseline": 0, "candidate": 0}
    stop_records = {"baseline": 0, "candidate": 0}
    completion_changes = {"gained": 0, "lost": 0}
    stop_accepted = {"baseline": 0, "candidate": 0}
    qualified_runs = {"baseline": 0, "candidate": 0}
    verified_runs = {"baseline": 0, "candidate": 0}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        fields = tuple(rows.fieldnames or ())
        if fields not in (PAIR_FIELDS, VIDEO_PAIR_FIELDS, PASSAGE_PAIR_FIELDS):
            raise ValueError("Use one of the documented comparison sheet headers")
        with_passages = fields == PASSAGE_PAIR_FIELDS
        with_video = fields != PAIR_FIELDS
        if with_video and (not require_stop or stop_limits is None):
            raise ValueError("Video comparison requires --with-stop and --stop-limits-ms")
        for row in rows:
            try:
                if None in row or not all(value and value.strip() for value in row.values()):
                    raise ValueError("Comparison row has a missing field")
                name, layout = row["pair"].strip(), row["layout"].strip()
                if name in seen_pairs:
                    raise ValueError("Comparison pair IDs must be unique")
                seen_pairs.add(name)
                order = lamp_order(row["order"].strip())
                field = read_field_profile(path.parent / row["field_profile"]) if with_video else None
                off_lag_ms = numbers(row, "off_lag_ms")[0] if with_passages else 0
                reports = {}
                for side in ("baseline", "candidate"):
                    capture = (path.parent / row[f"{side}_csv"]).resolve()
                    digest = sha256(capture.read_bytes()).digest()
                    if digest in seen_captures:
                        raise ValueError("Each comparison entry needs its own capture, including separately recorded sources")
                    seen_captures.add(digest)
                    events = read_run(capture)
                    if not events:
                        raise ValueError(f"{side} capture has no recorded events")
                    reports[side] = score(events, order, require_stop, stop_limits)
                    completion[side] += int(reports[side]["status"] == "complete")
                    stop_records[side] += int(reports[side].get("stop", {}).get("status") == "recorded")
                    stop_accepted[side] += int(reports[side].get("stop", {}).get("acceptance", {}).get("pass", False))
                    if with_video:
                        video_path = path.parent / row[f"{side}_video"]
                        video_digest = sha256(video_path.read_bytes()).digest()
                        if video_digest in seen_videos:
                            raise ValueError("Each comparison entry needs its own video measurements")
                        seen_videos.add(video_digest)
                        footprint, speed = numbers(row, f"{side}_footprint_m", f"{side}_speed_bound_mps")
                        report = reports[side]
                        video_report = (check_course_video(events, video_path, field, footprint, speed)
                                        if report["status"] == "complete" else
                                        {"status": "incomplete_lamp_sequence", "pass": False})
                        report["video_field_acceptance"] = video_report
                        report["qualified_run"] = report["stop"]["acceptance"]["pass"] and video_report["pass"]
                        qualified_runs[side] += int(report["qualified_run"])
                        if with_passages:
                            passage_path = path.parent / row[f"{side}_passage_video"]
                            passage_events = read_events(passage_path, ("enter", "exit"), ("move",))
                            digest = sha256(passage_path.read_bytes()).digest()
                            if passage_events and digest in seen_passages:
                                raise ValueError("Each comparison entry needs its own passage annotations")
                            if passage_events:
                                seen_passages.add(digest)
                            passage_report = verify_lamp_passages(events, passage_events, off_lag_ms)
                            report["passage_video_acceptance"] = passage_report
                            report["verified_run"] = report["qualified_run"] and passage_report["pass"]
                            verified_runs[side] += int(report["verified_run"])
                baseline, candidate = reports["baseline"], reports["candidate"]
                baseline_complete = baseline["status"] == "complete"
                candidate_complete = candidate["status"] == "complete"
                completion_changes["gained"] += int(candidate_complete and not baseline_complete)
                completion_changes["lost"] += int(baseline_complete and not candidate_complete)
                timing = None
                if baseline_complete and candidate_complete:
                    timing = {key: saved_ms(baseline[key], candidate[key]) for key in
                              ("lap_time_ms", "completed_lamp_time_ms", "completed_lamp_switch_time_ms")}
                    timing["light_time_ms"] = {
                        left["lamp"]: saved_ms(left["on_to_off_ms"], right["on_to_off_ms"])
                        for left, right in zip(baseline["lights"], candidate["lights"], strict=True)
                    }
                    for key in ("final_off_to_request_ms", "request_to_drive_off_ms", "request_to_stationary_ms"):
                        timing[key] = saved_ms(baseline.get("stop", {}).get(key), candidate.get("stop", {}).get(key))
                pairs.append({"pair": name, "layout": layout, "order": row["order"].strip(),
                              "baseline": baseline, "candidate": candidate, "saved_ms": timing})
            except (argparse.ArgumentTypeError, OSError, ValueError) as error:
                raise ValueError(f"Comparison row {rows.line_num}: {error}") from error
    if not pairs:
        raise ValueError("Comparison sheet needs at least one recorded pair")
    paired_timing = [pair["saved_ms"]["lap_time_ms"] for pair in pairs if pair["saved_ms"] is not None]
    qualified_timing = [pair["saved_ms"]["lap_time_ms"] for pair in pairs if pair["saved_ms"] is not None and
                        all(pair[side]["stop"]["acceptance"]["pass"] for side in stop_accepted)] if stop_limits else []
    field_and_stop_timing = [pair["saved_ms"]["lap_time_ms"] for pair in pairs if pair["saved_ms"] is not None and
                             all(pair[side]["qualified_run"] for side in qualified_runs)] if with_video else []
    lost_qualified_runs = sum(pair["baseline"]["qualified_run"] and not pair["candidate"]["qualified_run"]
                              for pair in pairs) if with_video else 0
    verified_timing = [pair["saved_ms"]["lap_time_ms"] for pair in pairs if pair["saved_ms"] is not None and
                       all(pair[side]["verified_run"] for side in verified_runs)] if with_passages else []
    lost_verified_runs = sum(pair["baseline"]["verified_run"] and not pair["candidate"]["verified_run"]
                             for pair in pairs) if with_passages else 0
    return {"pairs_total": len(pairs), "completed": completion, "completion_changes": completion_changes,
            "stop_records": stop_records,
            "both_complete": len(paired_timing),
            "clearly_faster_pairs": sum(low > 0 for low, _ in paired_timing),
            "clearly_slower_pairs": sum(high < 0 for _, high in paired_timing),
            **({"stop_accepted": stop_accepted, "both_stop_accepted": len(qualified_timing),
                "faster_with_accepted_stops": sum(low > 0 for low, _ in qualified_timing),
                "slower_with_accepted_stops": sum(high < 0 for _, high in qualified_timing)} if stop_limits else {}),
            **({"passed_stop_and_field": qualified_runs, "both_passed_stop_and_field": len(field_and_stop_timing),
                "qualified_runs_lost": lost_qualified_runs,
                "faster_with_accepted_stops_and_field": sum(low > 0 for low, _ in field_and_stop_timing),
                "slower_with_accepted_stops_and_field": sum(high < 0 for _, high in field_and_stop_timing)} if with_video else {}),
            **({"passed_passages_stop_and_field": verified_runs, "both_fully_verified": len(verified_timing),
                "verified_runs_lost": lost_verified_runs,
                "faster_verified_pairs": sum(low > 0 for low, _ in verified_timing),
                "slower_verified_pairs": sum(high < 0 for _, high in verified_timing)} if with_passages else {}),
            "pairs": pairs}


def lit_windows(events):
    windows = []
    for event, lamp, time, margin in events:
        if windows and windows[-1][2] is None and event != "on":
            windows[-1][2] = time - margin
        if event == "on":
            windows.append([lamp, time + margin, None])
    # An unfinished lamp has a confirmed beginning and an unknown ending.
    # The trace may continue beyond the supplied controller log.
    return [window for window in windows if window[2] is not None and window[1] < window[2]]


def handovers(events):
    return [(previous, next_event) for previous, next_event in zip(events, events[1:])
            if previous[0] == "off" and next_event[0] == "on"]


def event_bounds(event):
    return (event[2] - event[3], event[2] + event[3])


def handover_summary(switches, samples, windows):
    transitions = []
    for (previous, earlier), (current, later) in zip(samples, samples[1:]):
        if (earlier and later and current["index"] == previous["index"] + 1 and
                current["elapsed_ms"] - previous["elapsed_ms"] == CONTROL_PERIOD_MS and
                current["gate_requested"] != previous["gate_requested"]):
            transitions.append((current["gate_requested"], earlier[0], later[1]))
    summary = []
    for index, (off, on) in enumerate(switches, 1):
        off_lo, off_hi = event_bounds(off)
        on_lo, on_hi = event_bounds(on)
        on_end = next((end for lamp, _, end in windows if lamp == on[1]), None)
        dark = [(sample, t) for sample, t in samples if t and off_hi <= t[0] and t[1] < on_lo]
        first_low = next((t for sample, t in dark if not sample["gate_requested"]), None)
        cutoff = next(((lo, hi) for requested, lo, hi in transitions if not requested and
                       lo >= off_hi and hi < on_lo), None)
        restart = next(((lo, hi) for requested, lo, hi in transitions if requested and first_low is not None and
                        lo >= on_hi and on_end is not None and hi < on_end), None)
        summary.append({"gap_index": index, "from_lamp": off[1], "to_lamp": on[1],
                        "dark_gap_ms": interval(off, on), "confirmed_dark_samples": len(dark),
                        "dark_samples_with_drive_request": sum(s["gate_requested"] for s, _ in dark),
                        "off_to_first_observed_low_ms": [first_low[0] - off_hi, first_low[1] - off_lo] if first_low else None,
                        "off_to_first_cutoff_ms": [cutoff[0] - off_hi, cutoff[1] - off_lo] if cutoff else None,
                        "on_to_first_restart_ms": [restart[0] - on_hi, restart[1] - on_lo] if restart else None})
    return summary


def drive_observation(sample, reserve):
    if sample["gate_requested"]:
        return "drive_requested"
    if sample["stop_input"] or sample["mode"] == BODY_STOPPED:
        return "stop"
    if sample["wheel_fault"] or sample["mode"] == BODY_FAULT or not sample["healthy"]:
        return "fault_or_unhealthy"
    if not sample["start_permitted"]:
        return "permission_low"
    if sample["odometry"] == ODOM_ERROR_LIMIT:
        return "odometry_error_limit"
    if not sample["encoder_valid"] or sample["odometry"] != ODOM_VALID:
        return "odometry_or_encoder_invalid"
    if sample["field_overspeed"]:
        return "field_overspeed"
    if reserve is not None and min(reserve.values()) <= 0:
        return "field_position_reserve_exhausted"
    if not sample["head_fresh"]:
        return "head_observation_missing_or_stale"
    if not sample["detected"]:
        return "beacon_not_detected"
    if not sample["reference_valid"]:
        return "head_reference_invalid"
    if sample["field_cap_mps"] <= 0:
        return "field_speed_cap_zero"
    if 0 <= sample.get("head_lock_frames", -1) < HEAD_LOCK_FRAMES:
        return "head_relock"
    return "hold_other"


def diagnose(events, trace, anchors, field, order):
    result = score(events, order)
    windows = lit_windows(events)
    switches = handovers(events)
    dark_windows = [(event_bounds(off)[1], event_bounds(on)[0]) for off, on in switches]
    mapped_samples = []
    episodes = []
    trigger = None
    for rec in trace:
        time = controller_time(rec["elapsed_ms"], anchors)
        mapped_samples.append((rec, time))
        lamp = next((lamp for lamp, start, end in windows if time and start <= time[0] and time[1] < end), None)
        gap = next((index for index, (start, end) in enumerate(dark_windows, 1)
                    if time and start <= time[0] and time[1] < end), None)
        reserve = field_reserve(rec, field)
        cause = drive_observation(rec, reserve)
        guard, wheel_fault = rec["guard"], rec["wheel_fault"]
        latest = episodes[-1] if episodes else None
        if (latest and latest["lamp"] == lamp and latest["dark_gap_index"] == gap and latest["observation"] == cause
                and latest["drive_guard"]["bits"] == guard and latest["wheel_fault"]["code"] == wheel_fault
                and rec["index"] == latest["last_index"] + 1
                and rec["elapsed_ms"] - latest["last_trace_ms"] == CONTROL_PERIOD_MS):
            latest["last_index"] = rec["index"]
            latest["last_trace_ms"] = rec["elapsed_ms"]
            latest["last_controller_time_ms"] = time
            latest["samples"] += 1
        else:
            guard_flags = [name for bit, name in enumerate(GUARD_FLAGS) if guard & (1 << bit)]
            fault_name = WHEEL_FAULTS[wheel_fault] if wheel_fault < len(WHEEL_FAULTS) else "unknown"
            latest = {"lamp": lamp, "dark_gap_index": gap, "observation": cause,
                      "first_index": rec["index"], "last_index": rec["index"],
                      "first_trace_ms": rec["elapsed_ms"], "last_trace_ms": rec["elapsed_ms"],
                      "first_controller_time_ms": time, "last_controller_time_ms": time, "samples": 1,
                      "drive_guard": {"bits": guard, "flags": guard_flags, "unknown_bits": guard & ~GUARD_KNOWN_MASK},
                      "wheel_fault": {"code": wheel_fault, "name": fault_name},
                      "minimum_field_reserve_m": None}
            episodes.append(latest)
        if rec["trigger"]:
            trigger = {"index": rec["index"], "kind": rec["trigger"], "trace_ms": rec["elapsed_ms"],
                       "controller_time_ms": time, "lamp": lamp, "dark_gap_index": gap,
                       "drive_guard": latest["drive_guard"], "wheel_fault": latest["wheel_fault"]}
        if reserve is not None:
            minimum = latest["minimum_field_reserve_m"]
            latest["minimum_field_reserve_m"] = {key: min(value, minimum[key]) if minimum else value
                                                 for key, value in reserve.items()}
    result.update(trace_session=trace[0]["session"],
                  trace_trigger=trigger,
                  unassigned_samples=sum(episode["samples"] for episode in episodes
                                         if episode["lamp"] is None and episode["dark_gap_index"] is None),
                  lamp_handovers=handover_summary(switches, mapped_samples, windows),
                  drive_episodes=episodes)
    if result["lamps_completed"] < LAMPS:
        active = order[result["lamps_completed"]]
        result["next_uncompleted_lamp"] = active
        result["latest_on_lamp_hold"] = next((episode for episode in reversed(episodes)
                                              if episode["lamp"] == active and episode["observation"] != "drive_requested"),
                                             None)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "score", "compare", "diagnose"))
    parser.add_argument("capture", type=Path)
    parser.add_argument("--order", type=lamp_order, help="Physical lamp IDs for prepare or score (default: 12345)")
    parser.add_argument("--with-stop", action="store_true", help="Include or require evidence of the post-finish stop")
    parser.add_argument("--stop-limits-ms", nargs=3, type=float, metavar=("REQUEST", "DRIVE_OFF", "STATIONARY"),
                        help="With --with-stop, bound final-off to request and request to drive-off and rest")
    parser.add_argument("--trace", type=Path, help="Frozen RT1186 capture for diagnose")
    parser.add_argument("--anchors", type=Path, help="Two shared events in the controller and navigation clocks")
    parser.add_argument("--field-profile", type=Path, help="Surveyed dimensions and boundary margin for diagnose")
    parser.add_argument("--video", type=Path, help="Metric video points on the same clock as the events, for score")
    parser.add_argument("--passage-video", type=Path, help="Independent video annotations for first motion and lamp passages")
    parser.add_argument("--off-lag-ms", type=float, help="Verified upper bound on controller response after a passage")
    parser.add_argument("--footprint-m", type=float, help="Maximum measured horizontal radius of the vehicle")
    parser.add_argument("--speed-bound-mps", type=float, help="Measured upper bound on ball-centre speed between video points")
    args = parser.parse_args()
    if args.passage_video is not None and args.action != "score":
        parser.error("Passage video requires score")
    if args.off_lag_ms is not None and (args.passage_video is None or not isfinite(args.off_lag_ms) or args.off_lag_ms < 0):
        parser.error("A finite nonnegative off lag requires --passage-video")
    if args.stop_limits_ms is not None and (args.action not in ("score", "compare") or not args.with_stop or
                                          not all(isfinite(limit) and limit > 0 for limit in args.stop_limits_ms)):
        parser.error("Positive finite stop limits require score or compare with --with-stop")
    if args.action == "compare" and args.order is not None:
        parser.error("compare reads the order from every row of the comparison sheet")
    video_bounds = (args.footprint_m, args.speed_bound_mps)
    if args.video is not None:
        if (args.action != "score" or args.field_profile is None or
                not all(value is not None and isfinite(value) and value > 0 for value in video_bounds)):
            parser.error("Video acceptance requires score, --field-profile and positive footprint and speed bounds")
    elif any(value is not None for value in video_bounds):
        parser.error("Video footprint and speed bounds require --video")
    if args.action == "diagnose":
        if args.trace is None or args.anchors is None or args.with_stop:
            parser.error("diagnose requires --trace and --anchors")
    elif args.trace or args.anchors or (args.field_profile and args.video is None):
        parser.error("--trace and --anchors require diagnose; --field-profile also supports score with --video")
    order = args.order or DEFAULT_ORDER
    try:
        if args.action == "prepare":
            prepare(args.capture, order, args.with_stop)
            return 0
        if args.action == "diagnose":
            events = read_run(args.capture)
            if not events:
                raise ValueError("Record lamp controller events for the same run")
            trace = read_trace(args.trace.read_bytes())
            anchors = anchor_intervals(trace, read_csv(args.anchors, ANCHORS))
            field = read_field_profile(args.field_profile) if args.field_profile else None
            print(json.dumps(diagnose(events, trace, anchors, field, order), indent=2, allow_nan=False))
            return 0
        if args.action == "compare":
            report = compare(args.capture, args.with_stop, args.stop_limits_ms)
        else:
            events = read_run(args.capture)
            report = score(events, order, args.with_stop, args.stop_limits_ms)
            if args.passage_video is not None:
                video_events = read_events(args.passage_video, ("enter", "exit"), ("move",))
                report["passage_video_acceptance"] = verify_lamp_passages(events, video_events, args.off_lag_ms or 0)
            if args.video is not None:
                field = read_field_profile(args.field_profile)
                report["video_field_acceptance"] = (check_course_video(events, args.video, field, *video_bounds)
                                                     if report["status"] == "complete" else
                                                     {"status": "incomplete_lamp_sequence", "pass": False})
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    if args.action == "compare":
        confirmed = report["stop_accepted"] if args.stop_limits_ms else report["stop_records"]
        if "passed_passages_stop_and_field" in report:
            return int(report["verified_runs_lost"] or report["completed"] != report["passed_passages_stop_and_field"] or
                       not report["both_fully_verified"])
        if "passed_stop_and_field" in report:
            return int(report["qualified_runs_lost"] or report["completed"] != report["passed_stop_and_field"] or
                       not report["both_passed_stop_and_field"])
        return int(args.with_stop and report["completed"] != confirmed)
    if args.video is not None and not report["video_field_acceptance"]["pass"]:
        return 1
    if args.passage_video is not None and not report["passage_video_acceptance"]["pass"]:
        return 1
    if args.stop_limits_ms:
        return int(report["status"] != "complete" or not report["stop"]["acceptance"]["pass"])
    return int(report["status"] != "complete" or (args.with_stop and report["stop"]["status"] != "recorded"))


if __name__ == "__main__":
    raise SystemExit(main())
