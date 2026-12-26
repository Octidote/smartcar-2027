"""Verify the mode-3 UART fault replay against a frozen navigation trace."""

import argparse
import json
from math import isfinite
from pathlib import Path

from align_odometry_video import ANCHORS, anchor_intervals, controller_time, read_csv
from calibrate_head_link import HEAD_LOCK_FRAMES, HEAD_MAX_SAMPLE_AGE_MS, inspect_outage
from read_navigation_trace import REJECTION_COLUMNS, read_trace


def check(samples, queued=False):
    if samples[0]["session"] != 1 or not set(REJECTION_COLUMNS) <= samples[0].keys():
        raise ValueError("Use a session 1 mode-3 trace in format 5 or later")
    off = next((i for i, row in enumerate(samples) if row["trigger"] == "hold"), None)
    if off is None or off == 0:
        raise ValueError("Capture must contain the automatic HOLD trigger and preceding samples")
    before, cutoff = samples[off - 1:off + 1]
    last_good = next((i for i, row in enumerate(samples[:off]) if row["head_sequence"] == 12), None)
    first_recovery_sequence = 16 if queued else 13
    recovered = [next((i for i, row in enumerate(samples[off + 1:], off + 1)
                       if row["head_sequence"] == seq), None)
                 for seq in range(first_recovery_sequence, first_recovery_sequence + 3)]
    if last_good is None or None in recovered:
        raise ValueError("Capture must contain the last initial frame and all three recovery frames")
    first, second, third = recovered
    issues = []
    if not (before["gate_requested"] and not cutoff["gate_requested"] and not cutoff["head_fresh"]):
        issues.append("No observed drive-request falling edge with expired reception")
    age_before, age_at_cutoff = before["head_rx_age_ms"], cutoff["head_rx_age_ms"]
    if (cutoff["head_sequence"] != 12 or before["head_sequence"] != 12
            or age_before is None or age_at_cutoff is None or not age_before < 80 <= age_at_cutoff < 85):
        issues.append("Cutoff did not occur at the first 5 ms tick after receive age reached 80 ms")
    gaps = [b["elapsed_ms"] - a["elapsed_ms"]
            for a, b in zip(samples[last_good:third], samples[last_good + 1:third + 1], strict=True)]
    if any(gap != 5 for gap in gaps):
        issues.append("Missing or irregular 5 ms samples during the measurement interval")
    prior, restart = samples[last_good], samples[third]
    if any(row["head_uart_errors"] != prior["head_uart_errors"] for row in samples[last_good:third + 1]):
        issues.append("UART hardware error interfered with the intended frame-only replay")
    bad_count = restart["head_bad_candidates"] - prior["head_bad_candidates"]
    rejected = restart["head_rejected_frames"] - prior["head_rejected_frames"]
    if queued:
        queued_samples = [row for row in samples[off + 1:first] if 13 <= row["head_sequence"] <= 15]
        if not queued_samples or queued_samples[-1]["head_sequence"] != 15:
            issues.append("The trace must show delivery through the final queued sequence")
        if any(row["head_lock_frames"] > 1 for row in queued_samples):
            issues.append("Queued frames advanced the lock")
        if bad_count != 0 or rejected != 0:
            issues.append("Frame rejection interfered with the queued replay")
    elif bad_count < 1 or rejected != 3:
        issues.append("Expected at least one bad candidate and exactly three rejected frames")
    if not off < first < second < third or [samples[i]["head_lock_frames"] for i in recovered] != [1, 2, 3]:
        issues.append("The three recovery frames did not establish lock in sequence")
    if any(row["gate_requested"] for row in samples[off:third]) or not restart["gate_requested"]:
        issues.append("Drive request must remain off through the first two recovery frames")
    if any(row["left_effort"] != 0 or row["right_effort"] != 0 for row in samples[off:third]):
        issues.append("Both modeled motor efforts must remain zero during HOLD")
    if any(row["guard"] or row["stop_input"] or not row["start_permitted"] or row["odometry"] != 1
           for row in samples[last_good:third + 1]):
        issues.append("Another guard, loss of permission, or invalid odometry affected the replay")
    return {
        "passed": not issues,
        "cutoff_index": cutoff["index"],
        "receive_age_at_cutoff_ms": cutoff["head_rx_age_ms"],
        "recovery_indices": [samples[i]["index"] for i in recovered],
        "bad_candidates": bad_count,
        "rejected_frames": rejected,
        "issues": issues,
    }


def check_wireless(samples, outcome, arrivals, anchors, error_ms, clock_ms, *, accepted_frames, transport_bound):
    if samples[0]["session"] != 1 or not set(REJECTION_COLUMNS) <= samples[0].keys():
        raise ValueError("Use a session 1 mode-3 trace in format 5 or later")
    issues = []
    gaps = outcome["outages"]
    if len(gaps) != 1 or not outcome["recovered_after_last_timeout"]:
        raise ValueError("Use one confirmed outage with a timely three-frame recovery in this trace")
    gap = gaps[0]
    if not gap["locked_before_gap"]:
        issues.append("No confirmed lock before the outage in the UART capture")
    if outcome["overdue_lock_candidates"] or outcome["delayed_lock_candidates"]:
        issues.append("Delayed or overdue UART frames could contribute to a lock")
    if any(outcome[key] for key in ("head_tx_unframed_bytes", "body_rx_unframed_bytes", "body_rx_unmatched_frames",
                                   "body_rx_duplicate_frames", "head_tx_sequence_gaps")):
        issues.append("Incomplete, duplicated or unmatched UART observations")

    off = next((i for i, row in enumerate(samples) if row["trigger"] == "hold"), None)
    if off is None or off == 0:
        raise ValueError("Capture must include the drive request before the automatic HOLD trigger")
    restart = next((i for i in range(off + 1, len(samples)) if samples[i]["gate_requested"]), None)
    if restart is None:
        raise ValueError("Capture must include the first drive request after HOLD")
    before, cutoff, resuming = samples[off - 1], samples[off], samples[restart]
    span = samples[off - 1:restart + 1]
    if not before["gate_requested"] or cutoff["gate_requested"] or cutoff["head_fresh"]:
        issues.append("No observed drive request falling edge with expired reception")
    if (before["head_sequence"] != gap["last_sequence_before_gap"] or
            cutoff["head_sequence"] != gap["last_sequence_before_gap"] or
            before["head_lock_frames"] != HEAD_LOCK_FRAMES):
        issues.append("Trace cutoff does not match the last locked observation before the UART outage")
    if any(b["elapsed_ms"] - a["elapsed_ms"] != 5 or b["index"] != a["index"] + 1 for a, b in zip(span, span[1:])):
        issues.append("Missing or irregular 5 ms control samples around the outage")
    if any(row["left_effort"] != 0 or row["right_effort"] != 0 for row in samples[off:restart]):
        issues.append("Both motor effort requests must be zero during HOLD")
    if any(row["guard"] or row["stop_input"] or not row["start_permitted"] or
           (row["gate_requested"] and not row["reference_valid"]) or
           row["odometry"] != 1 or row["head_uart_errors"] != before["head_uart_errors"]
           for row in span):
        issues.append("Another guard, invalid odometry, missing reference or UART hardware error affected the result")

    cutoff_time = controller_time(cutoff["elapsed_ms"], anchors)
    restart_time = controller_time(resuming["elapsed_ms"], anchors)
    if cutoff_time is None or restart_time is None:
        raise ValueError("The clock anchors must bracket both cutoff and restart")
    deadline = gap["last_rx_before_gap_ms"] + gap["effective_timeout_ms"]
    # Intersect the allowed deadline windows for every receive timestamp
    # consistent with the UART capture and the receiver's timing margin.
    timing_margin = error_ms + clock_ms
    cutoff_window = [deadline + timing_margin, deadline - timing_margin + 5.0]
    if cutoff_time[0] < cutoff_window[0] or cutoff_time[1] > cutoff_window[1]:
        issues.append("Cutoff interval is outside the frame deadline and one-control-tick window")
    relock_rx = gap["timely_relock_rx_ms"]
    restart_after_relock = [restart_time[0] - relock_rx - error_ms, restart_time[1] - relock_rx + error_ms]
    if restart_after_relock[0] < 0 or resuming["head_lock_frames"] != HEAD_LOCK_FRAMES:
        issues.append("Could not confirm the first drive request followed three timely observations")
    restart_rx = arrivals.get(resuming["head_sequence"])
    if (restart_rx is None or restart_rx < relock_rx or restart_time[0] < restart_rx + error_ms or
            resuming["head_sequence"] not in outcome["timely_lock_sequences"]):
        issues.append("The restarting trace sequence does not match a confirmed timely UART arrival")
    observation_issues = []
    for row in span:
        sequence = row["head_sequence"]
        receive_age = row["head_rx_age_ms"]
        observation = accepted_frames.get(sequence)
        if observation is None or receive_age is None:
            observation_issues.append({"index": row["index"], "sequence": sequence, "reason": "no accepted UART observation"})
            continue
        expected_age = min(65535, observation["sample_age_ms"] + receive_age + transport_bound)
        if (row["detected"], row["bearing_cdeg"], row["head_quality"], row["head_age_ms"]) != (
                observation["detected"], observation["bearing_cdeg"], observation["quality"], expected_age):
            observation_issues.append({"index": row["index"], "sequence": sequence, "reason": "optical payload or age differs"})
        inferred_rx = controller_time(row["elapsed_ms"] - receive_age, anchors)
        if inferred_rx is None:
            observation_issues.append({"index": row["index"], "sequence": sequence, "reason": "clock anchors do not bracket reception"})
        elif not inferred_rx[0] - timing_margin <= observation["rx_ms"] <= inferred_rx[1] + timing_margin:
            observation_issues.append({"index": row["index"], "sequence": sequence, "reason": "receive time does not match"})
    if observation_issues:
        issues.append("Trace observations do not match the UART payload and receive time throughout the outage")
    return {"passed": not issues, "outage": gap, "cutoff_index": cutoff["index"],
            "cutoff_capture_ms": cutoff_time, "cutoff_acceptance_ms": cutoff_window,
            "restart_index": resuming["index"], "restart_capture_ms": restart_time,
            "restart_sequence": resuming["head_sequence"], "restart_after_relock_ms": restart_after_relock,
            "observation_mismatches": observation_issues, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dump", type=Path, help="Frozen mode-3 binary dump after replay_head_bench.py")
    parser.add_argument("--queued", action="store_true", help="Verify the queued-frame replay")
    parser.add_argument("--wireless", type=Path, help="Logic 2 Head TX and Body RX capture from the same test")
    parser.add_argument("--anchors", type=Path, help="Two trace-to-Logic 2 clock anchors, using the standard alignment CSV format")
    parser.add_argument("--head-link-profile", type=Path, help="Head link timing JSON used by the body firmware")
    parser.add_argument("--error-ms", type=float, help="Logic 2 frame timestamp measurement margin")
    parser.add_argument("--receive-clock-ms", type=float, help="Bound on UART delivery/1 ms timestamp quantization at the receiver")
    args = parser.parse_args()
    wireless_options = (args.anchors, args.head_link_profile, args.error_ms, args.receive_clock_ms)
    if args.wireless is None and any(option is not None for option in wireless_options):
        parser.error("Wireless capture options require --wireless")
    if args.wireless is not None and (args.queued or any(option is None for option in wireless_options)):
        parser.error("--wireless requires anchors, the head-link profile and both timing margins")
    try:
        samples = read_trace(args.dump.read_bytes())
        if args.wireless is not None:
            if any(not isfinite(value) or not 0 < value < HEAD_MAX_SAMPLE_AGE_MS
                   for value in (args.error_ms, args.receive_clock_ms)):
                raise ValueError("Use finite positive timing margins below 100 ms")
            profile = json.loads(args.head_link_profile.read_text(encoding="utf-8"))
            if (not isinstance(profile, dict) or set(profile) != {"transport_ms", "uncertainty_ms"} or
                    any(type(value) is not int or value < 0 for value in profile.values()) or
                    sum(profile.values()) >= HEAD_MAX_SAMPLE_AGE_MS):
                raise ValueError("Invalid head-link timing profile")
            anchors = anchor_intervals(samples, read_csv(args.anchors, ANCHORS))
            arrivals = {}
            transport_bound = sum(profile.values())
            accepted_frames = {}
            outcome = inspect_outage(args.wireless, args.error_ms, transport_bound, arrivals, accepted_frames=accepted_frames)
            report = check_wireless(samples, outcome, arrivals, anchors, args.error_ms, args.receive_clock_ms,
                                    accepted_frames=accepted_frames, transport_bound=transport_bound)
        else:
            report = check(samples, queued=args.queued)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    return int(not report["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
