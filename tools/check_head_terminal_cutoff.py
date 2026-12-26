"""Verify drive cutoff after a final head loss notification or silent head power loss."""

import argparse
import json
from math import isfinite
from pathlib import Path

from calibrate_head_link import (HEAD_LINK_TIMEOUT_MS, HEAD_MAX_SAMPLE_AGE_MS, HEAD_MIN_QUALITY,
                                 read_logic2_capture)
from check_drive_cutoff import falling_edges, read_logic_samples
from read_head_bench import FRAME


OUTPUTS = ("run_req", "drive_en_left", "drive_en_right")
CONTROL_PERIOD_MS = 5


def analyze(uart_path, logic_path, mode, transport_bound, error_ms, clock_ms, hold_ms, max_sample_ms):
    observations, wire = {}, {}
    records, diagnostics = read_logic2_capture(uart_path, observations, wire_details=wire)
    if diagnostics["body_rx_duplicate_frames"] or diagnostics["body_rx_unmatched_frames"]:
        raise ValueError("Capture contains duplicate or unmatched Body RX observations")
    if len(records) < 4:
        raise ValueError("Record at least four complete Head TX observations")

    last = records[-1]
    if mode == "alarm":
        previous = records[-2]
        step = (last[0] - previous[0]) % 65536
        if observations[last[0]][0] or last[3] != 0 or last[2] is None or not 3 <= step < 32768:
            raise ValueError("The final frame must be a received terminal loss notification with a sequence jump")
    else:
        previous = last
        if last[2] is None:
            raise ValueError("Record a clean final received observation before disconnecting head power")

    sequence, tx, rx, age = previous
    if (rx is None or not observations[sequence][0] or observations[sequence][2] < HEAD_MIN_QUALITY or
            age + transport_bound >= HEAD_MAX_SAMPLE_AGE_MS or rx - tx + error_ms > transport_bound):
        raise ValueError("The last observation before failure must be usable and within the calibrated transport bound")
    timeout_ms = min(HEAD_LINK_TIMEOUT_MS, HEAD_MAX_SAMPLE_AGE_MS - age - transport_bound)
    deadline = rx + timeout_ms

    # In alarm mode one old frame may have been abandoned while its prefix was on the wire.
    if mode == "alarm":
        last_tx_index = wire["complete_tx"][last[0]][0]
        expected_index = wire["complete_tx"][sequence][0] + FRAME.size
        partial = wire["partial_tx"]
        if partial and (len(partial) != 1 or partial[0][0] != expected_index or
                        last_tx_index - expected_index != len(partial[0][3]) or len(partial[0][3]) >= FRAME.size):
            raise ValueError("Unexpected incomplete Head TX data outside the abandoned observation")
        if wire["partial_rx"] and (not partial or len(wire["partial_rx"]) != 1 or
                                   not partial[0][3].startswith(wire["partial_rx"][0][3]) or
                                   not rx < wire["partial_rx"][0][1] < wire["partial_rx"][0][2] < last[2]):
            raise ValueError("Incomplete Body RX data does not match the abandoned observation")
        trigger_ms = last[2]
        if not rx + 2 * error_ms < trigger_ms or trigger_ms - last[1] + error_ms > transport_bound:
            raise ValueError("Alert must arrive after the last healthy frame and within the calibrated bound")
        if trigger_ms + 2 * (error_ms + clock_ms) + CONTROL_PERIOD_MS >= deadline:
            raise ValueError("Alert must arrive at least a full tick before possible timeout")
        trigger_margin_ms = error_ms
    else:
        if wire["partial_tx"] or wire["partial_rx"]:
            raise ValueError("Capture complete frames before the power cut for the silent fallback trial")
        trigger_ms = deadline
        trigger_margin_ms = error_ms + clock_ms

    if any(other_rx is not None and other_rx >= rx for other_seq, _, other_rx, _ in records
           if other_seq not in (sequence, last[0])):
        raise ValueError("Unexpected reordered receive frames near the terminal event")
    times_s, levels = read_logic_samples(logic_path, OUTPUTS)
    times = [time * 1000 for time in times_s]
    if not times[0] < rx - error_ms or max(b - a for a, b in zip(times, times[1:])) > max_sample_ms + 1e-8:
        raise ValueError("Digital samples must start before the last healthy frame and meet the sample interval limit")

    latest_trigger_ms = trigger_ms + trigger_margin_ms
    if mode == "alarm":
        earliest_off_ms = latest_trigger_ms
        latest_off_ms = latest_trigger_ms + clock_ms + CONTROL_PERIOD_MS
    else:
        earliest_off_ms = trigger_ms - trigger_margin_ms
        latest_off_ms = latest_trigger_ms + CONTROL_PERIOD_MS

    issues, edges = [], {}
    for name, states in levels.items():
        falls = falling_edges(states)
        if not states[0] or len(falls) != 1 or states[-1]:
            issues.append(f"{name} must start high, fall once and stay low")
            continue
        edge = falls[0]
        lower, upper = times[edge - 1] - error_ms, times[edge] + error_ms
        edges[name] = [lower, upper]
        if lower < earliest_off_ms:
            issues.append(f"{name} could not be shown to fall after the event")
        if upper > latest_off_ms:
            issues.append(f"{name} missed cutoff timing")
        if times[-1] - error_ms - upper < hold_ms:
            issues.append(f"{name} did not show the required low hold")

    return {"passed": not issues, "mode": mode, "last_healthy_sequence": sequence,
            "last_healthy_body_rx_ms": rx, "terminal_body_rx_ms": last[2] if mode == "alarm" else None,
            "last_healthy_timeout_ms": timeout_ms, "cutoff_reference_ms": trigger_ms,
            "cutoff_acceptance_ms": [earliest_off_ms, latest_off_ms],
            "fall_intervals_ms": edges, "issues": issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uart", type=Path, help="Logic 2 Data Table with Head TX and Body RX")
    parser.add_argument("logic", type=Path, help="Same capture clock, CSV with time_s and three digital outputs")
    parser.add_argument("--mode", choices=("alarm", "silence"), required=True)
    parser.add_argument("--transport-bound-ms", type=int, required=True)
    parser.add_argument("--error-ms", type=float, required=True, help="Upper measurement error on a timestamp")
    parser.add_argument("--receive-clock-ms", type=float, required=True, help="Bound on ISR timestamp error")
    parser.add_argument("--hold-ms", type=float, default=50)
    parser.add_argument("--max-sample-us", type=float, default=50)
    args = parser.parse_args()
    if (not all(map(isfinite, (args.error_ms, args.receive_clock_ms, args.hold_ms, args.max_sample_us))) or
            not 0 < args.error_ms < args.transport_bound_ms < HEAD_MAX_SAMPLE_AGE_MS or
            not 0 < args.receive_clock_ms < CONTROL_PERIOD_MS or
            args.hold_ms <= 0 or not 0 < args.max_sample_us < 1000):
        parser.error("Use finite positive timing margins, a transport bound below 100 ms and sub-ms sampling")
    try:
        result = analyze(args.uart, args.logic, args.mode, args.transport_bound_ms, args.error_ms,
                         args.receive_clock_ms, args.hold_ms, args.max_sample_us / 1000)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(not result["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
