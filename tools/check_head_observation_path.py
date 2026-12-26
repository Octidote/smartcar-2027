"""Locate missing beacon observations in a shared-clock head TX and body RX capture."""

import argparse
from collections import Counter
from hashlib import file_digest, sha256
import json
from math import isfinite
from pathlib import Path

from calibrate_head_link import (HEAD_LINK_TIMEOUT_MS, HEAD_LOCK_FRAMES, HEAD_MAX_SAMPLE_AGE_MS,
                                 HEAD_MIN_QUALITY, read_logic2_capture)
from read_head_bench import FRAME
from read_navigation_trace import read_trace


TRACE_COUNTERS = ("head_uart_errors", "head_bad_candidates", "head_rejected_frames")
BODY_HOLD = 4  # BodyMode in firmware/body/mission.h.
TRACE_FIELDS = ("index", "elapsed_ms", "head_sequence", "head_rx_age_ms", "head_age_ms", "head_quality",
                "head_fresh", "detected", "head_lock_frames", "reference_valid", "gate_requested",
                "mode", "guard", "stop_input", "field_overspeed", "field_cap_mps")


def sequence_order(records, transport_bound):
    arrivals = sorted((rx, sequence, age) for sequence, _, rx, age in records if rx is not None)
    if any(a[0] == b[0] for a, b in zip(arrivals, arrivals[1:])):
        raise ValueError("Receive timestamps do not resolve the arrival order")
    accepted = set()
    last = None
    for _, sequence, age in arrivals:
        if last is None or 0 < (sequence - last) % 65536 < 32768:
            accepted.add(sequence)
            # The firmware does not advance its sequence anchor when configured age is exceeded.
            if age + transport_bound < HEAD_MAX_SAMPLE_AGE_MS:
                last = sequence
    return accepted


def arrival_status(sequence, tx, rx, age, accepted, transport_bound, error_ms):
    if rx is None:
        return "missing_at_body"
    if sequence not in accepted:
        return "out_of_sequence"
    delay = rx - tx
    limit = HEAD_MAX_SAMPLE_AGE_MS - age
    if transport_bound >= limit or delay - error_ms >= limit:
        return "expired"
    if delay - error_ms > transport_bound:
        return "over_transport_bound"
    if delay + error_ms >= limit or delay + error_ms > transport_bound:
        return "timing_uncertain"
    return "within_bound"


def head_capture_gaps(surroundings, observations, tx_frames):
    losses = {}
    for before, after in zip(surroundings, surroundings[1:]):
        previous, current = before[0], after[0]
        step = (current - previous) % 65536
        previous_index, previous_end = tx_frames[previous]
        current_index, _ = tx_frames[current]
        skipped_bytes = current_index - previous_index - FRAME.size
        if after[1] < previous_end - 1e-6:
            raise ValueError("Head TX observations overlap on the wire")
        if step == 1 and skipped_bytes == 0:
            continue
        # The head firmware advances by three for an explicit no-detection
        # frame and may abandon bytes from one queued observation.
        if step == 3 and after[3] == 0 and not observations[current][0] and 0 <= skipped_bytes < FRAME.size:
            losses[current] = {"sequence": current, "head_tx_ms": after[1],
                               "skipped_sequence_numbers": 2, "preceding_unframed_tx_bytes": skipped_bytes}
            continue
        raise ValueError("The head TX capture has incomplete sequence coverage around the selected interval")
    return losses


def trace_alignment(trace, wire, observations, transport_bound, clock_error):
    """Bound the logic-analyzer clock minus the trace clock using observed RX timings."""
    offsets = {}
    unpaired = {}
    for row in trace:
        sequence = row["head_sequence"]
        elapsed = row["head_rx_age_ms"]
        if elapsed is None:
            continue
        trace_rx = row["elapsed_ms"] - elapsed
        if sequence not in wire:
            if sequence in unpaired and unpaired[sequence] != trace_rx:
                raise ValueError(f"Trace receive time changed for sequence {sequence}")
            unpaired[sequence] = trace_rx
            continue
        _, _, rx, age = wire[sequence]
        if rx is None:
            raise ValueError(f"Trace consumed sequence {sequence}, which is absent at Body RX")
        detected, bearing, quality = observations[sequence]
        if (row["detected"], row["bearing_cdeg"], row["head_quality"], row["head_age_ms"]) != (
                detected, bearing, quality, min(0xffff, age + elapsed + transport_bound)):
            raise ValueError(f"Trace observation {sequence} does not match the paired UART frame and transport bound")
        offset = rx - trace_rx
        if sequence in offsets and abs(offset - offsets[sequence]) > 1e-6:
            raise ValueError(f"Trace receive time changed for sequence {sequence}")
        offsets[sequence] = offset
    if len(offsets) < 2:
        raise ValueError("Need at least two distinct matched observations to align the trace and UART capture")
    lower, upper = max(offsets.values()) - clock_error, min(offsets.values()) + clock_error
    if lower > upper + 1e-6:
        raise ValueError("Trace and UART clocks disagree beyond the stated alignment error")
    lower = min(lower, upper)
    tx_start = min(record[1] for record in wire.values())
    rx_end = max(record[2] for record in wire.values() if record[2] is not None)
    for sequence, trace_rx in unpaired.items():
        # A frame received near the opening boundary may already have been in flight.
        if tx_start + transport_bound <= trace_rx + lower and trace_rx + upper <= rx_end:
            raise ValueError(f"Trace consumed sequence {sequence}, which is absent from the overlapping UART capture")
    return lower, upper, set(offsets)


def trace_cutoff(trace, wire, observations, start, end, transport_bound, clock_error, cutoff_index):
    if trace[0]["session"] != 1 or any(field not in trace[0] for field in (*TRACE_COUNTERS, "head_lock_frames")):
        raise ValueError("Use a session-1 navigation trace in format version 5 or later")
    if cutoff_index is None:
        cutoff_index = next((row["index"] for row in trace if row["trigger"]), None)
    pair = next(((a, b) for a, b in zip(trace, trace[1:]) if b["index"] == cutoff_index), None)
    if pair is None or not pair[0]["gate_requested"] or pair[1]["gate_requested"]:
        raise ValueError("Select a trace index where the software drive request fell from 1 to 0")
    before, after = pair
    lower, upper, matches = trace_alignment(trace, wire, observations, transport_bound, clock_error)
    cutoff_bounds = [before["elapsed_ms"] + lower, after["elapsed_ms"] + upper]
    if not start <= cutoff_bounds[0] <= cutoff_bounds[1] <= end:
        raise ValueError("The selected UART window must contain the entire aligned drive-request transition")
    last_rx = None
    sequence = before["head_sequence"]
    if (before["head_fresh"] and before["detected"] and before["reference_valid"] and
            before["head_lock_frames"] >= HEAD_LOCK_FRAMES and before["head_quality"] >= HEAD_MIN_QUALITY and
            after["mode"] == BODY_HOLD and after["guard"] == 0 and not after["stop_input"] and
            not after["field_overspeed"] and
            before["head_rx_age_ms"] is not None and before["head_rx_age_ms"] < HEAD_LINK_TIMEOUT_MS and
            before["head_age_ms"] < HEAD_MAX_SAMPLE_AGE_MS and after["head_rx_age_ms"] is not None and
            after["head_sequence"] == sequence and not after["head_fresh"] and not after["head_lock_frames"] and
            (after["head_age_ms"] >= HEAD_MAX_SAMPLE_AGE_MS or after["head_rx_age_ms"] >= HEAD_LINK_TIMEOUT_MS) and
            all(after[key] == before[key] for key in TRACE_COUNTERS)):
        elapsed_rx = before["elapsed_ms"] - before["head_rx_age_ms"]
        lower_rx, upper_rx = elapsed_rx + lower, elapsed_rx + upper
        if (sequence in wire and wire[sequence][2] is not None and
                not any(lower_rx <= other_rx <= cutoff_bounds[1] for other, _, other_rx, _ in wire.values()
                        if other != sequence and other_rx is not None)):
            last_rx = {"sequence": sequence, "body_rx_logic_interval_ms": [lower_rx, upper_rx]}
    gate_restart = next((row for row in trace if row["index"] > after["index"] and row["gate_requested"]), None)
    rows = {"before": before, "first_low": after}
    if gate_restart:
        rows["first_restart"] = gate_restart
    return {
        "matched_clock_observations": len(matches),
        "trace_to_logic_offset_ms": [lower, upper],
        "drive_request_fall_logic_ms": cutoff_bounds,
        "trace_rows": {label: {**{key: row[key] for key in TRACE_FIELDS},
                               "uart_rx_verified": row["head_sequence"] in matches and row["head_rx_age_ms"] is not None}
                       for label, row in rows.items()},
        "counter_changes_at_fall": {key: (after[key] - before[key]) % 2**32 for key in TRACE_COUNTERS},
        "last_valid_reception_before_timeout": last_rx,
    }


def analyze(path, start_ms, end_ms, transport_bound, error_ms, *, trace=None, clock_error=None, cutoff_index=None,
            sustained_link_cut=False):
    observations = {}
    wire_details = {}
    records, diagnostics = read_logic2_capture(path, observations, wire_details=wire_details)
    if diagnostics["body_rx_unmatched_frames"]:
        raise ValueError("Capture contains unmatched Body RX frames; check the export and wiring")
    selected = [record for record in records if start_ms <= record[1] <= end_ms]
    if not selected or not records[0][1] < start_ms < end_ms < records[-1][1]:
        raise ValueError("Record head transmissions before, during and after the selected interval")
    first = records.index(selected[0])
    surroundings = records[first - 1:first + len(selected) + 1]
    acquisition_losses = head_capture_gaps(surroundings, observations, wire_details["complete_tx"])
    expected_partial_tx = {wire_details["complete_tx"][sequence][0] - loss["preceding_unframed_tx_bytes"]
                           for sequence, loss in acquisition_losses.items() if loss["preceding_unframed_tx_bytes"]}
    partial_tx = wire_details["partial_tx"]
    if {index for index, *_ in partial_tx} != expected_partial_tx:
        raise ValueError("Capture contains unexplained incomplete UART frames; check the export and wiring")
    for _, _, rx_end, prefix in wire_details["partial_rx"]:
        matched = next((item for item in partial_tx if item[1] <= rx_end + error_ms and item[3].startswith(prefix)), None)
        if matched is None:
            raise ValueError("Body RX contains incomplete bytes that do not match a head capture interruption")
        partial_tx.remove(matched)
    tail_deadline = end_ms + transport_bound + error_ms
    if sustained_link_cut:
        if trace is None or records[-1][1] < tail_deadline:
            raise ValueError("A sustained link cut needs a frozen trace and Head TX coverage beyond the transport budget")
    elif not any(rx is not None and rx >= tail_deadline for _, tx, rx, _ in records if tx > end_ms):
        raise ValueError("Capture a later body RX frame beyond the selected interval and transport budget")

    accepted = sequence_order(records, transport_bound)

    def observation_frame(record):
        sequence, tx, rx, age = record
        detected, bearing, quality = observations[sequence]
        source = "capture_loss" if sequence in acquisition_losses else (
            "not_detected" if not detected else "low_quality" if quality < HEAD_MIN_QUALITY else "detected")
        arrival = arrival_status(sequence, tx, rx, age, accepted, transport_bound, error_ms)
        return {"sequence": sequence, "head_tx_ms": tx, "body_rx_ms": rx, "head_sample_age_ms": age,
                "head": source, "body_transport": arrival, "quality": quality,
                "bearing_deg": bearing / 100 if detected else None}

    frames = [observation_frame(record) for record in selected]
    pairs = Counter((frame["head"], frame["body_transport"]) for frame in frames)
    report = {
        "interval_ms": [start_ms, end_ms], "transport_bound_ms": transport_bound, "transport_error_ms": error_ms,
        "observations": len(frames),
        "counts": [{"head": source, "body_transport": arrival, "count": count}
                   for (source, arrival), count in sorted(pairs.items())],
        "uart_diagnostics": diagnostics, "head_capture_losses": list(acquisition_losses.values()), "frames": frames,
    }
    if trace is not None:
        wire = {record[0]: record for record in records}
        cutoff = trace_cutoff(trace, wire, observations, start_ms, end_ms, transport_bound, clock_error, cutoff_index)
        if sustained_link_cut:
            last = cutoff["last_valid_reception_before_timeout"]
            if last is None:
                raise ValueError("Sustained link cut lacks a verified last usable reception and firmware timeout")
            last_record = wire[last["sequence"]]
            last_rx = last_record[2]
            if observation_frame(last_record)["body_transport"] != "within_bound":
                raise ValueError("The last usable reception is outside the validated transport timing")
            extra_rx = [rx for _, _, rx, _ in records if rx is not None]
            extra_rx.extend(wire_details["duplicate_rx_times"])
            extra_rx.extend(rx_end for _, _, rx_end, _ in wire_details["partial_rx"])
            if any(rx > last_rx for rx in extra_rx):
                raise ValueError("Body RX was active again after the last usable reception; keep the link cut asserted")
            report["sustained_link_cut"] = {"last_body_rx_ms": last_rx, "head_tx_coverage_through_ms": records[-1][1]}
        observed = {frame["sequence"]: frame for frame in frames}
        for row in cutoff["trace_rows"].values():
            sequence = row["head_sequence"]
            row["uart_observation_in_window"] = observed.get(sequence)
            row["matched_uart_observation"] = observation_frame(wire[sequence]) if row["uart_rx_verified"] else None
        report["navigation_cutoff"] = cutoff
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="Logic 2 Data Table with Head TX and Body RX decoders")
    parser.add_argument("--window-ms", type=float, nargs=2, metavar=("START", "END"), required=True)
    parser.add_argument("--transport-bound-ms", type=float, required=True,
                        help="Transport estimate plus uncertainty from the matching link profile")
    parser.add_argument("--transport-error-ms", type=float, required=True,
                        help="Measurement error bound on the time difference from Head TX to Body RX")
    parser.add_argument("--trace", type=Path, help="Frozen session-1 navigation trace from this run")
    parser.add_argument("--trace-clock-error-ms", type=float,
                        help="Bound on RX timestamp error including ISR delay, quantization and relative clock drift")
    parser.add_argument("--cutoff-index", type=int, help="First drive-request-low index; default uses the trace trigger")
    parser.add_argument("--sustained-link-cut", action="store_true",
                        help="Prove a held interruption with continued Head TX and no later Body RX; requires --trace")
    args = parser.parse_args()
    start, end = args.window_ms
    bound, error = args.transport_bound_ms, args.transport_error_ms
    if (not all(map(isfinite, (start, end, bound, error))) or not 0 <= start < end or
            not 0 < error < bound < HEAD_MAX_SAMPLE_AGE_MS):
        parser.error("Use an increasing nonnegative window and 0 < transport error < bound < 100 ms")
    clock_error = args.trace_clock_error_ms
    if args.trace is not None:
        if clock_error is None or not isfinite(clock_error) or not 0 < clock_error < 100 or not bound.is_integer():
            parser.error("Trace alignment requires a positive finite clock error below 100 ms and the integer firmware bound")
    elif clock_error is not None or args.cutoff_index is not None or args.sustained_link_cut:
        parser.error("Trace alignment options require --trace")
    try:
        trace_bytes = args.trace.read_bytes() if args.trace is not None else None
        trace = read_trace(trace_bytes) if trace_bytes is not None else None
        report = analyze(args.capture, start, end, bound, error, trace=trace, clock_error=clock_error,
                         cutoff_index=args.cutoff_index, sustained_link_cut=args.sustained_link_cut)
        if args.sustained_link_cut:
            with args.capture.open("rb") as capture:
                report["sustained_link_cut"]["uart_capture_sha256"] = file_digest(capture, "sha256").hexdigest()
            report["sustained_link_cut"]["navigation_trace_sha256"] = sha256(trace_bytes).hexdigest()
    except (OSError, ValueError) as cause:
        parser.error(str(cause))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
