"""Calibrate transport timing from paired head and body timestamps on one clock."""

import argparse
import csv
from hashlib import sha256
import json
from math import ceil, floor, isfinite
from pathlib import Path
from statistics import median

from read_head_bench import FRAME, indexed_frames


# Match firmware/body/params.h.
HEAD_LOCK_MIN_INTERVAL_MS = 3
HEAD_LINK_TIMEOUT_MS = 80
HEAD_MAX_SAMPLE_AGE_MS = 100
HEAD_LOCK_FRAMES = 3
HEAD_MIN_QUALITY = 55
HEAD_LOCK_MAX_CHANGE_CDEG = 4500


def accepted_arrivals(arrivals):
    """Apply the body's sequence-order check in receive-time order."""
    accepted = []
    last_sequence = None
    for rx, sequence in sorted(arrivals, key=lambda arrival: arrival[0]):
        if last_sequence is None or 0 < (sequence - last_sequence) % 65536 < 32768:
            accepted.append(rx)
            last_sequence = sequence
    return accepted


def read_capture(path):
    records = []
    previous = None
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if rows.fieldnames != ["sequence", "tx_ms", "rx_ms"]:
            raise ValueError("Expected sequence,tx_ms,rx_ms on a common clock")
        for row in rows:
            try:
                if None in row or any(value is None for value in row.values()):
                    raise ValueError("Expected exactly three columns, with an empty receive time for losses")
                sequence = int(row["sequence"])
                tx = float(row["tx_ms"])
                rx = float(row["rx_ms"]) if row["rx_ms"] else None
                if not 0 <= sequence <= 65535 or not isfinite(tx) or tx < 0:
                    raise ValueError("Invalid sequence or transmit time")
                if previous and (sequence != (previous[0] + 1) % 65536 or tx <= previous[1]):
                    raise ValueError("List every transmitted sequence in order, including missing packets")
                if rx is not None and (not isfinite(rx) or rx < tx):
                    raise ValueError("Receive time must follow transmit time")
            except (TypeError, ValueError) as cause:
                raise ValueError(f"row {rows.line_num}: {cause}") from cause
            previous = sequence, tx
            records.append((sequence, tx, rx, None))
    return records, {}


def unframed_runs(timing, spans):
    previous = 0
    for start, end in (*spans, (len(timing), len(timing))):
        if start > previous:
            chunk = timing[previous:start]
            yield previous, chunk[0][0], chunk[-1][1], bytes(item[2] for item in chunk)
        previous = end


def read_logic2_capture(path, observations=None, *, wire_details=None):
    """Pair checked observations from two UART decoders on one capture clock."""
    channels = {name: [] for name in ("Head TX", "Body RX")}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        columns = set(rows.fieldnames or ())
        if not {"name", "type", "start_time", "duration"}.issubset(columns) or not columns & {"data", "value"}:
            raise ValueError("Export the Logic 2 data table with name,type,start_time,duration and hexadecimal bytes")
        for row in rows:
            if row["name"] not in channels:
                continue
            try:
                value = row.get("data") or row.get("value") or ""
                if row["type"] != "data" or not value.lower().startswith("0x"):
                    raise ValueError("Expected a UART data byte in hexadecimal")
                byte = int(value, 16)
                start = 1000 * float(row["start_time"])
                duration = 1000 * float(row["duration"])
                end = start + duration
                if not isfinite(end) or start < 0 or duration <= 0 or not 0 <= byte <= 255:
                    raise ValueError("Invalid UART byte or timestamp")
                channels[row["name"]].append((start, end, byte))
            except (TypeError, ValueError) as cause:
                raise ValueError(f"row {rows.line_num} ({row['name']}): {cause}") from cause

    for name, timing in channels.items():
        timing.sort()
        if any(a[0] == b[0] for a, b in zip(timing, timing[1:])):
            raise ValueError(f"Duplicate byte timestamps on {name}")
    tx_timing, rx_timing = channels["Head TX"], channels["Body RX"]
    tx_bytes = bytes(byte for _, _, byte in tx_timing)
    rx_bytes = bytes(byte for _, _, byte in rx_timing)
    transmitted = {}
    tx_spans, rx_spans = [], []
    complete_tx = {}
    for index, packet, [observation] in indexed_frames((tx_bytes,)):
        sequence = observation[0]
        if sequence in transmitted:
            raise ValueError("Repeated Head TX sequence. Use one continuous run shorter than a sequence cycle")
        transmitted[sequence] = (packet, tx_timing[index][0], tx_timing[index + FRAME.size - 1][1], observation[4])
        if observations is not None:
            observations[sequence] = (bool(observation[1]), round(observation[2] * 100), observation[3])
        if wire_details is not None:
            complete_tx[sequence] = (index, tx_timing[index + FRAME.size - 1][1])
            tx_spans.append((index, index + FRAME.size))
    if not transmitted:
        raise ValueError("No complete observations on Head TX; check decoder names, wiring, and export range")

    received = {}
    duplicate_rx_times = []
    duplicates = unexpected = 0
    for index, packet, [observation] in indexed_frames((rx_bytes,)):
        if wire_details is not None:
            rx_spans.append((index, index + FRAME.size))
        sequence = observation[0]
        rx = rx_timing[index + FRAME.size - 1][1]
        if sequence not in transmitted or packet != transmitted[sequence][0] or rx + 1e-6 < transmitted[sequence][2]:
            unexpected += 1
        elif sequence in received:
            duplicates += 1
            if wire_details is not None:
                duplicate_rx_times.append(rx)
        else:
            received[sequence] = rx

    if wire_details is not None:
        wire_details.update(complete_tx=complete_tx, partial_tx=list(unframed_runs(tx_timing, tx_spans)),
                            partial_rx=list(unframed_runs(rx_timing, rx_spans)),
                            duplicate_rx_times=duplicate_rx_times)
    records = [(sequence, tx, received.get(sequence), age) for sequence, (_, tx, _, age) in transmitted.items()]
    return records, {
        "head_tx_unframed_bytes": len(tx_bytes) - len(transmitted) * FRAME.size,
        "body_rx_unframed_bytes": len(rx_bytes) - (len(received) + duplicates + unexpected) * FRAME.size,
        "body_rx_duplicate_frames": duplicates, "body_rx_unmatched_frames": unexpected,
    }


def summarize_capture(path, records, diagnostics):
    delays, arrivals = [], []
    lost = largest_sequence_gap = loss_run = longest_loss_run = 0
    previous_sequence = None
    sample_ages = []
    for sequence, tx, rx, age in records:
        if previous_sequence is not None:
            advance = (sequence - previous_sequence) % 65536
            if not 0 < advance < 32768:
                raise ValueError("Head TX sequences must move forward within a single run")
            largest_sequence_gap = max(largest_sequence_gap, advance - 1)
        previous_sequence = sequence
        if rx is None:
            lost += 1
            loss_run += 1
            longest_loss_run = max(longest_loss_run, loss_run)
        else:
            delays.append(rx - tx)
            arrivals.append((rx, sequence))
            if age is not None:
                sample_ages.append(age)
            loss_run = 0
    if len(delays) < 30:
        raise ValueError("At least 30 delivered packets are needed per capture")
    accepted = accepted_arrivals(arrivals)
    gaps = [round(b - a, 6) for a, b in zip(accepted, accepted[1:])]
    delays.sort()
    return delays, {
        "capture": str(path), "transmitted": len(records), "received": len(delays), "lost": lost,
        "loss_fraction": lost / len(records),
        "largest_head_tx_sequence_gap": largest_sequence_gap,
        "longest_consecutive_loss": longest_loss_run,
        "reordered_pairs": sum(b[0] < a[0] for a, b in zip(arrivals, arrivals[1:])),
        "sequence_rejected": len(arrivals) - len(accepted),
        "arrival_intervals_under_2ms": sum(gap < 2 for gap in gaps),
        "arrival_intervals_under_3ms": sum(gap < HEAD_LOCK_MIN_INTERVAL_MS for gap in gaps),
        "short_arrival_fraction": sum(gap < HEAD_LOCK_MIN_INTERVAL_MS for gap in gaps) / len(gaps) if gaps else None,
        "arrival_intervals_at_least_80ms": sum(gap >= HEAD_LINK_TIMEOUT_MS for gap in gaps),
        "longest_arrival_interval_ms": max(gaps, default=None),
        "first_tx_to_first_rx_ms": accepted[0] - records[0][1],
        "silence_at_last_tx_ms": max(0.0, round(records[-1][1] - accepted[-1], 6)),
        "min_transport_ms": delays[0], "p95_transport_ms": delays[ceil(0.95 * len(delays)) - 1],
        "p99_transport_ms": delays[ceil(0.99 * len(delays)) - 1], "max_transport_ms": delays[-1],
        "max_head_sample_age_ms": max(sample_ages, default=None),
        **diagnostics,
    }


def inspect_outage(path, error_ms, transport_bound, arrivals_by_sequence=None, *, accepted_frames=None):
    """Check RF recovery and find late observations that could contribute to a lock."""
    observations = {}
    records, diagnostics = read_logic2_capture(path, observations)
    if arrivals_by_sequence is not None:
        arrivals_by_sequence.update((sequence, rx) for sequence, _, rx, _ in records if rx is not None)
    # Keep the accepted sequence order, as the receiver does.
    arrived = sorted((rx, sequence, tx, age) for sequence, tx, rx, age in records if rx is not None)
    previous = None
    had_gap = False
    possible_lock = []
    proven_run = 0
    timely_sequences = set()
    timely_evidence = []
    timeout_recorded = False
    outages = []
    overdue_lock_candidates = []
    delayed_lock_candidates = []

    def add_outage(last_rx, next_rx, deadline):
        outages.append({"last_rx_before_gap_ms": last_rx, "first_rx_after_gap_ms": next_rx,
                        "last_sequence_before_gap": previous[1], "timely_relock_sequence": None,
                        "effective_timeout_ms": deadline, "locked_before_gap": proven_run >= HEAD_LOCK_FRAMES,
                        "timely_relock_rx_ms": None, "relock_after_first_arrival_ms": None})

    for rx, sequence, tx, age in arrived:
        detected, bearing, quality = observations[sequence]
        usable = detected and quality >= HEAD_MIN_QUALITY
        fresh = age + transport_bound < HEAD_MAX_SAMPLE_AGE_MS
        advance = 1
        if previous is not None:
            old_rx, old_seq, old_age, old_bearing = previous
            advance = (sequence - old_seq) % 65536
            if not 0 < advance < 32768:
                continue
            # A gap uses two measured timestamps. For a fixed real gap,
            # different phases of the 1 ms receiver clock yield floor or ceil.
            gap_min = floor(rx - old_rx - 2 * error_ms)
            gap_max = ceil(rx - old_rx + 2 * error_ms)
            limit = min(HEAD_LINK_TIMEOUT_MS, HEAD_MAX_SAMPLE_AGE_MS - old_age - transport_bound)
            if gap_min >= limit and not timeout_recorded:
                add_outage(old_rx, rx, limit)
                timeout_recorded = True
            bearing_delta = abs(bearing - old_bearing)
            aligned = min(bearing_delta, 36000 - bearing_delta) <= HEAD_LOCK_MAX_CHANGE_CDEG
            if (not aligned or gap_max < HEAD_LOCK_MIN_INTERVAL_MS or gap_max + old_age <= age or
                    gap_min >= limit or advance > 2 or
                    (advance == 2 and (had_gap or len(possible_lock) < HEAD_LOCK_FRAMES))):
                possible_lock.clear()
            if (not aligned or gap_min < HEAD_LOCK_MIN_INTERVAL_MS or gap_min + old_age <= age or
                    gap_max >= limit or advance != 1):
                proven_run = 0
                timely_evidence.clear()
        if not fresh:
            # Firmware clears the lock without advancing its sequence/time anchor.
            possible_lock.clear()
            proven_run = 0
            timely_evidence.clear()
            continue
        if accepted_frames is not None:
            accepted_frames[sequence] = {"rx_ms": rx, "sample_age_ms": age, "detected": detected,
                                         "bearing_cdeg": bearing, "quality": quality}
        delay_upper = rx - tx + error_ms
        if usable:
            possible_lock.append((sequence, delay_upper, age + delay_upper))
            possible_lock = possible_lock[-HEAD_LOCK_FRAMES:]
        else:
            possible_lock.clear()
        if usable and delay_upper <= transport_bound:
            proven_run += 1
            timely_evidence.append(sequence)
            timely_evidence = timely_evidence[-HEAD_LOCK_FRAMES:]
        else:
            proven_run = 0
            timely_evidence.clear()
        if proven_run >= HEAD_LOCK_FRAMES:
            timely_sequences.add(sequence)
        recovering = bool(outages and outages[-1]["timely_relock_rx_ms"] is None)
        if len(possible_lock) == HEAD_LOCK_FRAMES:
            phase = "outage_recovery" if recovering else "outside_confirmed_recovery"
            overdue = [{"sequence": seq, "age_upper_ms": upper} for seq, _, upper in possible_lock
                       if upper >= HEAD_MAX_SAMPLE_AGE_MS]
            delayed = [{"sequence": seq, "transport_upper_ms": upper} for seq, upper, _ in possible_lock
                       if upper > transport_bound]
            if overdue:
                overdue_lock_candidates.append({"sequence": sequence, "rx_ms": rx, "phase": phase,
                                                "evidence": overdue})
            if delayed:
                delayed_lock_candidates.append({"sequence": sequence, "rx_ms": rx, "phase": phase,
                                                "evidence": delayed})
        if recovering and proven_run >= HEAD_LOCK_FRAMES:
            outage = outages[-1]
            delay = rx - outage["first_rx_after_gap_ms"]
            outage["timely_relock_rx_ms"] = rx
            outage["timely_relock_sequence"] = sequence
            outage["timely_relock_sequences"] = list(timely_evidence)
            outage["relock_after_first_arrival_ms"] = [max(0.0, delay - 2 * error_ms), delay + 2 * error_ms]
        previous = rx, sequence, age, bearing
        timeout_recorded = False
        had_gap = advance != 1
    if previous is not None and not timeout_recorded:
        last_rx, _, last_age, _ = previous
        limit = min(HEAD_LINK_TIMEOUT_MS, HEAD_MAX_SAMPLE_AGE_MS - last_age - transport_bound)
        if floor(records[-1][1] - last_rx - 2 * error_ms) >= limit:
            add_outage(last_rx, None, limit)
    return {"capture": str(path), "timeout_gaps": len(outages),
            "recovered_after_last_timeout": bool(outages and outages[-1]["timely_relock_rx_ms"] is not None),
            "outages": outages,
            **({"timely_lock_sequences": sorted(timely_sequences)} if arrivals_by_sequence is not None else {}),
            "overdue_lock_candidates": overdue_lock_candidates, "delayed_lock_candidates": delayed_lock_candidates,
            "head_tx_sequence_gaps": sum((b[0] - a[0]) % 65536 != 1 for a, b in zip(records, records[1:])),
            **diagnostics}


def analyze(paths, error_ms, *, logic2=False, validation=()):
    delays, captures = [], []
    validation_captures = []
    seen = set()
    read = read_logic2_capture if logic2 else read_capture
    for held_out, group in ((False, paths), (True, validation)):
        for path in group:
            try:
                if validation:
                    digest = sha256(path.read_bytes()).digest()
                    if digest in seen:
                        raise ValueError("Calibration and validation need separately recorded captures")
                    seen.add(digest)
                samples, capture = summarize_capture(path, *read(path))
            except (OSError, ValueError) as error:
                raise ValueError(f"{path}: {error}") from error
            if held_out:
                validation_captures.append(capture)
            else:
                delays.extend(samples)
                captures.append(capture)

    nominal = round(median(delays))
    uncertainty = ceil(max(abs(min(delays) - nominal), abs(max(delays) - nominal)) + error_ms)
    transport_bound = nominal + uncertainty
    if not logic2 and transport_bound >= HEAD_MAX_SAMPLE_AGE_MS:
        raise ValueError(f"Combined transport bound {transport_bound} ms exceeds the firmware's age budget")
    profile_issues = []
    for capture in captures + validation_captures:
        name = capture["capture"]
        age = capture["max_head_sample_age_ms"] or 0
        if age + transport_bound >= HEAD_MAX_SAMPLE_AGE_MS:
            profile_issues.append(f"{name}: packet age plus the transport bound reaches {HEAD_MAX_SAMPLE_AGE_MS} ms")
        if (logic2 or validation) and (capture["arrival_intervals_at_least_80ms"] or
                                       capture["silence_at_last_tx_ms"] >= HEAD_LINK_TIMEOUT_MS):
            profile_issues.append(f"{name}: observed a receive gap of at least {HEAD_LINK_TIMEOUT_MS} ms")
        if validation and (capture["largest_head_tx_sequence_gap"] or capture.get("head_tx_unframed_bytes")):
            profile_issues.append(f"{name}: incomplete Head TX record; repeat the steady capture")
    validation_issues = []
    for capture in validation_captures:
        lower = capture["min_transport_ms"] - error_ms
        upper = capture["max_transport_ms"] + error_ms
        capture["transport_with_measurement_error_ms"] = [max(0.0, lower), upper]
        capture["within_calibration_window"] = (
            lower >= nominal - uncertainty - 1e-9 and upper <= transport_bound + 1e-9
        )
        if not capture["within_calibration_window"]:
            validation_issues.append(f"{capture['capture']}: independent timing falls outside the calibration window")
    totals = ("received", "lost", "reordered_pairs", "sequence_rejected",
              "arrival_intervals_under_2ms", "arrival_intervals_under_3ms", "arrival_intervals_at_least_80ms")
    return {**{key: sum(capture[key] for capture in captures) for key in totals},
            "captures": captures, "validation_captures": validation_captures,
            "profile_issues": profile_issues + validation_issues,
            "profile": {"transport_ms": nominal, "uncertainty_ms": uncertainty}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="+", help="Independent runs on a shared clock per CSV")
    parser.add_argument("--logic2", action="store_true", help="Read hex UART data table exports with Head TX and Body RX")
    parser.add_argument("--error-ms", required=True, type=float, help="Upper bound on timestamp measurement error")
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--validate", metavar="CSV", type=Path, action="append", default=[],
                        help="Check a separate steady capture without using it to fit timing; repeat per capture")
    parser.add_argument("--outage", metavar="CSV", type=Path, action="append", default=[],
                        help="Check a separate Logic 2 outage capture for delayed frames eligible to lock")
    args = parser.parse_args()
    if not isfinite(args.error_ms) or not 0 < args.error_ms < HEAD_MAX_SAMPLE_AGE_MS:
        parser.error(f"--error-ms must be positive and below {HEAD_MAX_SAMPLE_AGE_MS} ms")
    if args.outage and not args.logic2:
        parser.error("--outage requires --logic2 with paired observation bytes and sample ages")
    try:
        report = analyze(args.capture, args.error_ms, logic2=args.logic2, validation=args.validate)
        if args.outage:
            digests = {sha256(path.read_bytes()).digest() for path in (*args.capture, *args.validate)}
            profile = report["profile"]
            transport_bound = profile["transport_ms"] + profile["uncertainty_ms"]
            report["outage_captures"] = []
            for path in args.outage:
                digest = sha256(path.read_bytes()).digest()
                if digest in digests:
                    raise ValueError("Outage checks need separately recorded captures")
                digests.add(digest)
                capture = inspect_outage(path, args.error_ms, transport_bound)
                report["outage_captures"].append(capture)
                if not capture["timeout_gaps"]:
                    report["profile_issues"].append(f"{path}: no confirmed receive timeout followed by recovery")
                for index, outage in enumerate(capture["outages"], 1):
                    if not outage["locked_before_gap"]:
                        report["profile_issues"].append(f"{path}: no confirmed lock before timeout {index}")
                    if outage["timely_relock_rx_ms"] is None:
                        report["profile_issues"].append(f"{path}: no timely relock candidate after timeout {index}")
                if capture["overdue_lock_candidates"]:
                    report["profile_issues"].append(f"{path}: a possible lock contains an overdue observation")
                elif capture["delayed_lock_candidates"]:
                    report["profile_issues"].append(f"{path}: a possible lock exceeds the calibrated transport bound")
                if (capture["head_tx_unframed_bytes"] or capture["body_rx_unframed_bytes"] or
                        capture["body_rx_unmatched_frames"] or capture["head_tx_sequence_gaps"]):
                    report["profile_issues"].append(f"{path}: incomplete capture or unpaired observations")
        if args.profile:
            if report["profile_issues"]:
                raise ValueError("Profile not written. " + " / ".join(report["profile_issues"]))
            with args.profile.open("x", encoding="utf-8") as stream:
                json.dump(report["profile"], stream, indent=2)
                stream.write("\n")
    except (OSError, OverflowError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2))
    return int(bool((args.validate or args.outage) and report["profile_issues"]))


if __name__ == "__main__":
    raise SystemExit(main())
