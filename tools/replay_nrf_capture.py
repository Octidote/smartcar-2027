"""Reconstruct a verified stationary NRF1 capture and replay it on the PC.

The second pass uses the original millisecond arrivals and a stationary reference.
Neither the reconstructed bytes nor simulated ticks are hardware observations.
"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess
import tempfile

import check_nrf_capture as nrf
import check_nrf_shadow as shadow
from nrf_shadow_host import build, simulate

NAMES = ("bench_stats", "queue_stats", "nrf_stats", "radio_rx", "nrf_trace")
SIZES = (nrf.BENCH.size, nrf.QUEUE.size, nrf.HEAD.size, nrf.RX.size, shadow.FRAMES_SIZE)


def load(directory):
    result = []
    for key, size in zip(NAMES, SIZES, strict=True):
        with (directory / (key + ".bin")).open("rb") as raw:
            buf = raw.read(size + 1)
        shadow.require(len(buf) == size, f"Wrong length for {key}.bin: need {size} bytes")
        result.append(buf)
    return result


def transitions(rows):
    last = False
    events = []
    for row in rows:
        locked = row[5] == 3
        if locked != last:
            events.append({"locked": locked, "sequence": row[1],
                           "elapsed_ms": shadow.elapsed(row[0], rows[0][0])})
        last = locked
    return events


def replay(data, bearing, executable):
    link = nrf.inspect(*data, bearing, 42)
    raw = data[-1]
    rows = list(nrf.ROW.iter_unpack(raw[nrf.TRACE.size:]))
    # Only the first arrival relative to process startup is arbitrary. Preserve
    # all observed timestamps across rollover, and reject non-increasing input.
    start = (rows[0][0] - 1) & nrf.MASK
    timeline = {}
    for stamp, seq, age, angle, quality, _, _, detected, _ in rows:
        timeline[shadow.elapsed(stamp, start)] = nrf.encode(seq, detected, age, angle, quality)
    shadow.require(len(timeline) == nrf.WINDOWS, "Duplicate arrival time")
    report, frames = simulate(executable, timeline, start=start, until=link["duration_ms"] + 121)
    shadow.require(frames == raw, "Replay and original RX records diverge")
    header, ticks, packets, overflow = shadow.unpack(report, frames)
    shadow.require(not overflow, "Replay capture overflow")
    gates = shadow.inspect_ticks(header, ticks, packets, False)
    shadow.require(bearing is not None or gates == 0, "RAM request in darkness")
    impulses = []
    previous = False
    for tick in ticks:
        state = bool(tick["flags"] & shadow.REQUEST)
        if state != previous:
            impulses.append({"requested": state, "sequence": tick["sequence"],
                             "elapsed_ms": shadow.elapsed(tick["time_ms"], rows[0][0])})
        previous = state
    locks = transitions(rows)
    summary = {"source": "pc_replay_fixed", "power_approved": False, "one_way_delay_measured": False,
               "link": link, "capture_sha256": {k+".bin": sha256(d).hexdigest()
                                                 for k, d in zip(NAMES, data, strict=True)},
               "link_lock_changes": len(locks), "first_link_changes": locks[:12],
               "ticks": len(ticks), "window_ms": 210, "ram_requests": gates, "request_edges": impulses,
               "responded_to_condition": bool(gates) == (bearing is not None)}
    return summary, rows, ticks


def write_table(path, summary, rows, ticks):
    # Separate the measured link columns from the 210 ms host-only overlay.
    # If two events have the same timestamp the packet precedes the host tick.
    with path.open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["source", "type", "elapsed_ms", "sequence", "age_ms", "bearing_cdeg",
                         "quality", "detected", "rx_lock", "pc_mode", "pc_lock", "pc_request",
                         "pc_speed_mps", "pc_yaw_rad_s", "original_trace_sha256"])
        start = rows[0][0]
        digest = summary["capture_sha256"]["nrf_trace.bin"]
        events = []
        for stamp, seq, age, angle, quality, lock, _, seen, _ in rows:
            events.append((shadow.elapsed(stamp, start), 0, ["input", "rx", seq, age, angle, quality,
                                                           seen, lock, "", "", "", "", ""]))
        for t in ticks:
            events.append((shadow.elapsed(t["time_ms"], start), 1,
                           ["pc_replay_fixed", "tick", t["sequence"], "", "", "", "", "",
                            shadow.MODES[t["mode"]], t["lock_frames"], int(bool(t["flags"] & shadow.REQUEST)),
                            t["speed_mps"], t["yaw_rad_s"]]))
        for elapsed, _, row in sorted(events):
            writer.writerow([*row[:2], elapsed, *row[2:], digest])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dark", action="store_true")
    mode.add_argument("--bearing", type=float, help="Known stationary bearing CCW from D1 in degrees")
    parser.add_argument("--csv", type=Path, help="New path for 2500 input rows plus 42 PC ticks")
    args = parser.parse_args()
    try:
        data = load(args.directory)
        nrf.inspect(*data, args.bearing, 42)
        with tempfile.TemporaryDirectory() as directory:
            result = replay(data, args.bearing, build(directory, False))
        if args.csv:
            write_table(args.csv, *result)
        print(json.dumps(result[0], indent=2))
        if not result[0]["responded_to_condition"]:
            parser.error("No request during the stationary replay window. Inspect the capture and timing.")
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
