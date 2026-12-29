"""Audit stationary NRF1 SWD captures. Accept no inferred or missing packets."""
import argparse
import binascii
import json
import math
from pathlib import Path
import struct

from check_coherent_capture import BENCH, QUEUE, WINDOWS, check
from read_head_bench import FRAME

SESSION = int.from_bytes(b"NRF1", "little")
HEAD = struct.Struct("<8I")
RX = struct.Struct("<5B3x7IHHhBx")
TRACE = struct.Struct("<4I")
ROW = struct.Struct("<IHHhBBHBB")
MASK = 0xffffffff
SEED = 2166136261


def fold(state, data):
    for byte in data:
        state = ((state ^ byte) * 16777619) & MASK
    return state


def encode(seq, detected, age, angle, quality):
    packet = FRAME.pack(0x10 | detected, quality, SESSION, seq, age, angle, 0, 0)[:-2]
    return packet + struct.pack("<H", binascii.crc_hqx(packet, 0xffff))


def inspect(bench, queue, head, rx, trace, bearing=None, channel=42, *, diagnostic=False):
    check(not diagnostic or bearing is None, "Changing light has no fixed reference")
    check(bearing is None or math.isfinite(bearing) and -180 <= bearing <= 180, "Invalid reference")
    check(2 <= channel <= 80, "Invalid channel")
    check([len(d) for d in (bench, queue, head, rx, trace)] ==
          [BENCH.size, QUEUE.size, HEAD.size, RX.size, TRACE.size + WINDOWS*ROW.size], "SWD dump size")
    state, windows, hits, skipped, loss, restarts, loop, pause, mv, peak, terminal = BENCH.unpack(bench)
    depth, copy, chunk, lag, full, errors, stale = QUEUE.unpack(queue)
    total, late, cost, last, session, ch, stream_check, sent = HEAD.unpack(head)
    check(state == 9 and windows == total == last == sent == WINDOWS and session == SESSION and ch == channel,
          "Incomplete or wrong transmitter run")
    check(not any((skipped, loss, restarts, pause, mv, terminal, full, errors, stale, late)),
          "Acquisition or submission errors")
    check(1 <= depth <= 8 and 0 < copy < 2400 and 0 < chunk < 19200 and 0 < lag < 19200 and
          0 < loop < 153600 and 0 < cost < 153600 and math.isfinite(peak) and peak >= 0, "Head timing")
    configured, fault, fresh, detected, locked, polls, frames, gaps, missed, max_gap, end, now, seq, age, angle, q = RX.unpack(rx)
    rsession, rchannel, count, overflow = TRACE.unpack_from(trace)
    check(configured == 1 and not any((fault, fresh, detected, locked, gaps, missed, overflow)) and
          count == frames == WINDOWS and rsession == session and rchannel == ch, "Receiver incomplete or not idle")
    idle = (now-end) & MASK
    check(80 <= idle < 0x80000000, "Wait until optical lock expires before stopping the receiver")
    previous = start = None
    prior_lock = detected_count = locked_count = max_gap_seen = unlocked = longest = 0
    first_lock = None
    stream = SEED
    offsets = []
    for i, row in enumerate(ROW.iter_unpack(trace[TRACE.size:]), 1):
        t, number, a, degrees, quality, lock, distance, seen, reserved = row
        check(number == i and a in (2,3,4) and distance == reserved == 0 and
              ((seen == 0 and degrees == quality == 0) or
               (seen == 1 and -18000 <= degrees <= 18000 and 1 <= quality <= 100)), f"Bad observation {i}")
        continuous = False
        if previous:
            dt = (t - previous[0]) & MASK
            check(1 <= dt <= 8, f"Unexpected spacing at {i} ({dt} ms)")
            max_gap_seen = max(max_gap_seen, dt)
            change = abs(degrees - previous[3])
            continuous = dt >= 3 and dt + previous[2] > a and min(change, 36000-change) <= 4500
        else:
            start = t
        expected = min(3, 1 + (prior_lock if continuous else 0)) if seen and quality >= 55 else 0
        check(lock == expected, f"Lock state disagrees at {i}")
        if seen:
            check(diagnostic or bearing is not None, f"False detection in darkness at {i}")
            if bearing is not None:
                offsets.append(abs(math.remainder(degrees/100 - bearing, 360)))
            detected_count += 1
        if lock == 3:
            if first_lock is None:
                first_lock = number
            locked_count += 1
            unlocked = 0
        else:
            unlocked += 1
            longest = max(longest, unlocked)
        stream = fold(stream, encode(number, seen, a, degrees, quality))
        previous, prior_lock = row, lock
    duration = (end-start) & MASK
    check((end, seq, age, angle, q) == previous[:5] and max_gap_seen == max_gap, "RX summary mismatch")
    check(abs(duration-4*(WINDOWS-1)) <= 200 and (duration+idle+1)//2 <= polls, "Receiver timing mismatch")
    check(detected_count == hits and stream_check == stream, "Head and body payloads differ")
    check(bearing is None or locked_count, "No stable optical lock in light")
    check(not offsets or max(offsets) <= 22.5, "Observation outside the stationary 22.5 degree sector")
    return dict(**({"diagnostic_only": True} if diagnostic else {}),
                channel=ch, packets=frames, detections=detected_count, locked=locked_count,
                first_lock=first_lock, longest_unlocked_frames=longest, duration_ms=duration,
                max_gap_ms=max_gap, max_error_deg=max(offsets, default=None), idle_ms=idle,
                queue_depth=depth, max_packet_cycles=cost)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--channel", type=int, default=42)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dark", action="store_true")
    mode.add_argument("--bearing", type=float, help="Signed counterclockwise degrees from D1")
    args = parser.parse_args()
    names = ("bench_stats", "queue_stats", "nrf_stats", "radio_rx", "nrf_trace")
    try:
        data = [(args.directory / (n+".bin")).read_bytes() for n in names]
        print(json.dumps(inspect(*data, args.bearing, args.channel), indent=2))
    except (ValueError, OSError) as error:
        parser.error(str(error))
