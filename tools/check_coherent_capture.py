"""Check one stationary WCH1 run, raw UART plus three SWD dumps from the same reset."""
import argparse
import json
from math import isfinite, remainder
from pathlib import Path
import struct

from read_head_bench import FRAME, indexed_frames

WINDOWS = 2500
BENCH = struct.Struct("<B3x7IH2xfB3x")
QUEUE = struct.Struct("<7I")
COHERENT = struct.Struct("<8I")


def check(condition, message):
    if not condition:
        raise ValueError(message)


def inspect(raw, bench, queue, coherent, bearing=None):
    check(len(raw) == WINDOWS * FRAME.size, "Expected exactly 40000 bytes including the final frame")
    check(bearing is None or isfinite(bearing) and -180 <= bearing <= 180, "Invalid reference angle")
    state, n, detections, skipped, loss, restarts, loop, pause, mv, peak, terminal = BENCH.unpack(bench)
    depth, copy, chunk, lag, full, copy_errors, stale = QUEUE.unpack(queue)
    total, late, decode, encoded, age2, age3, age4, last = COHERENT.unpack(coherent)
    check(state == 9 and n == total == last == WINDOWS, "Incomplete run or wrong firmware")
    check(not any((skipped, loss, restarts, pause, mv, terminal, full, copy_errors, stale, late)),
          "Capture, publication or power-mode fault")
    check(1 <= depth <= 8 and 0 < copy < 2400 and 0 < chunk < 19200 and 0 < lag < 19200,
          "Queue timing or depth outside limits")
    check(0 < loop < 153600 and 0 < decode <= encoded < 153600 and isfinite(peak) and peak >= 0,
          "Invalid cycle counters or peak")
    check((4 if age4 else 3 if age3 else 2) == 2+(decode+48000)//96000, "Age disagrees with decode time")
    bins = [0, 0, 0]
    errors = []
    found = gap = longest = seen = 0
    for offset, _, rows in indexed_frames([raw], coherent=True):
        seq, detected, angle, quality, age = rows[0]
        check(offset == seen*FRAME.size and seq == seen+1 and 2 <= age <= 4, f"Invalid frame {seen+1}")
        seen += 1
        bins[age-2] += 1
        if detected:
            check(bearing is not None, f"False detection in dark window {seq}")
            found += 1
            errors.append(abs(remainder(angle-bearing, 360)))
            gap = 0
        else:
            gap += 1
            longest = max(gap, longest)
    check(seen == WINDOWS and found == detections and bins == [age2, age3, age4], "UART / SWD mismatch")
    if bearing is not None:
        check(errors, "No detection at the reference angle")
    return dict(windows=seen, detections=found, age_2_3_4_ms=bins, depth=depth, max_copy_us=copy/12,
                max_chunk_us=chunk/12, max_window_lag_us=lag/12, max_loop_us=loop/96,
                max_decode_us=decode/96, max_packet_us=encoded/96, packet_margin_us=(153600-encoded)/96,
                reference_deg=bearing, longest_miss_ms=4*longest if errors else None,
                max_error_deg=max(errors, default=None),
                over_15_deg=sum(e > 15 for e in errors) if errors else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dark", action="store_true")
    mode.add_argument("--bearing-deg", type=float)
    args = parser.parse_args()
    try:
        records = [(args.directory / (name+".bin")).read_bytes()
                   for name in ("uart", "bench_stats", "queue_stats", "coherent_stats")]
        result = inspect(*records, bearing=args.bearing_deg)
    except (ValueError, OSError, struct.error) as e:
        parser.error(str(e))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
