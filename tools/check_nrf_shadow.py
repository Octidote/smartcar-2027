"""Validate one stationary NRF1 -> NSH1 run. No motor hardware or timing approval."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import struct

import check_nrf_capture as old

ROOT = Path(__file__).resolve().parents[1]
META = struct.Struct("<20I")
TICK = struct.Struct("<IIIffffHHBBBBHHffI")
SIZE = META.size + 48*TICK.size
FRAMES_SIZE = old.TRACE.size + old.WINDOWS*old.ROW.size
KEYS = ("magic version physical reason start first latest end polls gaps rejected missed ticks "
        "done peak_poll imu_samples phase_errors bus_errors tick_late ready").split()
COLUMNS = ("time_ms left_count right_count speed_mps yaw_rad_s left_effort right_effort sequence "
           "rx_age_ms mode flags lock_frames wheel_fault imu_age_ms missed heading_rad field_cap_mps gaps").split()
MODES = ("wait_start", "wait_light", "align", "approach", "hold", "stopped", "fault")
REASONS = ("active", "ended", "radio fault", "sensor fault", "missed tick", "no frames",
           "internal mismatch", "manual stop")
PERMIT, STOP, FRESH, REFERENCE, DETECT, REQUEST, GAP = (1, 2, 4, 8, 16, 32, 64)


def require(value, message):
    if not value:
        raise ValueError(message)


def elapsed(a, b):
    return (a-b) & old.MASK


def unpack(report, frames, *, sweep=False):
    want = int.from_bytes(b"SRF1","little") if sweep else old.SESSION
    samples = 250 if sweep else old.WINDOWS
    tag = b"SSR1" if sweep else b"NSH1"
    require(len(report) == SIZE and len(frames) == old.TRACE.size+samples*old.ROW.size, "Wrong SWD lengths")
    h = dict(zip(KEYS, META.unpack_from(report), strict=True))
    require((h["magic"], h["version"]) == (int.from_bytes(tag, "little"), 1), "Expected "+tag.decode())
    require(h["physical"] in (0, 1) and h["reason"] < len(REASONS) and h["ticks"] <= 48, "Bad header")
    session, channel, count, overflow = old.TRACE.unpack_from(frames)
    require((session, channel) == (want, 42) and count <= samples, "Wrong receiver session, length or channel")
    ticks = [dict(zip(COLUMNS, TICK.unpack_from(report, META.size+i*TICK.size), strict=True))
             for i in range(h["ticks"])]
    packets = [old.ROW.unpack_from(frames, old.TRACE.size+i*old.ROW.size) for i in range(count)]
    return h, ticks, packets, overflow


def inspect_ticks(h, ticks, packets, physical, *, sweep=False):
    require(h["physical"] == int(physical), "Wrong fixture variant")
    require(h["reason"] == 1 and h["ready"] == 0 and h["done"] == 1,
            "Capture did not finish cleanly: " + REASONS[h["reason"]])
    require(h["ticks"] == 42 and not any(h[k] for k in ("gaps", "rejected", "missed", "phase_errors",
                                                       "bus_errors", "tick_late")), "Check input errors or gaps")
    require(1 <= h["peak_poll"] <= 2, "Radio service interval out of range")
    require(h["imu_samples"] >= 30 if physical else h["imu_samples"] == 0, "Sensor source mismatch")
    require(len(packets) == (250 if sweep else old.WINDOWS) and h["first"] == packets[0][0] and h["latest"] == packets[-1][0],
            "Incomplete burst")
    require(120 <= elapsed(h["end"], h["latest"]) <= 122 and
            elapsed(h["first"], h["start"]) < 60000 and elapsed(h["end"], h["first"]) < 11000,
            "Capture start/end inconsistency")
    span = elapsed(h["end"], h["start"])
    require(span <= h["polls"]*h["peak_poll"] + 2 and h["polls"] <= span+1, "Poll totals inconsistent")
    begin = (ticks[0]["time_ms"]-5) & old.MASK
    require(elapsed(begin, h["first"]) <= 1, "Start relative to first frame")
    gate_count = 0
    pos, previous, lock, tracked = 1, None, 0, False
    for n, tick in enumerate(ticks, 1):
        flags, mode = tick["flags"], tick["mode"]
        t = tick["time_ms"]
        label = f"tick {n}"
        require(elapsed(t, begin) == 5*n, label+" timing")
        require(not (flags & ~(PERMIT|STOP|FRESH|REFERENCE|DETECT|REQUEST)) and
                not any(tick[k] for k in ("gaps", "missed", "wheel_fault")), label+" status")
        require(bool(flags & PERMIT) == (6 <= n < 42) and bool(flags & STOP) == (n == 42),
                label+" permission or cutoff")
        require(tick["imu_age_ms"] <= 6, label+" stale IMU")
        values = [tick[k] for k in ("speed_mps", "yaw_rad_s", "left_effort", "right_effort",
                                     "heading_rad", "field_cap_mps")]
        require(all(math.isfinite(v) for v in values), label+" nonfinite")
        speed, yaw, left, right, heading, cap = values
        require(0 <= speed <= cap + 1e-6 and 0 <= cap <= 0.151 and abs(yaw) <= 1.801 and
                abs(heading) <= math.pi+1e-5 and max(abs(left), abs(right)) <= .50001, label+" limits")
        if not physical:
            require(not any((tick["left_count"], tick["right_count"], tick["imu_age_ms"], heading)),
                    label+" reference changed")
        # Timestamp ties are resolved by actual frame number. A poll can straddle
        # the millisecond boundary; it may not use a future observation.
        seq = tick["sequence"]
        require(0 < seq <= len(packets) and seq >= pos-1, label+" invalid sequence")
        while pos < seq:
            row = packets[pos]
            ts, number, age, angle, quality, _, _, seen, _ = row
            require(number == pos+1 and elapsed(t, ts) < 0x80000000, label+" future frame")
            continuous = False
            if previous:
                delta = elapsed(ts, previous[0])
                change = abs(angle-previous[3])
                continuous = 3 <= delta < 80 and delta + previous[2] > age and min(change, 36000-change) <= 4500
            lock = min(3, (lock if continuous else 0)+1) if seen and quality >= 55 else 0
            previous = row
            pos += 1
        require(previous is not None and previous[1] == seq, label+" no matching observation")
        if pos < len(packets):
            require(elapsed(packets[pos][0], t) < 0x80000000, label+" ignored newer packet")
        rx_age = elapsed(t, previous[0])
        require(rx_age == tick["rx_age_ms"] and rx_age <= 8, label+" age")
        require(bool(flags & DETECT) == bool(previous[7]) and flags & FRESH, label+" freshness/detection")
        # During launch the real controller requires 20 ms low then high,
        # followed by three new consistent packets before requesting motion.
        if n <= 10 or (n != 42 and not (flags & REFERENCE)):
            lock = 0
        if n < 42:
            # The oldest possible capture must fit in the accumulated heading history.
            fits = 5*n >= rx_age + previous[2] + 6
            require(not (flags & REFERENCE) or fits, label+" premature heading reference")
            if not physical:
                require(bool(flags & REFERENCE) == fits, label+" missing heading reference")
        require(tick["lock_frames"] == lock, label+" lock mismatch")
        if n == 42:
            require(mode == 5 and not flags & REFERENCE, label+" terminal state")
        elif n < 10:
            require(mode == 0, label+" early start")
        elif n == 10 or lock < 3 or not (flags & REFERENCE) or cap == 0:
            require(mode == (4 if tracked else 1), label+" missing hold")
        else:
            require(mode in (2, 3), label+" missing approach/alignment")
            tracked = True
        require(bool(flags & REQUEST) == (mode in (2, 3)), label+" RAM request")
        if flags & REQUEST:
            gate_count += 1
            require(lock == 3 and flags & FRESH and flags & REFERENCE and flags & DETECT and flags & PERMIT,
                    label+" unqualified request")
            if mode == 2:
                require(speed == 0, label+" translation in alignment")
            if not physical:
                error = math.radians(previous[3]/100)
                expected = min(1.8, max(-1.8, 2.5*error))
                # +/- pi signs can differ after float32 reduction.
                if abs(previous[3]) == 18000:
                    expected, yaw = abs(expected), abs(yaw)
                require(abs(expected-yaw) < 2e-5, label+" unexpected steering")
        else:
            require(speed == yaw == left == right == 0.0, label+" nonzero output during hold")
    return gate_count


def inspect(report, frames, bench, queue, transmitter, physical, bearing, *, diagnostic=False):
    h, ticks, packets, overflow = unpack(report, frames)
    require(packets and not overflow, "Frame overrun or empty capture")
    require(h["reason"] == 1, "Capture not complete: " + REASONS[h["reason"]])
    last = packets[-1]
    max_gap = max((elapsed(y[0], x[0]) for x,y in zip(packets, packets[1:])), default=0)
    # Adapt only the receive counters to the existing strict NRF1 checker.
    # All of its input packets, TX counters and queue stats come from the actual dumps.
    rx = old.RX.pack(int(h["done"] == 1), int(h["reason"] != 1), 0, 0, 0, h["polls"], len(packets),
                     h["gaps"], h["missed"], max_gap, h["latest"], h["end"], *last[1:5])
    link = old.inspect(bench, queue, transmitter, rx, frames, bearing, 42, diagnostic=diagnostic)
    gates = inspect_ticks(h, ticks, packets, physical)
    if not diagnostic:
        require(gates > 0 if bearing is not None else gates == 0, "Unexpected RAM request count for the light condition")
    summary = {"source": "sensors" if physical else "fixed", "power_approved": False,
               "one_way_delay_measured": False, "channel": 42, "link": link,
               "navigation_ticks": len(ticks), "ram_requests": gates,
               "modes": dict(Counter(MODES[t["mode"]] for t in ticks)),
               "cutoff_ms": 210, "physical_imu_samples": h["imu_samples"]}
    if diagnostic:
        summary["diagnostic_only"] = True
    return summary, ticks


def load_capture(directory):
    names = ("shadow_report", "shadow_frames", "bench_stats", "queue_stats", "nrf_stats")
    return [(directory / (name+".bin")).read_bytes() for name in names]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--source", choices=("fixed", "sensors"), required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--bearing", type=float)
    mode.add_argument("--dark", action="store_true")
    parser.add_argument("--csv", type=Path, help="New path for checked navigation tick CSV")
    args = parser.parse_args()
    try:
        data = load_capture(args.directory)
        summary, ticks = inspect(*data, args.source == "sensors", args.bearing)
        if args.csv:
            with args.csv.open("x", encoding="utf-8-sig", newline="") as file:
                writer = csv.DictWriter(file, ["source", *COLUMNS])
                writer.writeheader()
                for tick in ticks:
                    writer.writerow(dict(tick, source=summary["source"], mode=MODES[tick["mode"]]))
        print(json.dumps(summary, indent=2))
    except (OSError, struct.error, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
