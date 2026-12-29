"""Cross-check optional BFO1 fixed-axis task observations alongside a complete NSH1 or SSR1 pair."""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import struct

import check_nrf_capture as wire
import check_nrf_shadow as short
import check_srf_capture as sweep_pair
from check_nrf_shadow import elapsed, require, PERMIT, STOP, FRESH, DETECT, REQUEST, MODES

HEART = 128
MAGIC = int.from_bytes(b"BFO1", "little")
HEADER = struct.Struct("<16I")
TICK = struct.Struct("<IffHHBBBB")
KEYS = ("magic version session physical start first origin latest end reason packets ticks "
        "wire_check tick_check gaps stop_ms").split()
COLS = "time_ms speed_mps yaw_rad_s sequence age_ms mode flags lock reserved".split()
NRF_FILES = ("shadow_report", "shadow_frames", "bench_stats", "queue_stats", "nrf_stats")
SAMPLE_MS = 5
TIMEOUT = 80
STOP_AGE = 115
SHORT_MS = 210


def watch_size(sweep):
    return HEADER.size + TICK.size * (256 if sweep else 2200)


def unpack(buf, sweep):
    require(len(buf) == watch_size(sweep), f"shadow_watch.bin must be {watch_size(sweep)} bytes")
    h = dict(zip(KEYS, HEADER.unpack_from(buf), strict=True))
    require(h["magic"] == MAGIC and h["version"] == 1, "Expected BFO1 version 1")
    require(h["session"] == (sweep_pair.SESSION if sweep else wire.SESSION), "BFO1 session mismatch")
    require(0 <= h["ticks"] <= (len(buf)-HEADER.size)//TICK.size, "BFO1 tick count")
    used = HEADER.size + h["ticks"] * TICK.size
    require(not any(buf[used:]), "Data in unused BFO1 rows")
    require(h["tick_check"] == wire.fold(wire.SEED, buf[HEADER.size:used]), "BFO1 row checksum")
    return h, [dict(zip(COLS, TICK.unpack_from(buf, HEADER.size+i*TICK.size), strict=True))
               for i in range(h["ticks"])]


def condition_summary(rows):
    """Count maximal continuous intervals and bracketing resumption times on the receiver clock."""
    intervals = []
    previous = None
    for r in rows:
        active = bool(r["flags"] & REQUEST)
        if previous is None or active != previous:
            intervals.append(dict(from_ms=r["relative_ms"], to_ms=r["relative_ms"],
                                  requests=active, first_sequence=r["sequence"],
                                  last_sequence=r["sequence"], ticks=1))
        else:
            intervals[-1].update(to_ms=r["relative_ms"], last_sequence=r["sequence"],
                                 ticks=intervals[-1]["ticks"]+1)
        previous = active
    stops = []
    for i, block in enumerate(intervals):
        if not i or block["requests"]:
            continue
        ms = block["from_ms"]
        first = rows[ms//SAMPLE_MS-1]
        if not first["flags"] & FRESH:
            why = "rx_timeout"
        elif not first["flags"] & DETECT:
            why = "no_light"
        elif first["quality"] < 55:
            why = "weak"
        else:
            why = "lock_restart"
        nxt = intervals[i+1]["from_ms"] if i+1 < len(intervals) else None
        stops.append(dict(at_ms=ms, cause=why, resume_ms=nxt,
                          hold_ms=nxt-ms if nxt is not None else None))
    first_request = next((b["from_ms"] for b in intervals if b["requests"]), None)
    return dict(first_request_ms=first_request, intervals=intervals, interruptions=stops,
                reacquisitions=sum(k["resume_ms"] is not None for k in stops),
                modes=dict(Counter(MODES[r["mode"]] for r in rows)),
                request_ticks=sum(bool(r["flags"] & REQUEST) for r in rows),
                after_short_ticks=sum(r["relative_ms"] > SHORT_MS and bool(r["flags"] & REQUEST)
                                      for r in rows))


def validate_watch(buf, report, frames, *, sweep, physical):
    """Independent integer/float reconstruction after strict TX/RX and navigation checks."""
    h, rows = unpack(buf, sweep)
    nav, ticks, packets, overflow = short.unpack(report, frames, sweep=sweep)
    require((h["physical"], h["reason"], h["gaps"]) == (int(physical), 1, 0), "BFO1 not clean")
    require(not overflow and len(packets) == h["packets"] == (250 if sweep else 2500), "BFO1 packet count")
    require(all(h[k] == nav[k] for k in ("start", "first", "latest", "end", "reason", "physical", "gaps")),
            "BFO1 report mismatch")
    require(len(ticks) == 42 and elapsed(ticks[0]["time_ms"], h["origin"]) == SAMPLE_MS and
            elapsed(h["origin"], h["first"]) <= 1, "BFO1 origin mismatch")
    require(rows and h["stop_ms"] == rows[-1]["time_ms"] and
            STOP_AGE <= elapsed(h["stop_ms"], h["latest"]) < STOP_AGE+SAMPLE_MS and
            1 <= elapsed(h["end"], h["stop_ms"]) <= 7, "BFO1 silent tail or stop")
    check = wire.SEED
    encode = sweep_pair.encode if sweep else wire.encode
    for _, seq, age, angle, quality, _, _, seen, _ in packets:
        check = wire.fold(check, encode(seq, seen, age, angle, quality))
    require(h["wire_check"] == check, "BFO1 payload mismatch")
    pos, lock, prev, speed, mode, tracked = 1, 0, None, 0.0, 0, False
    for n, row in enumerate(rows, 1):
        label = f"BFO1 tick {n}"
        t, seq = row["time_ms"], row["sequence"]
        rel = elapsed(t, h["origin"])
        require(rel == SAMPLE_MS*n and not row["reserved"], label+" timing or padding")
        require(0 < seq <= len(packets) and seq >= pos-1, label+" sequence")
        while pos < seq:
            pkt = packets[pos]
            ts, number, age, angle, quality, _, _, seen, _ = pkt
            require(number == pos+1 and elapsed(t, ts) < 0x80000000, label+" future sample")
            continuous = False
            if prev is not None:
                change = abs(angle - prev[3])
                dt = elapsed(ts, prev[0])
                continuous = (3 <= dt < TIMEOUT and dt + prev[2] > age and
                              min(change, 36000-change) <= 4500)
            good = bool(seen) and quality >= 55
            if not (good and continuous):
                lock = 0
            if good:
                lock = min(3, lock+1)
            prev = pkt
            pos += 1
        require(prev is not None and prev[1] == seq, label+" no matching packet")
        if pos < len(packets):
            require(elapsed(packets[pos][0], t) < 0x80000000, label+" ignored newer frame")
        if n <= len(ticks):
            require(seq == ticks[n-1]["sequence"] and t == ticks[n-1]["time_ms"], label+" short trace")
        age = elapsed(t, prev[0])
        require(age == row["age_ms"], label+" age mismatch")
        fresh = age < TIMEOUT and age + prev[2] + 6 < 100
        final = age >= STOP_AGE
        require(final == (n == len(rows)), label+" terminal time")
        permit = rel >= 30 and not final
        if rel <= 50 or not fresh:
            lock = 0
        require(lock == row["lock"], label+" lock mismatch")
        raw = math.radians(prev[3]/100)
        yaw = 0.
        if final:
            mode = 5
        elif rel < 50:
            mode = 0
        elif lock < 3:
            mode = 4 if tracked else 1
        else:
            tracked = True
            mode = 2 if abs(raw) >= (.60 if mode == 2 else .70) else 3
            yaw = min(1.8, max(-1.8, raw*2.5))
        speed = min(.15*math.cos(raw), speed + .004) if mode == 3 else 0.0
        expected = ((PERMIT if permit else 0) | (STOP if final else 0) | (FRESH if fresh else 0) |
                    (DETECT if prev[7] else 0) | (REQUEST if mode in (2, 3) else 0) |
                    (HEART if n % 2 and not final else 0))
        require((row["mode"], row["flags"]) == (mode, expected), label+" state or request")
        actual_yaw = row["yaw_rad_s"]
        if abs(prev[3]) == 18000:
            actual_yaw, yaw = abs(actual_yaw), abs(yaw)
        require(abs(actual_yaw-yaw) < 2e-5 and abs(row["speed_mps"]-speed) < 2e-6, label+" motion")
        if mode not in (2, 3):
            require(row["speed_mps"] == row["yaw_rad_s"] == 0., label+" not neutral")
        row.update(relative_ms=rel, mode_name=MODES[mode], bearing_cdeg=prev[3], quality=prev[4],
                   rx_lock=prev[5], detected=prev[7], fresh=int(fresh), request=int(mode in (2, 3)),
                   sample_age_ms=prev[2], arrival_relative_ms=elapsed(prev[0], h["origin"]))
    return h, rows


def compare_link(rows):
    """Mask existing requests, no replacement wheel controller.

    A verified capture has adjacent sequences, 1..8 ms spacing and age
    2..4 ms. No midstream timeouts, bad frames or parser errors are allowed
    in these files. Those require check_interlock_link rather than replay.
    """
    transport, quiet, age_limit = 30, 20, 60
    armed = False
    trip = None
    withheld = []
    for r in rows:
        if r["request"]:
            armed = True
        age = r["age_ms"]
        expires = min(quiet, age_limit-transport-r["sample_age_ms"])
        if armed and trip is None and age >= expires:
            trip = r["relative_ms"]-age+expires
        r["comparison_latched"] = int(trip is not None)
        r["comparison_request"] = int(r["request"] and trip is None)
        if r["request"] and trip is not None:
            withheld.append(r["relative_ms"])
    last = rows[-1]
    return dict(profile_ms=dict(transport_including_error=transport, silence=quiet, age=age_limit),
                method="mask fixed-axis RAM requests only", firmware_modified=False,
                first_latch_ms=trip, last_packet_ms=last["relative_ms"]-last["age_ms"],
                withheld_ticks=len(withheld), first_withheld_ms=withheld[0] if withheld else None,
                last_withheld_ms=withheld[-1] if withheld else None)


def inspect(buf, pair, *, sweep, physical, dark=False, bearing=None, diagnostic=False):
    require(sum((bool(dark), bearing is not None, bool(diagnostic))) == 1, "Select one light condition")
    files = sweep_pair.FILES if sweep else NRF_FILES
    require(len(pair) == len(files), "Wrong file set. Need shadow_watch.bin plus " +
            ", ".join(x+".bin" for x in files))
    if sweep:
        head, _, _ = sweep_pair.inspect(*pair, physical, dark=dark, bearing=bearing, diagnostic=diagnostic)
    else:
        head, _ = short.inspect(*pair, physical, bearing, diagnostic=diagnostic)
    h, rows = validate_watch(buf, *pair[:2], sweep=sweep, physical=physical)
    details = condition_summary(rows)
    issues = list(head.get("issues", []))
    if dark and details["request_ticks"]:
        issues.append("fixed-axis request during darkness")
    if bearing is not None and not details["request_ticks"]:
        issues.append("no fixed-axis request in light")
    summary = dict(format="BFO1", session="SRF1" if sweep else "NRF1",
                   source="sensors" if physical else "fixed",
                   observation="stationary_aligned_axis", imu_applied=False, power_approved=False,
                   one_way_delay_measured=False, diagnostic_only=diagnostic, issues=issues,
                   condition="change" if diagnostic else "dark" if dark else "fixed_light",
                   reference_deg=bearing, packet_count=h["packets"], watch_ticks=h["ticks"],
                   c_link_comparison=compare_link(rows),
                   stop_after_packet_ms=elapsed(h["stop_ms"], h["latest"]),
                   duration_ms=elapsed(h["stop_ms"], h["origin"]), nav_cutoff_ms=head["cutoff_ms"],
                   short_ticks=head["navigation_ticks"], short_ram_requests=head["ram_requests"],
                   sha256={k: sha256(v).hexdigest() for k, v in
                           zip((*files, "shadow_watch"), (*pair, buf), strict=True)}, **details)
    return summary, rows


def load(directory, sweep):
    def read(name, expected):
        with (directory / (name+".bin")).open("rb") as f:
            buf = f.read(expected+1)
        require(len(buf) == expected, f"{name} needs {expected} bytes")
        return buf
    pair = sweep_pair.load(directory) if sweep else [
        read(name, size) for name, size in zip(NRF_FILES, (short.SIZE, short.FRAMES_SIZE,
        wire.BENCH.size, wire.QUEUE.size, wire.HEAD.size), strict=True)]
    return read("shadow_watch", watch_size(sweep)), pair


def save(directory, result, rows):
    directory.mkdir(exist_ok=False)
    with (directory/"ticks.csv").open("x", encoding="utf-8-sig", newline="") as f:
        csvout = csv.DictWriter(f, fieldnames=list(rows[0]))
        csvout.writeheader()
        csvout.writerows(rows)
    with (directory/"report.json").open("x", encoding="utf8", newline="\n") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directory", type=Path)
    ap.add_argument("--source", choices=("fixed", "sensors"), required=True)
    ap.add_argument("--session", choices=("SRF1", "NRF1"), required=True)
    ap.add_argument("--out", type=Path, help="create a NEW directory with report.json and ticks.csv")
    condition = ap.add_mutually_exclusive_group(required=True)
    condition.add_argument("--dark", action="store_true")
    condition.add_argument("--bearing", type=float)
    condition.add_argument("--diagnostic", action="store_true", help="variable light, no direction claim")
    args = ap.parse_args()
    try:
        sweep = args.session == "SRF1"
        report, rows = inspect(*load(args.directory, sweep), sweep=sweep, physical=args.source == "sensors",
                               dark=args.dark, bearing=args.bearing, diagnostic=args.diagnostic)
        if args.out:
            save(args.out, report, rows)
        print(json.dumps(report, indent=2, allow_nan=False))
        if report["issues"]:
            raise SystemExit(1)
    except (OSError, ValueError) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
