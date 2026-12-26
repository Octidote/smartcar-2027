"""Paired optical checks for receiver algorithms, spacers and pitch leveling."""

import argparse
import csv
from functools import partial
from concurrent.futures import ThreadPoolExecutor
from itertools import permutations, product
from pathlib import Path
from statistics import median
import subprocess
import sys

from compare_head_level import OPTIONS, ORDERS, ROOT


def cases(full=False, uart=None, phases=False, mount=False, level=False, weak=False, pool=False, stream=False):
    if uart:
        modes = ("reject", "reject_rise4") if mount else ("stock", "reject")
        if level:
            modes = ("reject_rise4", "reject_rise4_level60")
        if weak:
            modes = ("reject", "weak")
        if pool:
            modes = ("pool", "pool_rise4", "pool_rise4_level60") if level else ("weak", "pool")
        if stream:
            modes = ("stream", "stream_rise4", "stream_rise4_level60") if level else ("pool", "stream")
        for retention, mode, phase in product((0.025, 0.1), modes, range(4 if phases else 1)):
            yield "CD", 240, retention, mode, full, uart, phase
        return
    if full:
        for diameter, retention, mode in product((240, 250), (0.025, 0.1), ("stock", "reject")):
            yield "CD", diameter, retention, mode, True, None, 0
        return
    for mode in ("stock", "phase", "reject"):
        yield "AB", 240, 0.1, mode, False, None, 0
    for diameter, retention, mode in product((240, 250), (0.025, 0.1), ("stock", "reject")):
        yield "CD", diameter, retention, mode, False, None, 0


def fixed_poses(case, *, scan_step_ns=None):
    diameter, retention, mode = case
    rise = 0 if mode in ("reject", "weak", "pool", "stream") else 4
    command = [sys.executable, "tools/check_firmware.py", "--sweep-courses", "--sweep-uart", "jitter",
               "--sweep-fixed-poses", "--reject-10k", "--sweep-pitch-wave", "5", "2", "--sweep-half-angle-deg", "75",
               "--sweep-shell-diameter-mm", str(diameter), "--sweep-head-rise-mm", str(rise),
               "--sweep-shell-retention", str(retention)]
    if mode.startswith("stream"):
        command[command.index("--reject-10k")] = "--stream-150k"
        if scan_step_ns is not None:
            command.extend(["--scan-step-ns", str(scan_step_ns)])
    if mode in ("level60", "pool_rise4_level60", "stream_rise4_level60"):
        command.extend(["--sweep-level-ms", "60"])
    if mode == "weak":
        command.append("--weak-carrier")
    if mode.startswith("pool"):
        command.append("--phase-pool")
    rows = list(csv.DictReader(subprocess.check_output(command, cwd=ROOT, text=True).splitlines()))
    if len(rows) != 640 or len({(r["distance_mm"], r["bearing_deg"]) for r in rows}) != 640:
        raise ValueError(f"Missing or repeated pose in {case}")
    timing = {} if scan_step_ns is None else {"scan_step_ns": scan_step_ns}
    return [dict(diameter_mm=diameter, retention=retention, mount=mode, **timing, **r) for r in rows]


def pose_summary(rows):
    groups = {}
    for r in rows:
        group = (r["diameter_mm"], r["retention"], r["mount"])
        groups.setdefault(group, []).append(r)
    for key, group in groups.items():
        print(*key, {k: sum(int(r[k]) for r in group)
                     for k in ("windows", "no_direct", "below_threshold", "missed", "wrong", "accurate")})
    prefix = "stream" if any(r["mount"] == "stream" for r in rows) else "pool"
    if any(r["mount"] == prefix + "_rise4_level60" for r in rows):
        pairs = {}
        for r in rows:
            key = tuple(r[k] for k in ("diameter_mm", "retention", "distance_mm", "bearing_deg"))
            pairs.setdefault(key, {})[r["mount"]] = int(r["accurate"])
        delta = [r[prefix + "_rise4_level60"] - r[prefix + "_rise4"] for r in pairs.values()]
        print("Level vs raised fixed, accurate windows added", sum(delta), "better/equal/worse poses",
              sum(n > 0 for n in delta), delta.count(0), sum(n < 0 for n in delta))


def run(case, *, selected_orders=None, scan_step_ns=None, coherent=False, stagger=False):
    layouts, diameter, retention, mode, full, uart, phase = case
    options = OPTIONS if layouts in ("CD", "EF") else ["--sweep-courses", "--sweep-half-angle-deg", "75"]
    if layouts == "EF":
        options = ["rectangular" if x == "edge" else x for x in options]
    orders = ORDERS if layouts in ("CD", "EF") else "12345,21543,34521,45213,53124"
    if full:
        orders = ",".join("".join(p) for p in permutations("12345"))
    elif selected_orders:
        orders = selected_orders
    command = [sys.executable, "tools/check_firmware.py", *options, "--sweep-orders", orders,
               "--sweep-field-diagnostics", "--sweep-shell-diameter-mm", str(diameter),
               "--sweep-shell-retention", str(retention), "--sweep-pitch-wave", "5", "2"]
    decoder = mode.split("_", 1)[0]
    if decoder in ("reject", "pool", "stream"):
        command.append({"pool": "--phase-pool", "stream": "--stream-150k", "reject": "--reject-10k"}[decoder])
        if "_rise4" in mode:
            command.extend(["--sweep-head-rise-mm", "4"])
        if mode.endswith("_level60"):
            command.extend(["--sweep-level-ms", "60"])
    elif mode == "weak":
        command.append("--weak-carrier")
    elif mode == "phase":
        command.extend(["--sweep-head-min-tone-fraction", "0.54"])
    if uart:
        command.extend(["--sweep-uart", uart, "--sweep-uart-phase", str(phase)])
    if scan_step_ns is not None:
        command.extend(["--scan-step-ns", str(scan_step_ns)])
    if coherent:
        command.append("--stream-coherent")
    if stagger:
        command.append("--stream-stagger")
    rows = list(csv.DictReader(subprocess.check_output(command, cwd=ROOT, text=True).splitlines()))
    expected = set(product(layouts, orders.split(",")))
    if len(rows) != len(expected) or {(r["layout"], r["order"]) for r in rows} != expected:
        raise ValueError(f"Missing or repeated run in {case}")
    timing = {} if scan_step_ns is None else {"scan_step_ns": scan_step_ns}
    if coherent:
        timing["coherent"] = 1
    if stagger:
        timing["stagger"] = 1
    return [dict(diameter_mm=diameter, retention=retention, receiver=mode, **timing, **r) for r in rows]


def report(rows):
    for layouts, retention in [("AB", 0.1), ("CD", 0.025), ("CD", 0.1), ("EF", 0.025)]:
        groups = {}
        for r in rows:
            if r["layout"] in layouts and float(r["retention"]) == retention:
                key = int(r["diameter_mm"]), r["layout"], r["order"], r.get("capture_phase_ms"), r.get("jitter_ms")
                key += (r.get("scan_step_ns"),)
                group = groups.setdefault(r["receiver"], {})
                if key in group:
                    raise ValueError(f"Repeated trial {key}")
                group[key] = r
        if not groups:
            continue
        baseline = ("stream" if layouts == "EF" else
                    "stream_rise4" if "stream_rise4_level60" in groups else
                    "pool" if "stream" in groups else
                    "pool_rise4" if "pool_rise4_level60" in groups else
                    "weak" if "pool" in groups else
                    "reject_rise4" if "reject_rise4_level60" in groups else
                    "reject" if "reject_rise4" in groups or "weak" in groups else "stock")
        print("Reference:", baseline)
        reference = groups[baseline]
        for receiver, group in groups.items():
            if group.keys() != reference.keys():
                raise ValueError("Unpaired routes")
            before = {k for k, r in reference.items() if r["outcome"] == "complete"}
            after = {k for k, r in group.items() if r["outcome"] == "complete"}
            paired = before & after
            delta = [int(group[k]["time_ms"]) - int(reference[k]["time_ms"]) for k in paired]
            print(layouts, retention, receiver, f"{len(after)}/{len(group)} +{len(after-before)} -{len(before-after)}",
                  "paired median time change (ms)", median(delta) if delta else "n/a",
                  "bad bearings", sum(int(r["shell_bad_bearing"]) for r in group.values()))
            if receiver in ("reject_rise4_level60", "weak", "pool", "pool_rise4_level60", "stream", "stream_rise4", "stream_rise4_level60") and paired and group is not reference:
                gaps = [int(group[k]["frame_ms"]) * (int(group[k]["max_missed_frames"]) -
                        int(reference[k]["max_missed_frames"])) for k in paired]
                print("paired longest optical miss (ms)", median(gaps), "shorter/equal/longer",
                      sum(t < 0 for t in gaps), gaps.count(0), sum(t > 0 for t in gaps))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--full", action="store_true", help="All 120 orders on C/D instead of the short run")
    parser.add_argument("--orders", help="Comma-separated distinct lamp orders for paired UART runs")
    parser.add_argument("--scan-step-ns", type=int, help="Apply a modeled ADC channel interval on all 150 kS/s mounts")
    parser.add_argument("--uart", choices=("fixed", "jitter"), help="4 ms paired runs on C/D, stock 240 mm shell")
    parser.add_argument("--phases", action="store_true", help="Repeat the UART sweep at all four capture phases")
    experiment = parser.add_mutually_exclusive_group()
    experiment.add_argument("--rectangles", action="store_true",
                            help="Fixed 150 kS/s mounts, 2.5%% retention, both rectangular layouts and 560/700 ns")
    experiment.add_argument("--mount", action="store_true", help="Compare 0 and 4 mm rise with rejection and UART timing")
    parser.add_argument("--level", action="store_true", help="Compare fixed and 60 ms leveling at 4 mm rise with rejection")
    experiment.add_argument("--poses", action="store_true", help="Compare the same 640 stationary poses per shell and retention")
    receiver = parser.add_mutually_exclusive_group()
    receiver.add_argument("--stream-150k", action="store_true", help="Compare 150 vs pooled 160 kS/s, or all three 150 kS/s mounts with --level")
    receiver.add_argument("--weak", action="store_true", help="Compare the host-only weak detector at stock height")
    receiver.add_argument("--pool", action="store_true", help="Compare weak carrier estimates, or use pooled estimates for all three mounts with --level")
    args = parser.parse_args()
    if args.rectangles and (args.level or args.uart or args.full or args.phases or args.orders is not None or
                            args.weak or args.pool or args.stream_150k or args.scan_step_ns is not None):
        parser.error("--rectangles is a standalone paired experiment")
    if args.scan_step_ns is not None and (not args.stream_150k or not args.level or not 0 <= args.scan_step_ns <= 833):
        parser.error("--scan-step-ns needs --stream-150k --level and 0..833 ns")
    if args.orders is not None:
        selected = args.orders.split(",")
        if (not args.uart or args.poses or args.full or len(set(selected)) != len(selected) or
                any(sorted(order) != list("12345") for order in selected)):
            parser.error("--orders needs distinct permutations of 12345 with --uart, without --full or --poses")
    if args.stream_150k and (args.mount or not (args.uart or (args.level and args.poses))):
        parser.error("--stream-150k needs --uart or --level --poses, without --mount")
    if (args.weak or args.pool) and (args.mount or (args.weak and args.level) or not (args.poses or args.uart)):
        parser.error("Use --poses or --uart with weak estimates. Only --pool supports --level")
    if args.poses and (args.phases or args.full or args.uart):
        parser.error("--poses uses the optical signal only, without UART delivery or route selection")
    if args.mount and args.level:
        parser.error("--mount and --level cannot be combined")
    if (args.phases or args.mount or (args.level and not args.poses)) and not args.uart:
        parser.error("--phases, --mount and route leveling require --uart")
    if args.output.exists():
        parser.error("Choose a new output file")
    with ThreadPoolExecutor(max_workers=3) as pool:
        if args.rectangles:
            rows = []
            for step in (560, 700):
                routes = [("EF", 240, .025, mode, True, "jitter", 0) for mode in ("stream", "stream_rise4")]
                group = [r for block in pool.map(partial(run, scan_step_ns=step), routes) for r in block]
                print("Channel interval (ns)", step)
                report(group)
                rows.extend(group)
        elif args.poses:
            modes = ("weak", "pool") if args.pool else ("reject", "weak") if args.weak else ("fixed", "level60")
            if args.pool and args.level:
                modes = ("pool", "pool_rise4", "pool_rise4_level60")
            if args.stream_150k:
                modes = ("stream", "stream_rise4", "stream_rise4_level60")
            grid = product((240, 250), (0.025, 0.1), modes)
            worker = partial(fixed_poses, scan_step_ns=args.scan_step_ns)
            rows = [r for block in pool.map(worker, grid) for r in block]
            pose_summary(rows)
        else:
            routes = cases(args.full, args.uart, args.phases, args.mount, args.level, args.weak, args.pool, args.stream_150k)
            worker = partial(run, selected_orders=args.orders, scan_step_ns=args.scan_step_ns)
            rows = [r for block in pool.map(worker, routes) for r in block]
            report(rows)
    fields = list(dict.fromkeys(k for r in rows for k in r))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
