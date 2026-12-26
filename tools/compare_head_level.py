"""Paired optical stress runs with identical lamp orders and initial noise seed."""

import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from statistics import median
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
ORDERS = "12435,13542,14253,15234,21354,23451,25143,25431,31254,32415,35124,41325,43251,45231,51432,53214"
OPTIONS = (
    "--sweep-courses --sweep-layouts edge --sweep-profile gyro_rate_integral --sweep-scenario narrow_trigger_head "
    "--sweep-pursuit-mps 0.40 --sweep-brake-mps2 0.212 --sweep-coast-mps2 0.212 --sweep-reverse-timeout-ms 2500 "
    "--sweep-bench-clearance --sweep-interior-arc --sweep-half-angle-deg 75"
).split()


def run(case):
    diameter, retention, wave, tau, rise = case
    command = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--sweep-orders", ORDERS,
               "--sweep-shell-diameter-mm", str(diameter), "--sweep-shell-retention", str(retention),
               "--sweep-head-rise-mm", str(rise), "--sweep-pitch-wave", str(wave), "2"]
    if tau is not None:
        command.extend(["--sweep-level-ms", str(tau)])
    output = subprocess.check_output(command, cwd=ROOT, text=True)
    rows = list(csv.DictReader(output.splitlines()))
    expected = set(product("CD", ORDERS.split(",")))
    if len(rows) != len(expected) or {(r["layout"], r["order"]) for r in rows} != expected:
        raise ValueError(f"Incomplete or repeated trial in {case}")
    return [dict(diameter_mm=diameter, retention=retention, rise_mm=rise, wave_deg=wave, tau_ms=tau if tau is not None else "fixed",
                 **r) for r in rows]


def summary(rows):
    for diameter in sorted({r["diameter_mm"] for r in rows}):
        results = {}
        for r in rows:
            if r["diameter_mm"] != diameter or str(r["wave_deg"]) != "5":
                continue
            key = r["retention"], r["layout"], r["order"]
            group = results.setdefault((str(r["rise_mm"]), str(r["tau_ms"])), {})
            if key in group:
                raise ValueError("Repeated route")
            group[key] = r
        fixed, level = results["4", "fixed"], results["4", "60"]
        if fixed.keys() != level.keys():
            raise ValueError("Unpaired routes")
        paired = [k for k in fixed if fixed[k]["outcome"] == level[k]["outcome"] == "complete"]
        delta = [20 * (int(level[k]["max_missed_frames"]) - int(fixed[k]["max_missed_frames"]))
                 for k in paired]
        print(diameter, "mm, 4 mm rise, 60 ms vs fixed, paired completions", len(delta),
              "longest miss shorter/equal/longer", sum(d < 0 for d in delta), delta.count(0),
              sum(d > 0 for d in delta), "median change (ms)", median(delta) if delta else "n/a")
    for retention in sorted({r["retention"] for r in rows}):
        groups = {}
        for row in rows:
            if row["retention"] == retention:
                key = row["diameter_mm"], row["layout"], row["order"]
                groups.setdefault((row["rise_mm"], row["wave_deg"], row["tau_ms"]), {})[key] = row
        reference = next(group for (h, w, t), group in groups.items()
                         if str(h) == "4" and str(w) == "5" and t == "fixed")
        wins = {key for key, r in reference.items() if r["outcome"] == "complete"}
        for mode, group in groups.items():
            if group.keys() != reference.keys():
                raise ValueError("Unpaired routes")
            complete = {key for key, r in group.items() if r["outcome"] == "complete"}
            paired = complete & wins
            delta = [20 * (int(group[k]["max_missed_frames"]) - int(reference[k]["max_missed_frames"]))
                     for k in paired]
            print(retention, mode, f"{len(complete)}/{len(group)} +{len(complete-wins)} -{len(wins-complete)}",
                  "paired median longest miss change (ms)", median(delta) if delta else "n/a", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--read", action="store_true", help="Summarize a saved sweep without running or writing")
    args = parser.parse_args()
    if args.read:
        with args.output.open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        expected = set(product(("240", "250"), ("0.025", "0.1"),
                               (("4","5","fixed"), ("4","5","0"), ("4","5","60"),
                                ("4","0","fixed"), ("0","5","fixed")), "CD", ORDERS.split(",")))
        actual = {(r["diameter_mm"], r["retention"], (r["rise_mm"], r["wave_deg"], r["tau_ms"]),
                   r["layout"], r["order"]) for r in rows}
        if len(rows) != len(expected) or actual != expected:
            parser.error("Incomplete or repeated trial in saved sweep")
        summary(rows)
        return
    if args.output.exists():
        parser.error("Please choose a new CSV path")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    cases = [(d, r, w, tau, rise) for d, r in product((240, 250), (0.025, 0.1))
             for w, tau, rise in ((5, None, 4), (5, 0, 4), (5, 60, 4), (0, None, 4), (5, None, 0))]
    with ThreadPoolExecutor(max_workers=3) as pool:
        rows = [row for block in pool.map(run, cases) for row in block]
    summary(rows)
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
