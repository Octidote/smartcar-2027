"""Compare a fixed head, a 2-degree shim and one-axis levelling at identical board height."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import median
import subprocess

from compare_fixed_pitch import FIELDS, HOLDOUT, screen_orders, Trial, command, validate, ROOT, save
from report_edge_level import paired, summary, completed

MODES = ("fixed", "shim", "level")


def orders():
    return ",".join(o for o in HOLDOUT.split(",") if o not in screen_orders().split(","))


def run(spec):
    bias, mode, layouts, step = spec
    trial = Trial(bias_deg=bias, radius_mm=40, rise_mm=4, mode="level" if mode=="level" else "fixed",
                  scan_step_ns=step, layouts=layouts)
    cmd = command(trial, orders(), "arc-10", 1)
    cmd[cmd.index("--sweep-pitch-wave")+1] = "5"
    if mode == "shim":
        cmd.extend(["--sweep-wedge-deg", "-2"])
    text = subprocess.check_output(cmd, text=True, cwd=ROOT)
    return [dict(installation=mode, **row) for row in validate(trial, orders(), list(csv.DictReader(text.splitlines())))]


def report(path):
    groups = {(bias, m): {} for bias in (0, 6, -6) for m in MODES}
    expected = {(l, o) for layout, step in FIELDS for l in layout for o in orders().split(",")}
    with path.open(encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            mode = r["installation"]
            rows = groups[int(r["bias_deg"]), mode]
            k = r["layout"], r["order"]
            if (k not in expected or k in rows or r["layout"] not in r["layouts"]
                    or (r["layouts"], int(r["scan_step_ns"])) not in FIELDS
                    or r["mode"] != ("level" if mode=="level" else "fixed")
                    or (r["rise_mm"], r["radius_mm"], r["capture_phase_ms"], r["frame_ms"]) != ("4","40","1","4")
                    or completed(r) != (r["triggers"]=="5")):
                raise ValueError(k)
            rows[k] = r
    if any(set(g) != expected for g in groups.values()):
        raise ValueError("Unpaired fields or orders")
    for (bias, mode), g in groups.items():
        fixed = groups[bias, "fixed"]
        d = summary(g.values())
        timings = [int(g[k]["time_ms"])-int(fixed[k]["time_ms"]) for k in g
                   if completed(g[k]) and completed(fixed[k])]
        print(bias, mode, d["completed"], len(g), d["lost_ms"], d["wrong"], d["driven"],
              paired(fixed, g) if timings else None, median(timings) if timings else None)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("path", type=Path)
    p.add_argument("--generate", action="store_true")
    args = p.parse_args()
    if args.generate:
        if args.path.exists():
            p.error("Choose a fresh file")
        specs = [(b, m, l, t) for b in (0, 6, -6) for m in MODES for l, t in FIELDS]
        with ThreadPoolExecutor(2) as pool:
            save(args.path, list(pool.map(run, specs)))
    report(args.path)
