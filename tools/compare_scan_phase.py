"""Matched course and single-source tests of the host-only channel-phase veto."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess

from compare_fixed_pitch import FIELDS, FULL, ROOT, parameters, validate, save
from compare_head_coherent import noise
from report_edge_level import summary, paired


def course(spec, *, margin=False, orders=FULL):
    layouts, step = spec
    trial, cmd = parameters((-2, 2, layouts, step, 40, orders, 0))
    flags = ["--scan-phase", *(["--phase-margin"] if margin else [])]
    data = subprocess.check_output([*cmd, *flags], text=True, cwd=ROOT)
    return [dict(pitch_deg=-2, profile="arc-10", edge="wide-cut", shadow_retained=0,
                 phase_margin_pct=3 if margin else 0, **r)
            for r in validate(trial, orders, list(csv.DictReader(data.splitlines())))]


def rows(path):
    with path.open(encoding="ascii", newline="") as f:
        return list(csv.DictReader(f))


def route_report(path):
    groups = []
    for i, src in enumerate((ROOT/"test/fixed-pitch-full.csv", path)):
        by_key = {}
        margins = set()
        for r in rows(src):
            if i == 0 and (r["pitch_deg"], r["capture_phase_ms"]) != ("-2", "0"):
                continue
            if i:
                margins.add(r["phase_margin_pct"])
            key = r["layout"], r["order"]
            if ([r[x] for x in ("pitch_deg","profile","edge","shadow_retained")] != ["-2","arc-10","wide-cut","0"]
                    or key in by_key or (r["layouts"], int(r["scan_step_ns"])) not in FIELDS
                    or r["layout"] not in r["layouts"]
                    or [r[x] for x in ("mode", "rise_mm", "radius_mm", "capture_phase_ms", "frame_ms",
                                       "jitter_ms", "dwell_ms")] != ["fixed","2","40","0","4","1","35"]
                    or (r["triggers"] == "5") != (r["outcome"] == "complete")):
                raise ValueError(key)
            by_key[key] = r
        if set(by_key) != {(l, o) for l in "CDEF" for o in FULL.split(",")}:
            raise ValueError("Missing layout/order")
        if i and margins not in ({"0"},{"3"}):
            raise ValueError("Mixed or unknown phase modes")
        groups.append(by_key)
    return [summary(g.values()) for g in groups], paired(*groups)


def matrix(margin=False):
    rows = []
    for image in (False, True):
        for r in noise(True, images=image, phase=True, margin=margin):
            rows.append(dict(sweep="images" if image else "noise", **r))
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind", choices=("routes", "matrix"))
    p.add_argument("path", type=Path)
    p.add_argument("--margin", action="store_true")
    p.add_argument("--generate", action="store_true")
    args = p.parse_args()
    if args.generate:
        if args.path.exists():
            p.error("Use a new path")
        if args.kind == "routes":
            with ThreadPoolExecutor(2) as pool:
                save(args.path, list(pool.map(lambda s: course(s, margin=args.margin), FIELDS)))
        else:
            save(args.path, [matrix(args.margin)])
    if args.kind == "routes":
        print(route_report(args.path))
    else:
        values = rows(args.path)
        for center in (40, 110, 190, 260, 340, 410, 490, 560, 640):
            band = [r for r in values if r["sweep"]=="images" and round(110+int(r["offset_hz"])/1000)==center]
            print(center, sum(int(r["detected"]) for r in band), sum(int(r["windows"]) for r in band),
                  max(int(r["longest"]) for r in band))
