"""Reproduce the 150 kS/s weak-window experiments. No motor or board access."""
import argparse
import csv
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
import subprocess
import sys
import tempfile

from compare_head_trigger import run, ROOT, OPTIONS

ROUTES = (("CD", 560, 0, .025), ("CD", 560, 4, .025),
          ("EF", 700, 0, .025), ("EF", 700, 4, .025),
          ("CD", 560, 0, .1), ("CD", 560, 4, .1),
          ("EF", 560, 0, .025), ("EF", 560, 4, .025))
DIAGNOSTICS = (("53412", 560, 0), ("15423", 560, 4), ("34521", 560, 4), ("14235", 700, 4))
HOLDOUT = "12453,13524,15324,21534,23154,25314,31425,32541,35412,41253,43521,45321,51243,52413,54123,54321"


def holdout(spec):
    candidate, phase = spec
    command = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--sweep-orders", HOLDOUT,
               "--sweep-field-diagnostics", "--sweep-shell-diameter-mm", "250", "--sweep-shell-retention", "0.025",
               "--sweep-pitch-wave", "6", "2.5", "--stream-150k", "--sweep-uart", "jitter",
               "--sweep-uart-phase", str(phase), "--scan-step-ns", "620", "--sweep-lamp-gap-ms", "75"]
    if candidate:
        command.append("--stream-coherent")
    rows = list(csv.DictReader(subprocess.check_output(command, text=True, cwd=ROOT).splitlines()))
    if len(rows) != 32 or {(r["layout"],r["order"]) for r in rows} != set(product("CD", HOLDOUT.split(","))):
        raise ValueError("Holdout trial missing or repeated")
    return [dict(candidate=candidate, **r) for r in rows]


def routes(spec, *, level=False, stagger=False):
    layout, step, rise, retention = spec
    mode = "stream_rise4" if rise else "stream"
    if level:
        if not rise:
            raise ValueError("Leveling requires the raised mount")
        mode += "_level60"
    case = (layout, 240, retention, mode, True, "jitter", 0)
    return run(case, scan_step_ns=step, coherent=True, stagger=stagger)


def leveling(spec):
    return routes(spec, level=True)


def staggered(spec):
    config, level = spec
    return routes(config, level=level, stagger=True)


TILTS = ((5,2,4), (-5,2,4), (10,4,10), (-10,4,10), (0,14,10))


def tilted(spec, *, wedge=None):
    bias, wave, rise, level = spec
    command = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--sweep-orders", HOLDOUT,
               "--sweep-field-diagnostics", "--sweep-shell-diameter-mm", "240", "--sweep-shell-retention", "0.025",
               "--sweep-pitch-wave", str(wave), "2", "--sweep-head-pitch-deg", str(bias),
               "--sweep-head-rise-mm", str(rise), "--stream-150k", "--stream-coherent",
               "--sweep-uart", "jitter", "--scan-step-ns", "560"]
    if level:
        command.extend(["--sweep-level-ms", "60"])
    if wedge is not None:
        command.extend(["--sweep-wedge-deg", str(wedge)])
    rows = list(csv.DictReader(subprocess.check_output(command, text=True, cwd=ROOT).splitlines()))
    if len(rows) != 32 or {(r["layout"],r["order"]) for r in rows} != set(product("CD", HOLDOUT.split(","))):
        raise ValueError("Tilted trial missing or repeated")
    extra = {} if wedge is None else {"wedge_deg": wedge}
    return [dict(bias_deg=bias, wave_deg=wave, rise_mm=rise, level=int(level), **extra, **r) for r in rows]


def wedged(spec):
    return tilted((*spec, False), wedge=-5)


def decisions(spec):
    order, step, rise = spec
    command = [sys.executable, "tools/check_firmware.py", *OPTIONS, "--stream-150k", "--stream-reasons",
               "--sweep-orders", order, "--scan-step-ns", str(step), "--sweep-head-rise-mm", str(rise),
               "--sweep-shell-retention", "0.025", "--sweep-uart", "jitter", "--sweep-field-diagnostics",
               "--sweep-pitch-wave", "5", "2"]
    rows = []
    for candidate in (0, 1):
        p = subprocess.run([*command, *(["--stream-coherent"] if candidate else [])],
                           cwd=ROOT, capture_output=True, text=True, check=True)
        result, = (r for r in csv.DictReader(p.stdout.splitlines()) if r["layout"] == "D")
        trace = [r for r in csv.DictReader(p.stderr.splitlines())
                 if r["width_m"] == r["length_m"] == "7" and float(r["distance_mm"]) <= 65]
        if not trace:
            raise ValueError("Empty near-lamp trace")
        counts = Counter(r["reason"] for r in trace)
        columns = ("valid", "coherent", "rail", "interference", "peak", "neighbor", "dropout", "turn",
                   "frequency", "coherence", "direction", "harmonics", "strong", "pwm")
        if counts.keys() - set(columns):
            raise ValueError("Unexpected decoder rejection")
        rows.append(dict(order=order, scan_step_ns=step, rise_mm=rise, candidate=candidate,
                         outcome=result["outcome"], time_ms=result["time_ms"], triggers=result["triggers"],
                         windows=len(trace), wrong=sum(int(r["wrong"]) for r in trace),
                         **{key: counts[key] for key in columns}))
    return rows


def noise(candidate, *, stagger=False, images=False, tail=False, cutoff=False, folded=False, phase=False, margin=False, sweep=False):
    if sweep and not stagger:
        raise ValueError("Sweep requires nonuniform sampling")
    if margin and not phase or phase and not candidate:
        raise ValueError("Phase margin requires the coherent phase comparison")
    if folded and (not candidate or stagger):
        raise ValueError("Pair folding is specific to the uniform coherent stream")
    with tempfile.TemporaryDirectory() as folder:
        exe = Path(folder) / "noise.exe"
        subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
                        "-pedantic", "-DHEAD_BENCH_QUEUED", "-DHEAD_BENCH_150K",
                        *(["-DTEST_STREAM_COHERENT"] if candidate else []),
                        *(["-DTEST_STREAM_STAGGER"] if stagger else []),
                        *(["-DHEAD_BENCH_COHERENT"] if folded else []),
                        *(["-DTEST_SCAN_PHASE"] if phase else []),
                        *(["-DTEST_PHASE_MARGIN"] if margin else []),
                        *(["-DTEST_SWEEP_CLOCK"] if sweep else []),
                        *(["-DTEST_IMAGE_SWEEP"] if images else []), "-Ifirmware/head",
                        *(["-DTEST_STREAM_TAIL"] if tail else []),
                        *(["-DTEST_CUTOFF_SWEEP"] if cutoff else []),
                        "test/head_weak_noise.c", "test/stream_150k.c",
                        "test/sweep_clock.c" if sweep else "firmware/head/beacon_150k.c",
                        "-lm", "-o", str(exe)], cwd=ROOT, check=True)
        return list(csv.DictReader(subprocess.check_output([str(exe)], text=True).splitlines()))


def aliases():
    rows = []
    for stagger in (False, True):
        for r in noise(True, stagger=stagger, images=True):
            hz = 110000 + int(r.pop("offset_hz"))
            rows.append(dict(stagger=int(stagger), hz=hz, **r))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", choices=("routes", "level", "stagger", "reasons", "noise", "baseline",
                                               "holdout", "stagger-noise", "aliases", "tilt", "wedge"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output path")
    if args.experiment in ("noise", "baseline", "stagger-noise"):
        rows = noise(args.experiment != "baseline", stagger=args.experiment == "stagger-noise")
    elif args.experiment == "aliases":
        rows = aliases()
    else:
        worker, configs = {"routes": (routes, ROUTES), "reasons": (decisions, DIAGNOSTICS),
                           "level": (leveling, [s for s in ROUTES if s[2] == 4]),
                           "tilt": (tilted, [(*spec, level) for spec in TILTS for level in (False, True)]),
                           "wedge": (wedged, TILTS),
                           "stagger": (staggered, [(s, level) for s in ROUTES for level in (False, True)
                                                   if not level or s[2] == 4]),
                           "holdout": (holdout, product((0,1), range(4)))}[args.experiment]
        with ThreadPoolExecutor(max_workers=3) as pool:
            rows = [row for group in pool.map(worker, configs) for row in group]
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("x", newline="", encoding="ascii") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(rows)} rows written to {args.output}")


if __name__ == "__main__":
    main()
