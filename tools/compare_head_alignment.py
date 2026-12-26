"""Host-only paired checks of PCB2 installation, crossing assumptions and near-lamp steering."""
import argparse
import csv
import math
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from itertools import permutations, product
from pathlib import Path
import subprocess
import sys

from compare_head_coherent import HOLDOUT, OPTIONS, ROOT, noise
from check_head_tracking import CONDITIONS, FIELDS, evaluate, read_trials

FULL = ",".join(map("".join, permutations("12345")))
LEGACY = math.degrees(.25)


@dataclass(frozen=True)
class Trial:
    mount_deg: float = 0
    configured_deg: float = 0
    bias_deg: int = 0
    emitter_mm: float = 15
    radius_mm: int = 50
    dwell_ms: int = 35
    rise_mm: int = 0
    mode: str = "fixed"
    scan_step_ns: int = 560
    layouts: str = "CD"

    def command(self, orders):
        options = ["rectangular" if self.layouts == "EF" and x == "edge" else x for x in OPTIONS]
        args = [sys.executable, "tools/check_firmware.py", *options, "--sweep-orders", orders,
                "--sweep-field-diagnostics", "--sweep-uart", "jitter", "--stream-150k", "--stream-coherent",
                "--scan-step-ns", str(self.scan_step_ns), "--sweep-shell-retention", "0.025",
                "--sweep-pitch-wave", "4" if self.bias_deg else "5", "2", "--sweep-head-pitch-deg", str(self.bias_deg),
                "--sweep-head-rise-mm", str(self.rise_mm), "--sweep-mount-deg", str(self.mount_deg),
                str(self.configured_deg), "--sweep-crossing-mm", str(self.radius_mm), "--sweep-dwell-ms",
                str(self.dwell_ms), "--sweep-emitter-mm", str(self.emitter_mm)]
        return args + {"fixed": [], "level": ["--sweep-level-ms", "60"], "stagger": ["--stream-stagger"],
                       "tail": ["--stream-tail"], "wedge": ["--sweep-wedge-deg", "-5"]}[self.mode]


def plan(experiment):
    if experiment == "yaw":
        return [Trial(a,c,b,rise_mm=10 if b else 0) for b in (0,10)
                for a,c in ((LEGACY,LEGACY),(0,0),(5,0),(-5,0),(5,5),(-5,-5),(22.5,22.5),(-22.5,-22.5))]
    if experiment == "beacon":
        return [Trial(0,0,b,e,r,t,10 if b else 0) for b in (0,10)
                for e,r,t in ((0,50,35),(7.5,50,35),(15,40,35),(15,60,35),(15,50,10),(15,50,70),
                              (0,40,70),(0,60,10))]
    if experiment == "mount":
        return [Trial(bias_deg=b, radius_mm=r, rise_mm=h, mode=m)
                for b,r in ((0,50),(0,40),(10,50),(-10,50))
                for h,m in ((0,"fixed"),(0,"stagger"),(4,"fixed"),(4,"level"),(4,"wedge"))]
    if experiment == "full":
        return [Trial(radius_mm=r, rise_mm=h, scan_step_ns=step, layouts=layout)
                for layout,step in (("CD",560),("EF",700)) for r in (50,40) for h in (0,4)]
    if experiment == "tail":
        return [Trial(radius_mm=r, mode="tail", scan_step_ns=step, layouts=layout)
                for layout,step in (("CD",560),("EF",700)) for r in (50,40)]
    raise ValueError("Unknown alignment experiment")


def from_video(path):
    # Only fit the static mount. The simulated seam motion is already injected
    # in the course, so adding the observed dynamic excursion would count it twice.
    runs = read_trials(path)
    report = evaluate(runs, 0.0)
    yaw = math.degrees(report["static_head_to_body_yaw_rad"])
    static = [s for series in runs.values() for s in series if s[0] == "static"]
    offsets = [(math.remainder(angle-yaw,360), margin) for _,_,angle,margin in static]
    lower = max(d-m for d,m in offsets)
    upper = min(d+m for d,m in offsets)
    if not lower <= 0 <= upper:
        raise ValueError("Static measurements disagree with the fitted angle. Check marks and repeat.")
    actual = dict.fromkeys(math.remainder(yaw+d,360) for d in (0,lower,upper))
    return [Trial(angle,yaw,radius_mm=r,rise_mm=h)
            for angle in actual for r in (50,40) for h in (0,4)]


def prepare(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(FIELDS)
        for condition in CONDITIONS:
            for _ in range(3):
                writer.writerow([condition+"-01", condition, "", "", "", "", ""])


def validate(spec, orders, rows):
    if len(rows) != 2*len(orders.split(",")) or {(r["layout"],r["order"]) for r in rows} != set(
            product(spec.layouts, orders.split(","))):
        raise ValueError(f"Missing or duplicate routes for {spec}")
    for r in rows:
        n,wrong,reverse = (int(r[k]) for k in ("near_drive_ticks","near_wrong_ticks","near_reverse_ticks"))
        if not (0 <= reverse <= wrong <= n and 0 <= float(r["near_peak_deg"]) <= 180.001
                and 0 <= float(r["near_abs_deg_sum"]) <= 180.001*n):
            raise ValueError("Invalid steering statistics")
        if r["target_required_inside_ticks"] and int(r["target_required_inside_ticks"])*5 != spec.dwell_ms:
            raise ValueError("Wrong trigger dwell")
        if (r["outcome"] == "complete") != (r["triggers"] == "5"):
            raise ValueError("Inconsistent crossing count")
    return [dict(**asdict(spec), **r) for r in rows]


def run(spec, orders=HOLDOUT):
    lines = subprocess.check_output(spec.command(orders), cwd=ROOT, text=True).splitlines()
    return validate(spec, orders, list(csv.DictReader(lines)))


FINISH = ((Trial(),"35412"), (Trial(radius_mm=60),"52413"), (Trial(dwell_ms=10),"12453"),
          (Trial(bias_deg=-10),"54321"), (Trial(bias_deg=-10,mode="stagger"),"32541"))


def finish(case):
    spec, order = case
    records = []
    for tail in (False, True):
        cmd = spec.command(order) + ["--finish-trace"] + (["--stream-tail"] if tail else [])
        result = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True, check=True)
        runs = validate(spec, order, list(csv.DictReader(result.stdout.splitlines())))
        events = list(csv.DictReader(result.stderr.splitlines()))
        for row in runs:
            events_here = [e for e in events if e["width_m"] == e["length_m"] == {"C":"5","D":"7"}[row["layout"]]]
            if ([int(e["after_ms"]) for e in events_here] != list(range(5,61,5)) or
                    any(e["completion_ms"] != row["time_ms"] or e["drive"] != e["gate"] for e in events_here)):
                raise ValueError(f"Missing stop or inconsistent timing for {case}")
            records.extend(dict(**asdict(spec), tail=int(tail), layout=row["layout"], order=order, **e)
                           for e in events_here)
    return records


def summarize(rows):
    def total(key):
        return sum(int(r[key]) for r in rows)
    n = total("near_drive_ticks")
    return dict(completed=sum(r["outcome"] == "complete" for r in rows), runs=len(rows),
                wrong=total("near_wrong_ticks"), driven=n, reverse=total("near_reverse_ticks"),
                mean_deg=round(math.fsum(float(r["near_abs_deg_sum"]) for r in rows)/n,3) if n else None,
                peak_deg=max(float(r["near_peak_deg"]) for r in rows))


def save(path, groups):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="ascii", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(groups[0][0]), lineterminator="\n")
        writer.writeheader()
        for rows in groups:
            writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", choices=("yaw","beacon","mount","full","video","prepare","tail","cutoff","finish"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--tracking", type=Path, help="Seven-condition angle CSV for the video experiment")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output path")
    if bool(args.tracking) != (args.experiment == "video"):
        parser.error("Supply --tracking exactly for video")
    if args.experiment == "prepare":
        prepare(args.output)
        return
    if args.experiment == "finish":
        with ThreadPoolExecutor(max_workers=3) as pool:
            save(args.output,list(pool.map(finish,FINISH)))
        return
    if args.experiment == "cutoff":
        groups = [[dict(tail=int(tail), **r) for r in noise(True, cutoff=True, tail=tail)]
                  for tail in (False, True)]
        save(args.output, groups)
        return
    try:
        specs = from_video(args.tracking) if args.tracking else plan(args.experiment)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    orders = FULL if args.experiment in ("full","tail") else HOLDOUT
    with ThreadPoolExecutor(max_workers=3) as pool:
        groups = list(pool.map(lambda spec: run(spec, orders), specs))
    save(args.output, groups)
    for spec, rows in zip(specs, groups):
        print(spec, summarize(rows))


if __name__ == "__main__":
    main()
