"""Steering regression with the routed PCB2, weak carrier, jitter and fixed interlocks."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess

from compare_head_alignment import FULL,HOLDOUT,ROOT,Trial,save,validate
from report_edge_level import summary

FAILED = "23145,23415,31425,31524,51342,13542"
SCREEN = ",".join(dict.fromkeys((FAILED + "," + HOLDOUT).split(",")))
FIELDS = (("CD",560),("EF",700))
CANDIDATES = ("direct","gain-4","gain-6","gain-8")


def command(trial,orders,profile,phase=0):
    cmd = trial.command(orders)+["--window-edge","wide-cut","--shadow-retained","0"]
    if profile=="direct":
        cmd.remove("--sweep-interior-arc")
    elif profile!="base" and not profile.startswith("mount-"):
        cmd.extend(["--sweep-turn-profile",profile])
    if phase:
        cmd.extend(["--sweep-uart-phase",str(phase)])
    return cmd


def run(spec):
    candidate,layout,step,radius,orders,phase = spec
    angle=float(candidate[6:]) if candidate.startswith("mount-") else 0
    trial=Trial(radius_mm=radius,layouts=layout,scan_step_ns=step,mount_deg=angle,configured_deg=angle)
    result=subprocess.check_output(command(trial,orders,candidate,phase),text=True,cwd=ROOT)
    rows=validate(trial,orders,list(csv.DictReader(result.splitlines())))
    return [dict(profile=candidate,edge="wide-cut",shadow_retained=0,**r) for r in rows]


def plan(kind):
    if kind=="unseen":
        # Preserve paired baselines. Exclude the orders used for screening.
        remainder=",".join(x for x in FULL.split(",") if x not in SCREEN.split(","))
        return [(p,l,t,40,remainder,i) for i in (1,2,3) for l,t in FIELDS for p in ("base","arc-10")]
    if kind=="confirm":
        return [("arc-10",l,t,r,FULL,0) for r in (40,50) for l,t in FIELDS]
    if kind=="phase":
        return [(p,l,t,40,SCREEN,i) for i in (1,2,3) for l,t in FIELDS for p in ("base","arc-10")]
    if kind=="mount":
        return [(p,l,t,40,SCREEN,0) for p in ("mount-22.5","mount-11.25","mount--11.25") for l,t in FIELDS]
    if kind=="arc":
        return [(p,l,t,40,SCREEN,0) for p in ("arc-10","arc-20","arc-30","gain-2") for l,t in FIELDS]
    if kind=="screen":
        return [(p,l,t,40,SCREEN,0) for p in CANDIDATES for l,t in FIELDS]
    raise ValueError(kind)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=("screen","arc","mount","confirm","phase","unseen"))
    p.add_argument("output",type=Path)
    args=p.parse_args()
    specs=plan(args.kind)
    if args.output.exists():
        p.error("Use a new output path")
    with ThreadPoolExecutor(3) as pool:
        batches=[]
        for spec,rows in zip(specs,pool.map(run,specs)):
            print(spec[:4],summary(rows),[(r["layout"],r["order"],r["outcome"]) for r in rows if r["outcome"]!="complete"],flush=True)
            batches.append(rows)
    save(args.output,batches)


if __name__=="__main__":
    main()
