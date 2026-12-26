"""Hold robot position fixed and compare the same sight lines under different pitch fixtures."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
import subprocess
import sys

from compare_sweep_level import MOUNTS, ROOT, rows, save

DISTANCES = (50,75,100,125,150,175,200,225,250,275,300,325,350,375,400,450,500,600,800,1000)
STEPS = (560,700)
SHELLS = (240,250)
LEVELS = (.025,.1)
METRICS = ("windows","no_direct","below_threshold","missed","wrong","accurate")


def run(case):
    name,diameter,retention,step=case
    height,_,tau=MOUNTS[name]
    cmd = [sys.executable,"tools/check_firmware.py","--sweep-courses","--sweep-uart","jitter",
           "--sweep-fixed-poses","--stream-150k","--stream-coherent","--sweep-clock",
           "--scan-step-ns",str(step),"--sweep-pitch-wave","5","2","--sweep-half-angle-deg","75",
           "--sweep-shell-diameter-mm",str(diameter),"--sweep-head-rise-mm",str(height),
           "--sweep-shell-retention",str(retention),"--sweep-wedge-deg","-2",
           "--window-edge","wide-cut","--shadow-retained","0"]
    if tau is not None:
        cmd+=["--sweep-level-ms",str(tau)]
    text=subprocess.check_output(cmd,cwd=ROOT,text=True)
    return [dict(mount=name,diameter_mm=diameter,retention=retention,step_ns=step,rise_mm=height,
                 level_ms="" if tau is None else tau,pitch_deg=-2,**r) for r in csv.DictReader(text.splitlines())]


def group(data,cases=None):
    cases=cases or list(product(MOUNTS,SHELLS,LEVELS,STEPS))
    expected=set(product(cases,DISTANCES,(j*11.25 for j in range(32))))
    groups={}
    for r in data:
        name=r["mount"]
        case=(name,int(r["diameter_mm"]),float(r["retention"]),int(r["step_ns"]))
        key=(case,int(r["distance_mm"]),float(r["bearing_deg"]))
        if key not in expected:
            raise ValueError(f"Unexpected, repeated or mispaired pose {key}")
        expected.remove(key)
        h,_,tau=MOUNTS[name]
        n,blocked,weak,lost,wrong,good=[int(r[k]) for k in METRICS]
        miss,unusable=[int(r[k]) for k in ("max_miss_ms","max_unusable_ms")]
        if (str(r["level_ms"])!=("" if tau is None else str(tau)) or int(r["rise_mm"])!=h or
            float(r["pitch_deg"])!=-2 or n!=250 or n!=lost+wrong+good or
            min(blocked,weak,lost,wrong,good)<0 or max(blocked,weak)>n or
            miss%4 or unusable%4 or not 0<=miss<=unusable<=(lost+wrong)*4 or
            miss>lost*4 or bool(lost)!=bool(miss) or bool(lost+wrong)!=bool(unusable)):
            raise ValueError(f"Invalid pose {key}")
        groups.setdefault(name,{})[(*case[1:],*key[1:])]=r
    if expected:
        raise ValueError(f"Missing {len(expected)} poses")
    return groups


def summary(data):
    return {k:sum(int(r[k]) for r in data.values()) for k in METRICS}


def paired(fixed,moving):
    if fixed.keys()!=moving.keys():
        raise ValueError("Unpaired poses")
    changes=[int(moving[k]["accurate"])-int(r["accurate"]) for k,r in fixed.items()]
    return dict(better=sum(d>0 for d in changes),same=changes.count(0),worse=sum(d<0 for d in changes),
                net=sum(changes),longer=sum(int(moving[k]["max_unusable_ms"])>int(r["max_unusable_ms"])
                                           for k,r in fixed.items()))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--generate", action="store_true")
    p.add_argument("--workers",type=int,default=2,choices=(1,2,3,4))
    args=p.parse_args()
    if args.generate:
        if args.path.exists():
            p.error("Choose a fresh path")
        jobs=list(product(MOUNTS,SHELLS,LEVELS,STEPS))
        with ThreadPoolExecutor(args.workers) as pool:
            batches=[]
            for j,b in zip(jobs,pool.map(run,jobs)):
                print(j,summary(group(b,[j])[j[0]]),flush=True)
                batches.append(b)
        save(args.path,batches)
    table=group(rows(args.path))
    for name,records in table.items():
        print(name,summary(records))
        if name!="current":
            print("vs control",paired(table["current" if name=="spaced" else "spaced"],records))
