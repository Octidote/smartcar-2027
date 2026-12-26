"""Paired PCB2 mounting comparison with identical wedge, clock, yaw and link delay."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from statistics import median
import subprocess

from compare_fixed_pitch import ROOT, FULL, FIELDS, parameters, validate, save
from compare_scan_phase import rows
from report_edge_level import completed, paired, summary

# Keep the -2 deg detector mounting angle even when the carriage levels.
MOUNTS = {"current": (2,"fixed",None), "spaced": (4,"fixed",None),
          "servo60": (4,"level",60), "ideal": (4,"level",0)}


def trial(case, orders=FULL, wave=5, *, bias=0, edge="wide-cut", angle=-2, mounts=MOUNTS, bench160=False, retention=.025):
    mount,radius,phase,(layouts,step) = case
    height,mode,tau = mounts[mount]
    spec,cmd = parameters((angle,height,layouts,step,radius,orders,phase,mode))
    cmd[cmd.index("--sweep-head-pitch-deg")+1] = str(bias)
    cmd[cmd.index("--window-edge")+1] = edge
    cmd[cmd.index("--sweep-shell-retention")+1] = str(retention)
    if tau is not None:
        cmd[cmd.index("--sweep-level-ms")+1] = str(tau)
    cmd[cmd.index("--sweep-pitch-wave")+1] = str(wave)
    if bench160:
        cmd.remove("--stream-150k")
        cmd.remove("--stream-coherent")
        cmd[cmd.index("--scan-step-ns")]="--bench160-step-ns"
        cmd.append("--reject-10k")
    else:
        cmd.append("--sweep-clock")
    cmd.extend(["--sweep-uart-ms","3"])
    data = subprocess.check_output(cmd,cwd=ROOT,text=True)
    records = validate(spec,orders,list(csv.DictReader(data.splitlines())))
    return [dict(mount=mount,pitch_deg=angle,level_ms="" if tau is None else tau,
                 wave_deg=wave,wave_hz=2,transport_ms=3,**dict(r,bias_deg=bias)) for r in records]


def group(data, radii=(40,50), phases=range(4), orders=FULL):
    keys = set(product(MOUNTS,radii,phases,"CDEF",orders.split(",")))
    table = {}
    for r in data:
        mount,radius,phase = r["mount"],int(r["radius_mm"]),int(r["capture_phase_ms"])
        key = (mount,radius,phase,r["layout"],r["order"])
        if key not in keys:
            raise ValueError(f"Duplicate or unexpected route {key}")
        keys.remove(key)
        height,mode,tau = MOUNTS[mount]
        fixed = dict(pitch_deg=-2,level_ms="" if tau is None else tau,wave_deg=5,wave_hz=2,
                     transport_ms=3,emitter_mm=15,dwell_ms=35,rise_mm=height,mode=mode,
                     mount_deg=0,configured_deg=0,bias_deg=0,frame_ms=4,jitter_ms=1)
        if (any(str(r[k])!=str(v) for k,v in fixed.items()) or r["layout"] not in r["layouts"] or
                (r["layouts"],int(r["scan_step_ns"])) not in FIELDS or
                completed(r)!=(int(r["triggers"])==5) or not 0<=int(r["triggers"])<=5 or
                not 0<=int(r["near_reverse_ticks"])<=int(r["near_wrong_ticks"])<=int(r["near_drive_ticks"]) or
                not 0<=int(r["max_missed_frames"])<=int(r["windows"]) or
                min(int(r["shell_no_detection"]),int(r["shell_bad_bearing"]))<0 or
                not int(r["shell_no_detection"])+int(r["shell_bad_bearing"])<=int(r["shell_windows"])<=int(r["windows"]) or
                r["outcome"] not in ("complete","position_limit","field_hold","timeout","clearance_breach","wheel_fault") or
                not 0<int(r["time_ms"])<=145000):
            raise ValueError(f"Inconsistent route {key}")
        table.setdefault((radius,mount),{})[key[2:]]=r
    if keys:
        raise ValueError(f"Missing {len(keys)} routes")
    return table


def report(table):
    for radius in sorted({k[0] for k in table}):
        for mount in MOUNTS:
            data = table[radius,mount]
            print(radius,mount,summary(data.values()))
            if mount=="current":
                continue
            start = "current" if mount=="spaced" else "spaced"
            ref = table[radius,start]
            deltas = [int(data[k]["time_ms"])-int(ref[k]["time_ms"]) for k in data
                      if completed(data[k]) and completed(ref[k])]
            print(start,"->",mount,paired(ref,data),"median paired finish ms",median(deltas))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path",type=Path)
    parser.add_argument("--generate",action="store_true")
    parser.add_argument("--workers",type=int,default=2,choices=(1,2,3,4))
    args = parser.parse_args()
    if args.generate:
        if args.path.exists():
            parser.error("Use a new path")
        jobs = list(product(MOUNTS,(40,50),range(4),FIELDS))
        batches = []
        with ThreadPoolExecutor(args.workers) as pool:
            for j,b in zip(jobs,pool.map(trial,jobs)):
                print(j,summary(b),flush=True)
                batches.append(b)
        group(r for b in batches for r in b)
        save(args.path,batches)
    report(group(rows(args.path)))
