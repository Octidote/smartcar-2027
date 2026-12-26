"""Cross-check the 160 kS/s, 12-count detector in matched simulated routes. No RF hardware."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from statistics import median

from compare_sweep_bias import FIELDS, ORDERS, EDGES, BIASES
from compare_sweep_level import rows, save, trial, completed, summary, paired

MODES={"flat":(4,"fixed",None),"level":(4,"level",60)}
LEVELS=(.025,.1)
PHASE=1


def run(job,orders=ORDERS):
    edge,bias,retention,name,field=job
    records=trial((name,40,PHASE,field),orders,bias=bias,edge=edge,angle=0,mounts=MODES,
                  bench160=True,retention=retention)
    return [dict(edge=edge,retention=retention,rate=160000,threshold=12,**r) for r in records]


def group(data,orders=ORDERS):
    keys=set(product(EDGES,BIASES,LEVELS,MODES,"CDEF",orders.split(",")))
    table={}
    for r in data:
        key=(r["edge"],int(r["bias_deg"]),float(r["retention"]),r["mount"],r["layout"],r["order"])
        if key not in keys:
            raise ValueError(f"Unexpected, duplicate or mispaired run {key}")
        keys.remove(key)
        height,mode,tau=MODES[r["mount"]]
        fixed=dict(pitch_deg=0,level_ms="" if tau is None else tau,wave_deg=5,wave_hz=2,
                   transport_ms=3,emitter_mm=15,dwell_ms=35,rise_mm=height,mode=mode,radius_mm=40,
                   mount_deg=0,configured_deg=0,frame_ms=4,jitter_ms=1,capture_phase_ms=PHASE,
                   rate=160000,threshold=12)
        if (any(str(r[k])!=str(v) for k,v in fixed.items()) or r["layout"] not in r["layouts"]
            or (r["layouts"],int(r["scan_step_ns"])) not in FIELDS
            or r["outcome"] not in ("complete","position_limit","field_hold","timeout","clearance_breach","wheel_fault")
            or completed(r)!=(int(r["triggers"])==5) or not 0<=int(r["triggers"])<=5
            or not 0<=int(r["near_reverse_ticks"])<=int(r["near_wrong_ticks"])<=int(r["near_drive_ticks"])
            or not 0<=int(r["max_missed_frames"])<=int(r["windows"])
            or min(int(r["shell_no_detection"]),int(r["shell_bad_bearing"]))<0
            or not int(r["shell_no_detection"])+int(r["shell_bad_bearing"])<=int(r["shell_windows"])<=int(r["windows"])
            or not 0<int(r["time_ms"])<=145000):
            raise ValueError(f"Settings or route data changed {key}")
        table.setdefault(key[:4],{})[key[4:]]=r
    if keys:
        raise ValueError(f"Missing {len(keys)} routes")
    return table


def describe(d):
    data=list(d.values())
    if any(map(completed,data)):
        return summary(data)
    return dict(completed=0,runs=len(data),finish_ms=None,
                lost_ms=median(int(r["max_missed_frames"])*4 for r in data),
                wrong=sum(int(r["near_wrong_ticks"]) for r in data),
                driven=sum(int(r["near_drive_ticks"]) for r in data))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--generate",action="store_true")
    p.add_argument("--workers",type=int,default=2,choices=(1,2,3,4))
    args=p.parse_args()
    if args.generate:
        if args.path.exists():
            p.error("Fresh path required")
        jobs=list(product(EDGES,BIASES,LEVELS,MODES,FIELDS))
        batches=[]
        with ThreadPoolExecutor(args.workers) as pool:
            for j,batch in zip(jobs,pool.map(run,jobs)):
                print(j,len(batch),sum(map(completed,batch)),flush=True)
                batches.append(batch)
        group(r for b in batches for r in b)
        save(args.path,batches)
    table=group(rows(args.path))
    for k,d in table.items():
        print(k,describe(d))
        base=table[(*k[:3],"flat")]
        if k[-1]=="level" and any(completed(base[z]) and completed(d[z]) for z in base):
            print("paired",paired(base,d))
