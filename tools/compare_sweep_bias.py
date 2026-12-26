"""Compare stock and review PCB2 with and without persistent head tilt; no hardware I/O."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from statistics import median

from compare_sweep_level import FIELDS, FULL, completed, paired, rows, save, summary, trial

# Same 15 orders as the earlier angle holdout. Fixed here to avoid future selection changes.
ORDERS="12453,13524,15324,21534,23154,25314,32541,35412,41253,43521,45321,51243,52413,54123,54321"
UNUSED=",".join(o for o in FULL.split(",") if o not in ORDERS.split(","))
EDGES=("stock","wide-cut")
BIASES=(0,6,-6)
PHASES=(1,3)
MOUNTS={"original":(0,"fixed",None),"flat":(4,"fixed",None),"level":(4,"level",60),
        "shim":(4,"fixed",None),"level2":(4,"level",60)}
ANGLES={"original":0,"flat":0,"level":0,"shim":-2,"level2":-2}
TRIMS={"trim3":(4,"fixed",None),"trim6":(4,"fixed",None)}
CONFIRM={"flat":MOUNTS["flat"],"level":MOUNTS["level"],"fixed3":TRIMS["trim3"],"fixed6":TRIMS["trim6"]}
FIXED_ANGLES={"flat":0,"level":0,"fixed3":-3,"fixed6":-6}
PAIRS=(("original","flat"),("flat","level"),("flat","shim"),("shim","level2"))


def confirm(job,orders=UNUSED):
    edge,bias,name,phase,field=job
    records=trial((name,40,phase,field),orders,bias=bias,edge=edge,angle=FIXED_ANGLES[name],mounts=CONFIRM)
    return [dict(edge=edge,**r) for r in records]


def run(job,orders=ORDERS):
    edge,bias,name,phase,field=job
    mounts=TRIMS if name in TRIMS else MOUNTS
    angle=(-1 if bias>0 else 1)*int(name[-1]) if name in TRIMS else ANGLES[name]
    records=trial((name,40,phase,field),orders,bias=bias,edge=edge,angle=angle,mounts=mounts)
    return [dict(edge=edge,**r) for r in records]


def group(data,orders=ORDERS,phases=PHASES,trim=False,confirmation=False):
    if trim and confirmation:
        raise ValueError("Separate trim and confirmation cohorts")
    mounts=CONFIRM if confirmation else (TRIMS if trim else MOUNTS)
    keys=set(product(EDGES,(6,-6) if trim else BIASES,mounts,phases,"CDEF",orders.split(",")))
    table={}
    for r in data:
        edge,bias,mount,phase=r["edge"],int(r["bias_deg"]),r["mount"],int(r["capture_phase_ms"])
        k=edge,bias,mount,phase,r["layout"],r["order"]
        if k not in keys:
            raise ValueError(f"Duplicated or unexpected route {k}")
        keys.remove(k)
        height,mode,tau=mounts[mount]
        angle=(-1 if bias>0 else 1)*int(mount[-1]) if trim else (FIXED_ANGLES if confirmation else ANGLES)[mount]
        fixed=dict(pitch_deg=angle,level_ms="" if tau is None else tau,wave_deg=5,wave_hz=2,
                   transport_ms=3,emitter_mm=15,dwell_ms=35,rise_mm=height,mode=mode,radius_mm=40,
                   mount_deg=0,configured_deg=0,frame_ms=4,jitter_ms=1)
        if (any(str(r[x])!=str(v) for x,v in fixed.items()) or r["layout"] not in r["layouts"]
            or (r["layouts"],int(r["scan_step_ns"])) not in FIELDS
            or r["outcome"] not in ("complete","position_limit","field_hold","timeout","clearance_breach","wheel_fault")
            or completed(r)!=(int(r["triggers"])==5) or not 0<=int(r["triggers"])<=5
            or not 0<=int(r["near_reverse_ticks"])<=int(r["near_wrong_ticks"])<=int(r["near_drive_ticks"])
            or not 0<=int(r["max_missed_frames"])<=int(r["windows"])
            or min(int(r["shell_no_detection"]),int(r["shell_bad_bearing"]))<0
            or not int(r["shell_no_detection"])+int(r["shell_bad_bearing"])<=int(r["shell_windows"])<=int(r["windows"])
            or not 0<int(r["time_ms"])<=145000):
            raise ValueError(f"Invalid route {k}")
        table.setdefault(k[:3],{})[k[3:]]=r
    if keys:
        raise ValueError(f"Missing {len(keys)} routes")
    return table


def report(table):
    for edge,bias in product(EDGES,BIASES):
        print(edge,bias)
        for mode in MOUNTS:
            print(mode,summary(table[edge,bias,mode].values()))
        for a,b in PAIRS:
            fixed,other=table[edge,bias,a],table[edge,bias,b]
            diff=[int(other[k]["time_ms"])-int(r["time_ms"]) for k,r in fixed.items()
                  if completed(r) and completed(other[k])]
            print(a,"->",b,paired(fixed,other),median(diff) if diff else None)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--generate",action="store_true")
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--confirm",action="store_true",help="105 other orders, phase 2, constant mounting offsets for every bias")
    mode.add_argument("--trim",action="store_true",help="Separate fixed 3 and 6 degree controls opposed to persistent bias")
    p.add_argument("--workers",type=int,default=2,choices=(1,2,3,4))
    args=p.parse_args()
    kwargs={"orders":UNUSED,"phases":(2,),"confirmation":True} if args.confirm else {"trim":args.trim}
    if args.generate:
        if args.path.exists():
            p.error("Use a fresh output file")
        jobs=list(product(EDGES,(6,-6) if args.trim else BIASES,TRIMS if args.trim else MOUNTS,PHASES,FIELDS))
        if args.confirm:
            jobs=list(product(EDGES,BIASES,CONFIRM,(2,),FIELDS))
        batches=[]
        with ThreadPoolExecutor(args.workers) as pool:
            for j,batch in zip(jobs,pool.map(confirm if args.confirm else run,jobs)):
                print(j,len(batch),sum(map(completed,batch)),flush=True)
                batches.append(batch)
        group((r for b in batches for r in b),**kwargs)
        save(args.path,batches)
    table=group(rows(args.path),**kwargs)
    if args.trim or args.confirm:
        for k,records in table.items():
            print(k,summary(records.values()))
    else:
        report(table)
