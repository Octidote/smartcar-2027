"""Host-only comparison of weak-light direction jumps and real mission state transitions."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from compare_clock_mission import METRICS, TRACKS, analyze, rows, save, simulate
from compare_phase_mix import inputs
from compare_timer_drift import PPM,verify
from compare_finish_link import run
from compare_fixed_pitch import FULL,FIELDS,ROOT

GUARDS=("guard12","guard18","guard24")


def measure(ppm,records,error):
    data=simulate(clock="sweep",holdout=True,replay=True,timer_ppm=ppm,
                  records=records,fit_ppm=ppm+error,weak_guard=True)
    scores=analyze(data,True,GUARDS)
    return [dict(guard=g,ppm=ppm,estimate_ppm=ppm+error,scene=s,track=t,**scores[s,g,t])
            for g in GUARDS for s in ("lamp","mixed","alias") for t in TRACKS]


def evaluate(data,error):
    if any(r["guard"] not in GUARDS for r in data):
        raise ValueError("Unexpected guard")
    return {g:verify([r for r in data if r["guard"]==g],error) for g in GUARDS}


def field(spec,orders=FULL):
    limit,radius,phase,(layouts,step)=spec
    rows=run((3,"jitter",(-2,2,layouts,step,radius,orders,phase)),sweep_clock=True,weak_guard=limit)
    return [dict(guard=limit or 0,**r) for r in rows]


def stats(table,label):
    for scene in ("mixed","alias","lamp"):
        for track in TRACKS:
            cases=[table[p,scene,track] for p in PPM]
            print(label,scene,track,*(sum(r[k] for r in cases) for k in
                ("trials","any_correct","any_wrong","any_wrong_forward","bad_ticks")),
                max(r["worst_run"] for r in cases))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file",type=Path)
    parser.add_argument("--fit-error",required=True,type=int,choices=(-100,100))
    parser.add_argument("--generate",action="store_true")
    parser.add_argument("--workers",type=int,default=2,choices=(1,2,3))
    args=parser.parse_args()
    if args.generate:
        if args.file.exists():
            parser.error("Use a fresh path")
        frozen="\n".join(inputs(range(8)))+"\n"
        batches=[]
        with ThreadPoolExecutor(args.workers) as pool:
            for ppm,b in zip(PPM,pool.map(lambda p:measure(p,frozen,args.fit_error),PPM)):
                print(ppm,[(r["guard"],r["any_correct"],r["any_wrong"]) for r in b
                           if r["scene"]=="mixed" and r["track"]=="cold"],flush=True)
                batches.append(b)
        evaluate([r for b in batches for r in b],args.fit_error)
        save(args.file,batches)
    label="minus100" if args.fit_error<0 else "plus100"
    table=evaluate(rows(args.file),args.fit_error)
    print("method scene track trials any_correct any_wrong any_wrong_forward bad_ticks worst_run")
    stats(verify(rows(ROOT/f"test/sweep-clock-{label}.csv"),args.fit_error),"raw")
    for guard in GUARDS:
        stats(table[guard],guard)
