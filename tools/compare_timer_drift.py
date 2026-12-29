"""Sensitivity to actual trigger frequency. ADC spacing and nominal packet timestamps stay fixed."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from compare_clock_mission import METRICS, TRACKS, analyze, rows, save, simulate
from compare_phase_mix import inputs

PPM = (0,-250,250,-500,500,-1000,1000,-2000,2000,-4000,4000,-6000,6000,
       -10000,10000,-20000,20000,-30000,30000)


def measure(ppm,records,fit_error=None):
    estimated=None if fit_error is None else ppm+fit_error
    data=simulate(clock="sweep",holdout=True,replay=True,timer_ppm=ppm,records=records,fit_ppm=estimated)
    scores=analyze(data,True)
    extra={} if estimated is None else dict(estimate_ppm=estimated)
    return [dict(ppm=ppm,**extra,scene=s,track=t,**scores[s,"original",t])
            for s in ("lamp","mixed","alias") for t in TRACKS]


def verify(data,fit_error=None,*,clocks=PPM):
    keys={(p,s,t) for p in clocks for s in ("lamp","mixed","alias") for t in TRACKS}
    table={}
    for r in data:
        p,s,t=int(r["ppm"]),r["scene"],r["track"]
        key=(p,s,t)
        if ((fit_error is None and 'estimate_ppm' in r) or
                (fit_error is not None and r.get("estimate_ppm") not in (p+fit_error,str(p+fit_error)))):
            raise ValueError("Wrong fit condition")
        if key not in keys:
            raise ValueError(f"Duplicate or unexpected case {key}")
        keys.remove(key)
        metrics={k:int(r[k]) for k in METRICS}
        n,on,ok,bad,fwd,ticks,active,err,move,turn,worst=metrics.values()
        if (n!={"lamp":2560,"mixed":76800,"alias":25600}[s] or ticks!=5*n or
            not 0<=fwd<=bad<=on<=n or not 0<=ok<=on<=ok+bad or
            not 0<=move<=err<=active<=ticks or not 0<=turn<=err or not 0<=worst<=5 or
            not bad<=err<=5*bad or not fwd<=move<=5*fwd or not ok<=active-err<=5*ok or
            bool(worst)!=bool(err) or (s=="alias" and ok)):
            raise ValueError(f"Invalid statistics {key}")
        table[key]=metrics
    if keys:
        raise ValueError(f"Missing {len(keys)} cases")
    return table


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("--generate",action="store_true")
    p.add_argument("--fit-error",type=int,choices=(-100,0,100),
                   help="Offline detector only. Give the decoder an estimate with this error in ppm.")
    p.add_argument("--workers",type=int,choices=(1,2,3),default=1)
    args=p.parse_args()
    if args.generate:
        if args.output.exists():
            p.error("Use a fresh output path")
        frozen="\n".join(inputs(range(8)))+"\n"
        batches=[]
        with ThreadPoolExecutor(args.workers) as pool:
            for ppm,block in zip(PPM,pool.map(lambda ppm:measure(ppm,frozen,args.fit_error),PPM)):
                print(ppm,block[4],flush=True)
                batches.append(block)
        verify((r for b in batches for r in b),args.fit_error)
        save(args.output,batches)
    table=verify(rows(args.output),args.fit_error)
    print("ppm lamp_ok mixed_ok mixed_wrong mixed_wrong_forward alias_wrong")
    for ppm in sorted(PPM):
        row=table[ppm,"mixed","cold"]
        print(ppm,table[ppm,"lamp","cold"]["any_correct"],row["any_correct"],row["any_wrong"],
              row["any_wrong_forward"],table[ppm,"alias","cold"]["any_wrong"])
