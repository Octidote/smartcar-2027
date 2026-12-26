"""Measure post-extinction drive against the age of the actual UART frame used at each tick."""
import argparse
import csv
from collections import defaultdict,Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess

from compare_fixed_pitch import ROOT,FULL,FIELDS,parameters,validate,save,plan
from report_fixed_pitch import cases,key,compare,describe

MODES=((2,"jitter"),(2,"fixed"),(1,"fixed"),(3,"jitter"))


def jobs(kind):
    if kind=="full":
        orders,radius,phases=FULL,50,[0]
    elif kind=="phase":
        orders,radius,phases=plan("stress")[0][5],40,range(4)
    else:
        raise ValueError(kind)
    return [(delay,mode,(-2,2,layouts,step,radius,orders,phase))
            for phase in phases for delay,mode in MODES for layouts,step in FIELDS]


def extract(row,events,delay,mode):
    done=row["outcome"]=="complete"
    if [int(e["after_ms"]) for e in events] != (list(range(5,61,5)) if done else []):
        raise ValueError("Incomplete or unexpected stop trace")
    result=dict(transport_ms=delay,transport_mode=mode,**row)
    fields=("end_rel_ms","rx_rel_ms","transition","detected","quality","lock","gate","travel_m")
    result.update({"first_"+k:"" for k in fields},last_gate_ms="",gate_ticks="",resumed="")
    previous=None
    for e in events:
        t=int(row["time_ms"])
        after,end,rx=map(int,(e["after_ms"],e["end_ms"],e["rx_ms"]))
        jitter=int(mode=="jitter")
        if (int(e["completion_ms"])!=t or e["drive"]!=e["gate"] or e["gate"] not in ("0","1")
            or not delay-jitter<=rx-end<=delay+jitter or not rx<=t+after
            or (e["layout"],e["order"])!=(row["layout"],row["order"])
            or (previous is not None and previous>rx)
            or (end>t and int(e["transition"])!=int(end<t+4))):
            raise ValueError(f"Invalid delivery or completion {e}")
        if e["gate"]=="1" and (e["detected"]!="1" or e["lock"]!="3"):
            raise ValueError("Unexpected drive without lock")
        previous=rx
        if after==5:
            result.update({"first_"+k:v for k,v in zip(fields,[end-t,rx-t,*[e[k] for k in fields[2:]]])})
    if done:
        ticks=[int(e["after_ms"]) for e in events if e["gate"]=="1"]
        result.update(last_gate_ms=max(ticks,default=0),gate_ticks=len(ticks),
                      resumed=int(ticks!=list(range(5,max(ticks,default=0)+1,5))))
    return result


def run(job, *, sweep_clock=False, weak_guard=None):
    delay,mode,spec=job
    trial,cmd=parameters(spec)
    cmd[cmd.index("--sweep-uart")+1]=mode
    cmd+=["--sweep-uart-ms",str(delay),"--finish-batch"]
    if sweep_clock:
        cmd.append("--sweep-clock")
    if weak_guard is not None:
        cmd+=["--weak-guard",str(weak_guard)]
    p=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True)
    if p.returncode:
        raise ValueError(p.stderr[-1800:])
    rows=validate(trial,spec[5],list(csv.DictReader(p.stdout.splitlines())))
    traces=defaultdict(list)
    for e in csv.DictReader(p.stderr.splitlines()):
        traces[e["layout"],e["order"]].append(e)
    results=[extract(dict(pitch_deg=-2,profile="arc-10",edge="wide-cut",shadow_retained=0,**r),
                     traces.pop((r["layout"],r["order"]),[]),delay,mode) for r in rows]
    if traces:
        raise ValueError("Unmatched event")
    return results


def stats(rows):
    d=describe(rows)
    done=[r for r in rows.values() if r["outcome"]=="complete"]
    driven=[r for r in done if int(r["first_gate"])]
    return dict(d,at5=len(driven),old=sum(int(r["first_end_rel_ms"])<=0 for r in driven),
                mixed=sum(int(r["first_transition"]) for r in driven),
                last=dict(Counter(int(r["last_gate_ms"]) for r in done)),
                resumed=sum(int(r["resumed"]) for r in done))


def read(kind):
    src=ROOT/"test"/f"finish-link-{kind}.csv"
    expected={(d,m,l,o,h,r):step for d,m,(_,_,ls,step,r,orders,h) in jobs(kind)
              for l in ls for o in orders.split(",")}
    ref=next(iter(cases("normal" if kind=="full" else "full").values()))[-2]
    grouped=defaultdict(dict)
    with src.open(encoding="ascii") as f:
        for r in csv.DictReader(f):
            variant=int(r["transport_ms"]),r["transport_mode"]
            k=key(r)
            if (int(r["scan_step_ns"])!=expected.pop((*variant,*k),None)
                or int(r["jitter_ms"])!=int(variant[1]=="jitter") or r["rise_mm"]!="2"
                or r["pitch_deg"]!="-2" or r["edge"]!="wide-cut" or r["profile"]!="arc-10"
                or (r["outcome"]=="complete")!=(r["triggers"]=="5")):
                raise ValueError(f"Unknown or duplicate route {k}")
            if r["outcome"]=="complete":
                end,rx,mixed,gate,last,ticks,resumed=(int(r[x]) for x in
                    ("first_end_rel_ms","first_rx_rel_ms","first_transition","first_gate","last_gate_ms","gate_ticks","resumed"))
                jitter=int(r["jitter_ms"])
                if (rx>5 or rx<0 or not variant[0]-jitter<=rx-end<=variant[0]+jitter
                    or mixed!=int(0<end<4) or gate not in (0,1) or last not in range(0,61,5) or
                    not 0<=ticks<=last//5 or resumed!=int(ticks!=last//5)
                    or (not resumed and gate!=int(last>0))
                    or (gate and (r["first_lock"]!="3" or r["first_detected"]!="1"))):
                    raise ValueError(f"Inconsistent optical or drive timing {k}")
            if variant==MODES[0] and any(r[field]!=v for field,v in ref[k].items()):
                raise ValueError(f"Reference changed {k}")
            grouped[variant][k]=r
    if expected:
        raise ValueError(f"Missing {len(expected)} cases")
    return grouped


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind",choices=("full","phase","report"))
    parser.add_argument("output",type=Path,nargs="?")
    args=parser.parse_args()
    if args.kind=="report":
        for kind in ("full","phase"):
            groups=read(kind)
            for variant,group in groups.items():
                print(kind,variant,stats(group),compare(groups[MODES[0]],group))
    else:
        if not args.output or args.output.exists():
            parser.error("Use a fresh path")
        with ThreadPoolExecutor(3) as pool:
            batches=[]
            for spec,rows in zip(jobs(args.kind),pool.map(run,jobs(args.kind))):
                print(spec[:2],spec[2][2],spec[2][-1],stats({key(r):r for r in rows})["last"],flush=True)
                batches.append(rows)
        save(args.output,batches)
