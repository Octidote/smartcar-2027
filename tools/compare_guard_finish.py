"""Repeat all 480 routes per assumed trigger radius with each guard, including cutoff timing."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from math import isfinite

from compare_weak_guard import field, FULL, FIELDS, ROOT, save, rows
from compare_finish_link import stats
from report_fixed_pitch import compare


LIMITS=(None,12,18,24)


def validate(data,orders=FULL):
    keys=set(product((0,12,18,24),(40,50),"CDEF",orders.split(",")))
    table={}
    for r in data:
        g,radius=int(r["guard"]),int(r["radius_mm"])
        k=g,radius,r["layout"],r["order"]
        if k not in keys:
            raise ValueError(f"Duplicated or unexpected route {k}")
        keys.remove(k)
        expected=dict(pitch_deg=-2,profile="arc-10",edge="wide-cut",shadow_retained=0,mount_deg=0,
                      configured_deg=0,bias_deg=0,emitter_mm=15,dwell_ms=35,rise_mm=2,mode="fixed",frame_ms=4,
                      capture_phase_ms=0,jitter_ms=1,transport_mode="jitter",transport_ms=3)
        done=r["outcome"]=="complete"
        if (any(str(r[key])!=str(v) for key,v in expected.items()) or r["layout"] not in r["layouts"] or
            (r["layouts"],int(r["scan_step_ns"])) not in FIELDS or done!=(int(r["triggers"])==5) or
            not 0<=int(r["triggers"])<=5 or not 0<=int(r["near_reverse_ticks"])<=int(r["near_wrong_ticks"])<=int(r["near_drive_ticks"])):
            raise ValueError(f"Settings changed {k}")
        fields=("first_end_rel_ms","first_rx_rel_ms","first_transition","first_gate","last_gate_ms","gate_ticks","resumed")
        if done:
            end,rx,mixed,gate,last,ticks,resumed=(int(r[x]) for x in fields)
            detected,quality,locked=(int(r[x]) for x in ("first_detected","first_quality","first_lock"))
            travel=float(r["first_travel_m"])
            if (detected not in (0,1) or not 0<=quality<=100 or not 0<=locked<=3
                or not isfinite(travel) or travel<0 or (not detected and (locked or quality))
                or (locked and quality<55)
                or not 0<=rx<=5 or not 2<=rx-end<=4 or mixed!=int(0<end<4) or gate not in (0,1)
                or last not in range(0,61,5) or not 0<=ticks<=last//5 or bool(ticks)!=bool(last)
                or resumed!=int(ticks!=last//5) or (not resumed and gate!=int(last>0))
                or (gate and (int(r["first_lock"])!=3 or int(r["first_detected"])!=1))):
                raise ValueError(f"Invalid drive timing {k}")
        elif any(r[x]!="" for x in (*fields,"first_detected","first_quality","first_lock","first_travel_m")):
            raise ValueError(f"Unexpected trace for incomplete route {k}")
        table.setdefault((g,radius),{})[k[2:]]=r
    if keys:
        raise ValueError(f"Missing {len(keys)} routes")
    return table


def check_baseline(table):
    existing=rows(ROOT/"test/clock-sweep-finish.csv")
    if len(existing)!=480 or len({(r["layout"],r["order"]) for r in existing})!=480:
        raise ValueError("Incomplete reference")
    for r in existing:
        row=table[0,50][r["layout"],r["order"]]
        if any(str(row[k])!=v for k,v in r.items()):
            raise ValueError("Reference changed")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--generate",action="store_true")
    p.add_argument("--workers",type=int,default=2,choices=(1,2,3))
    args=p.parse_args()
    if args.generate:
        if args.path.exists():
            p.error("Choose a fresh path")
        jobs=list(product(LIMITS,(40,50),(0,),FIELDS))
        batches=[]
        with ThreadPoolExecutor(args.workers) as pool:
            for j,b in zip(jobs,pool.map(field,jobs)):
                print(j,len(b),flush=True)
                batches.append(b)
        check_baseline(validate(r for b in batches for r in b))
        save(args.path,batches)
    table=validate(rows(args.path))
    check_baseline(table)
    for radius in (40,50):
        for g in (0,12,18,24):
            print(g,radius,stats(table[g,radius]),compare(table[0,radius],table[g,radius]))
