"""Pair every pitch experiment by field, order and radius. No hardware I/O."""
import argparse
import csv
from pathlib import Path
from statistics import median
from compare_edge_courses import FULL, ROOT, plan


def read(path, kind):
    groups = {}
    with path.open(encoding="ascii", newline="") as f:
        rows = list(csv.DictReader(f))
    expected = set()
    for edge,retained,layouts,step,radius,*mount in plan(kind):
        rise,mode = mount or (0,"fixed")
        key = (edge,radius,rise,mode)
        for layout in layouts:
            for order in FULL.split(","):
                expected.add((key,layouts,step,layout,order))
    for row in rows:
        key = row["edge"],int(row["radius_mm"]),int(row["rise_mm"]),row["mode"]
        route = row["layout"],row["order"]
        token = key,row["layouts"],int(row["scan_step_ns"]),*route
        if token not in expected:
            raise ValueError(f"Unexpected or duplicate case {token}")
        expected.remove(token)
        if any(float(row[k]) for k in ("shadow_retained","mount_deg","configured_deg","bias_deg")) or (
                row["emitter_mm"],row["dwell_ms"],row["frame_ms"])!=("15","35","4"):
            raise ValueError(f"Settings changed for {token}")
        if (row["outcome"]=="complete")!=(row["triggers"]=="5"):
            raise ValueError(f"Invalid completion for {token}")
        groups.setdefault(key,{})[route]=row
    if expected:
        raise ValueError(f"Missing {len(expected)} cases")
    return groups


def completed(row):
    return row["outcome"]=="complete"


def gap(row):
    return int(row["max_missed_frames"])*int(row["frame_ms"])


def summary(rows):
    def total(name):
        return sum(int(r[name]) for r in rows)
    return dict(completed=sum(map(completed,rows)),runs=len(rows),
                lost_ms=median(map(gap,rows)),wrong=total("near_wrong_ticks"),
                driven=total("near_drive_ticks"),reverse=total("near_reverse_ticks"),
                transitions=total("transition_bad_bearings"),faults=total("wheel_fault"),
                finish_ms=median(int(r["time_ms"]) for r in rows if completed(r)))


def paired(fixed,level):
    if fixed.keys()!=level.keys():
        raise ValueError("Unpaired lamp orders")
    both=[k for k in fixed if completed(fixed[k]) and completed(level[k])]
    delta=[gap(level[k])-gap(fixed[k]) for k in both]
    return dict(gained=sum(completed(level[k]) and not completed(fixed[k]) for k in fixed),
                lost=sum(completed(fixed[k]) and not completed(level[k]) for k in fixed),
                both=len(both),shorter=sum(d<0 for d in delta),same=delta.count(0),
                longer=sum(d>0 for d in delta),median_delta_ms=median(delta))


def report(level,full):
    g={**read(level,"level"),**read(full,"full")}
    for edge in ("stock","wide-cut"):
        for radius in (50,40):
            base,fixed,active=[g[edge,radius,h,m] for h,m in ((0,"fixed"),(4,"fixed"),(4,"level"))]
            print(edge,radius)
            for rows in (base,fixed,active):
                print(summary(rows.values()))
            print("height matched",paired(fixed,active))
            print("original height vs level",paired(base,active))
            if edge=="wide-cut":
                model=g["wide",radius,0,"fixed"]
                print("model vs export",paired(model,base))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--level",type=Path,default=ROOT/"test/head-edge-level.csv")
    p.add_argument("--full",type=Path,default=ROOT/"test/head-edge-full.csv")
    args=p.parse_args()
    report(args.level,args.full)
