"""Read the fixed, routed PCB2 steering experiments and compare paired runs."""
from collections import Counter
import csv
from statistics import median
from compare_terminal_steering import ROOT, FULL, SCREEN, plan, summary
from report_edge_level import paired, completed


def key(r):
    return (r["layout"],r["order"],int(r["capture_phase_ms"]),int(r["radius_mm"]))


def records(kind):
    if kind=="base":
        with (ROOT/"test/head-edge-level.csv").open(encoding="ascii") as f:
            result=[dict(profile="base",**r) for r in csv.DictReader(f) if r["rise_mm"]=="0"]
        if len(result)!=960:
            raise ValueError("Bad reference count")
        return result
    with (ROOT/"test"/f"steering-{kind}.csv").open(encoding="ascii") as f:
        result=list(csv.DictReader(f))
    wanted={(p,l,t,r,a,o,i) for p,l,t,r,orders,i in plan(kind) for a in l for o in orders.split(",")}
    for row in result:
        token=(row["profile"],row["layouts"],int(row["scan_step_ns"]),int(row["radius_mm"]),
               row["layout"],row["order"],int(row["capture_phase_ms"]))
        if token not in wanted:
            raise ValueError(f"Duplicate or unexpected course {token}")
        wanted.remove(token)
        if (row["edge"],row["mode"],row["rise_mm"],row["dwell_ms"],row["jitter_ms"],row["frame_ms"],
            row["shadow_retained"])!=("wide-cut","fixed","0","35","1","4","0"):
            raise ValueError("Scenario mismatch")
        if completed(row)!=(row["triggers"]=="5"):
            raise ValueError("Unexpected trigger count")
    if wanted:
        raise ValueError(f"Missing {len(wanted)} courses")
    return result


def select(rows,profile,radius=40,phases=(0,),orders=FULL):
    selected=[r for r in rows if r["profile"]==profile and int(r["radius_mm"])==radius and
              int(r["capture_phase_ms"]) in phases and r["order"] in orders.split(",")]
    by_key={key(r):r for r in selected}
    if len(selected)!=len(by_key) or set(by_key)!={(l,o,i,radius) for l in "CDEF"
                                                     for i in phases for o in orders.split(",")}:
        raise ValueError("Missing or duplicate paired runs")
    return by_key


def describe(rows):
    s=summary(rows.values())
    s["clearance_m"]=min(float(r["min_clearance_m"]) for r in rows.values())
    s["finish_travel_m"]=max(float(r["finish_travel_m"]) for r in rows.values())
    s["failures"]=dict(Counter(r["outcome"] for r in rows.values() if not completed(r)))
    return s


def comparison(rows,radius=40,phases=(0,),orders=FULL):
    a,b=(select(rows,p,radius,phases,orders) for p in ("base","arc-10"))
    delta=paired(a,b)
    delta["time_ms"]=median(int(b[k]["time_ms"])-int(a[k]["time_ms"]) for k in a if completed(a[k]) and completed(b[k]))
    return describe(a),describe(b),delta


if __name__=="__main__":
    rows=sum((records(n) for n in ("base","confirm","phase","unseen")),[])
    for radius,phases in ((50,(0,)),(40,(0,)),(40,(1,2,3)),(40,(0,1,2,3))):
        print(radius,phases,*comparison(rows,radius,phases),sep="\n")
    other=",".join(o for o in FULL.split(",") if o not in SCREEN.split(","))
    print("Outside screening orders",*comparison(rows,40,(1,2,3),other),sep="\n")
    for phase in range(4):
        print("Phase",phase,*[d["completed"] for d in comparison(rows,40,(phase,))[:2]])
    for p in ("base","arc-10"):
        cases=select(rows,p,40,(0,1,2,3))
        print(p,"orders with at least one failure",sorted({k[:2] for k,r in cases.items() if not completed(r)}))
