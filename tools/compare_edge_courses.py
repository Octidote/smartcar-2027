"""Compare fixed PCB2 apertures with identical course, noise and control settings."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from zipfile import ZipFile

from build_mechanical_model import PCB_THICKNESS
from compare_window_flare import contour, load_archive
from check_close_optics import geometry
from compare_head_alignment import Trial, FULL, HOLDOUT, validate, summarize, save, ROOT

SHAPES = {"stock": None, "mild": (36.95,.73), "medium": (36.95,.95),
          "wide": (36.85,1.5), "extra": (36.75,2.0)}


def write_geometry(directory, variant):
    if variant.endswith("-cut"):
        from check_window_exports import checked_outline
        name = variant[:-4]
        with ZipFile(ROOT/"hardware/PCB/光窗对照试样"/f"{name}-review.zip") as z:
            points,_ = checked_outline(z,contour(*SHAPES[name]))
    else:
        points = load_archive()[0] if variant == "stock" else contour(*SHAPES[variant])
    windows,edges = geometry(points)
    nearby = []
    for (x,y,z,u,v),_ in windows:
        nearby.append([i for i,(a,b,c,d) in enumerate(edges)
                       if min(a,c)<=x+12 and max(a,c)>=x-12 and min(b,d)<=y+12 and max(b,d)>=y-12])
    def array(items):
        return "{"+",".join(array(k) if isinstance(k,(tuple,list)) else str(k) for k in items)+"}"
    vertices = [*points,points[0]]
    radius2 = max(x*x+y*y for x,y in points)+1e-6
    lenses = [w[:3] for w,_ in windows]
    (directory/"optical_shape.h").write_text(
        f"#define PCB_DEPTH {PCB_THICKNESS}\n#define PCB_RADIUS_SQ {radius2}\n"
        f"enum {{ EDGE_COUNT = {len(points)} }};\n"
        f"static const double pcb_vertices[EDGE_COUNT+1][2] = {array(vertices)};\n"
        f"static const double pcb_lenses[8][3] = {array(lenses)};\n"
        f"static const unsigned edge_counts[8] = {array(list(map(len,nearby)))};\n"
        f"static const unsigned nearby_edges[8][{max(map(len,nearby))}] = {array(nearby)};\n", encoding="ascii")


def simulate(spec, orders=HOLDOUT):
    edge,retained,layout,step,radius,*mount = spec
    rise,mode = mount or (0,"fixed")
    trial = Trial(radius_mm=radius,layouts=layout,scan_step_ns=step,rise_mm=rise,mode=mode)
    cmd = trial.command(orders)+["--window-edge",edge,"--shadow-retained",str(retained)]
    data = subprocess.check_output(cmd,cwd=ROOT,text=True)
    rows = validate(trial,orders,list(csv.DictReader(data.splitlines())))
    return [dict(edge=edge,shadow_retained=retained,**r) for r in rows]


def finish(row):
    trial = Trial(scan_step_ns=int(row["scan_step_ns"]), layouts=row["layouts"],
                  radius_mm=int(row["radius_mm"]), rise_mm=int(row["rise_mm"]), mode=row["mode"])
    cmd = trial.command(row["order"])+["--window-edge",row["edge"],"--shadow-retained","0"]
    width = {"C":"5","D":"7","E":"5","F":"7"}[row["layout"]]
    def trace(flag):
        result = subprocess.run([*cmd,flag],capture_output=True,text=True,cwd=ROOT,check=True)
        return [r for r in csv.DictReader(result.stderr.splitlines()) if r["width_m"].split(".")[0] == width]
    errors = [r for r in trace("--sweep-bearing-errors") if r["transition"]=="1"]
    if len(errors)!=1 or errors[0]["lit"]!="0" or errors[0]["active_index"]!="5":
        raise ValueError("Inspect non-terminal transition error")
    records = trace("--finish-trace")
    if len(records)!=12 or any(r["completion_ms"]!=row["time_ms"] for r in records):
        raise ValueError("Finish trace incomplete")
    return [dict(edge=row["edge"],layout=row["layout"],order=row["order"],**r) for r in records]


def plan(kind):
    if kind == "level":
        return [(edge,0,layout,step,radius,h,mode)
                for layout,step in (("CD",560),("EF",700)) for radius in (50,40)
                for edge in ("wide-cut","stock")
                for h,mode in ((0,"fixed"),(4,"fixed"),(4,"level")) if h or edge!="stock"]
    if kind == "screen":
        return [(edge,retained,"CD",560,50) for retained in (0,.1,.5) for edge in SHAPES]
    return [(edge,0,layout,step,radius) for layout,step in (("CD",560),("EF",700))
            for radius in (50,40) for edge in ("stock","wide","extra")]


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=("screen","full","finish","level","level-finish"))
    p.add_argument("output",type=Path)
    args = p.parse_args()
    if args.output.exists():
        p.error("Select a new output path")
    if args.kind in ("finish","level-finish"):
        source = "full" if args.kind=="finish" else "level"
        with (ROOT/f"test/head-edge-{source}.csv").open(encoding="ascii") as f:
            cases = [r for r in csv.DictReader(f) if int(r["transition_bad_bearings"])]
        with ThreadPoolExecutor(max_workers=3) as pool:
            groups = list(pool.map(finish,cases))
            if source=="level":
                for group,case in zip(groups,cases):
                    for record in group:
                        record.update({key:case[key] for key in ("mode","rise_mm","radius_mm")})
            save(args.output,groups)
        sys.exit(0)
    orders = FULL if args.kind in ("full","level") else HOLDOUT
    specs = plan(args.kind)
    with ThreadPoolExecutor(max_workers=3) as pool:
        groups = []
        for config,rows in zip(specs,pool.map(lambda item: simulate(item,orders),specs)):
            print(config,summarize(rows),flush=True)
            groups.append(rows)
    save(args.output,groups)
