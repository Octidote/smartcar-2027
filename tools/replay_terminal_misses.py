"""Extract critical samples for target misses without using ground truth for control."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import subprocess

from compare_terminal_steering import ROOT, Trial, command, save
from report_terminal_steering import records, completed

STEPS=(250,150,100,75,55,50)
SIZES={"C":(5,5),"D":(7,7),"E":(5,7),"F":(7,5)}


def trace(row):
    trial=Trial(radius_mm=int(row["radius_mm"]),layouts=row["layouts"],scan_step_ns=int(row["scan_step_ns"]))
    cmd=command(trial,row["order"],row["profile"],int(row["capture_phase_ms"]))
    raw=subprocess.run(cmd+["--sweep-approach-trace"],text=True,capture_output=True,cwd=ROOT,check=True)
    match,=[r for r in csv.DictReader(raw.stdout.splitlines()) if r["layout"]==row["layout"]]
    if any(match[k]!=row[k] for k in match):
        raise ValueError("Run did not match archive")
    samples=[x for x in csv.DictReader(raw.stderr.splitlines()) if
             (float(x["width_m"]),float(x["length_m"]))==SIZES[row["layout"]] and x["active_index"]==row["triggers"]]
    closest=min(samples,key=lambda x:float(x["distance_m"]))
    if abs(float(closest["distance_m"])-float(row["closest_target_distance_m"]))>.0000051:
        raise ValueError("Closest point mismatch")
    def label(mark,r):
        return dict(profile=row["profile"],layout=row["layout"],order=row["order"],
                    phase=row["capture_phase_ms"],lamp=row["order"][int(row["triggers"])],mark=mark,**r)
    data=[]
    for d in STEPS:
        first=next((x for x in samples if float(x["distance_m"])<=d/1000),None)
        if first:
            data.append(label(f"first_{d}mm",first))
    data.append(label("closest",closest))
    last=next((x for x in reversed(samples) if x["drive"]=="1"),None)
    if last:
        data.append(label("last_drive",last))
    data.append(label("end",samples[-1]))
    return data


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--all-arc10",action="store_true",help="Trace all four capture phases of the 0.10 comparison")
    args=parser.parse_args()
    cases=[r for kind in ("base","confirm") for r in records(kind) if not completed(r)]
    if args.all_arc10:
        cases=[r for kind in ("confirm","phase","unseen") for r in records(kind)
               if r["profile"]=="arc-10" and not completed(r)]
    if args.output.exists():
        parser.error("Use a new output path")
    with ThreadPoolExecutor(3) as pool:
        save(args.output,list(pool.map(trace,cases)))
