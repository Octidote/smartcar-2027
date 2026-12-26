"""Assemble the no-network PCB2 comparison from validated paired experiment rows."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
from itertools import product

import compare_bench160_level as bench
import compare_sweep_bias as bias
import compare_sweep_level as levels
from compare_sweep_level import ROOT, rows, completed, paired

TEMPLATE=ROOT/"tools/sweep_report.html.in"
OUTPUT=ROOT/"firmware/追灯方案对照.html"


def comparison(ref,active):
    if not ref or ref.keys()!=active.keys():
        raise ValueError("Need identical layout, phase, and order sets")
    good=[k for k in ref if completed(ref[k]) and completed(active[k])]
    def stats(records):
        s=bench.describe(records)
        return {k:s[k] for k in ("runs","completed","lost_ms","wrong","driven","finish_ms")}
    changes=paired(ref,active) if good else dict(
        gained=sum(map(completed,active.values())),lost=sum(map(completed,ref.values())),
        both=0,shorter=0,same=0,longer=0,median_delta_ms=None)
    if (changes["shorter"]+changes["same"]+changes["longer"]!=len(good) or
        changes["gained"]-changes["lost"]!=sum(map(completed,active.values()))-sum(map(completed,ref.values()))):
        raise ValueError("Paired counts disagree")
    changes["time_ms"]=(median(int(active[k]["time_ms"])-int(ref[k]["time_ms"]) for k in good)
                        if good else None)
    # Show a few concrete counterexamples without bundling the entire traces.
    examples=[]
    for k in sorted(ref):
        a,b=ref[k],active[k]
        if completed(a)!=completed(b):
            examples.append([a["layout"],a["order"],int(a["capture_phase_ms"]),int(a["triggers"]),int(b["triggers"])])
    changes["examples"]=[ex for sign in [1,-1] for ex in
                         [e for e in examples if (e[4]-e[3])*sign>0][:3]]
    return dict(fixed=stats(ref),active=stats(active),pairs=changes)


def report():
    sources={}
    def load(suffix):
        path=ROOT/"test"/f"sweep-level-{suffix}.csv"
        sources[suffix]=sha256(path.read_bytes().replace(b"\r\n",b"\n")).hexdigest()
        return rows(path)
    regular=levels.group(load("all"))
    c=bias.group(load("confirm"),bias.UNUSED,(2,),confirmation=True)
    b=bench.group(load("160"))
    scenarios={}
    for radius,name in product((40,50),("servo60","ideal")):
        scenarios[f"all/{radius}/{name}"]=comparison(regular[radius,"spaced"],regular[radius,name])
    for edge,tilt in product(bias.EDGES,bias.BIASES):
        for option in ("flat","fixed3","fixed6"):
            scenarios[f"confirm/{edge}/{tilt}/{option}"]=comparison(c[edge,tilt,option],c[edge,tilt,"level"])
        for retention in bench.LEVELS:
            key=(edge,tilt,retention)
            scenarios[f"bench/{edge}/{tilt}/{retention}"]=comparison(b[(*key,"flat")],b[(*key,"level")])
    if len(scenarios)!=34:
        raise ValueError("Unexpected scenario count")
    return dict(sources=sources,scenarios=scenarios)


def render():
    template=TEMPLATE.read_text(encoding="utf8")
    if template.count("{{SCORES}}")!=1:
        raise ValueError("Expected one data block")
    payload=json.dumps(report(),ensure_ascii=True,separators=(",",":"),allow_nan=False)
    return template.replace("{{SCORES}}",payload.replace("<","\\u003c"))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,default=OUTPUT)
    p.add_argument("--verify",action="store_true",help="Recompute the report and compare all bytes as UTF-8 text")
    args=p.parse_args()
    content=render()
    if args.verify:
        if content!=args.output.read_text(encoding="utf8"):
            p.error("Simulation results or report changed")
        print("34 paired comparisons verified")
    else:
        with args.output.open("x",encoding="utf8",newline="\n") as f:
            f.write(content)
        print(args.output)
