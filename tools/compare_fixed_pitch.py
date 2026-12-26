"""Matched fixed-pitch trials. All mounting geometry in mm, no new sensor channel."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import subprocess
from compare_terminal_steering import Trial, command, ROOT, FULL, save, validate
from report_terminal_steering import records, summary, completed
from compare_head_alignment import HOLDOUT

FIELDS=(("CD",560),("EF",700))
ANGLE_SET=(0,-1,-2,-3)


def misses():
    return [r for kind in ("confirm","phase","unseen") for r in records(kind)
            if r["profile"]=="arc-10" and not completed(r)]


def screen_orders():
    return ",".join(sorted({r["order"] for r in misses()}))


def plan(kind):
    if kind=="level":
        return [(0,4,l,t,r,FULL,0,mode) for r in (40,50) for l,t in FIELDS for mode in ("fixed","level")]
    if kind=="stress":
        # Avoid reusing any order from the 12 misses in the pitch screen.
        orders=",".join(o for o in HOLDOUT.split(",") if o not in screen_orders().split(","))
        return [(angle,2,l,t,40,orders,1,b,w,hz,ret)
                for b,w,hz,ret in ((0,0,2,.025),(3,5,2,.025),(-3,5,2,.025),(0,5,2,.1),(0,5,3,.025))
                for l,t in FIELDS for angle in (0,-2)]
    if kind=="full":
        return [(angle,2,l,t,40,FULL,i) for i in range(4) for l,t in FIELDS for angle in (-2,0)]
    if kind=="normal":
        return [(angle,2,l,t,50,FULL,0) for l,t in FIELDS for angle in (-2,0)]
    if kind=="screen":
        return [(angle,2,"CD",560,40,screen_orders(),i) for i in range(4) for angle in ANGLE_SET]
    raise ValueError(kind)


def parameters(spec):
    angle,rise,layout,step,radius,orders,phase,*extra=spec
    trial=Trial(radius_mm=radius,layouts=layout,scan_step_ns=step,rise_mm=rise,mode=extra[0] if len(extra)==1 else "fixed")
    cmd=command(trial,orders,"arc-10",phase)
    if len(extra)==4:
        b,w,hz,ret=extra
        cmd[cmd.index("--sweep-head-pitch-deg")+1]=str(b)
        idx=cmd.index("--sweep-pitch-wave")+1
        cmd[idx:idx+2]=[str(w),str(hz)]
        cmd[cmd.index("--sweep-shell-retention")+1]=str(ret)
    if angle:
        cmd+=["--sweep-wedge-deg",str(angle)]
    return trial,cmd


def run(spec):
    trial,cmd=parameters(spec)
    text=subprocess.check_output(cmd,cwd=ROOT,text=True)
    rows=validate(trial,spec[5],list(csv.DictReader(text.splitlines())))
    if len(spec)==11:
        b,w,hz,ret=spec[7:]
        for row in rows:
            row.update(bias_deg=b,wave_deg=w,wave_hz=hz,shell_retention=ret)
    return [dict(pitch_deg=spec[0],profile="arc-10",edge="wide-cut",shadow_retained=0,**r) for r in rows]


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=("screen","full","normal","stress","level"))
    p.add_argument("output",type=Path)
    args=p.parse_args()
    if args.output.exists():
        p.error("Choose a fresh file")
    specs=plan(args.kind)
    with ThreadPoolExecutor(3) as pool:
        batches=[]
        for spec,rows in zip(specs,pool.map(run,specs)):
            print(spec[:5],spec[6:],summary(rows),flush=True)
            batches.append(rows)
    save(args.output,batches)
