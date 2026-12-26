"""Compare bench-only trigger schedules through the unmodified mission state machine."""
import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import csv

from compare_phase_mix import group, simulate
from compare_scan_phase import ROOT, FULL, FIELDS, parameters, rows, save, validate
from report_edge_level import summary, paired
from compare_head_coherent import noise

CLOCKS = ("uniform", "stagger", "sweep")
TRACKS = ("cold", "warm", "cold_gap", "warm_gap")
MODES = ("original", "nominal", "calibrated")
METRICS = ("trials", "any_enabled", "any_correct", "any_wrong", "any_wrong_forward", "ticks",
           "enabled", "bad_ticks", "bad_forward", "bad_turn", "worst_run")


def expected(holdout,modes=MODES):
    offsets = (-425,-125,83,275,475) if holdout else (-200,0,200)
    levels = (3,12) if holdout else (2,7)
    cases = ((0,5,0),(0,30,0),(3,12,-45),(3,30,60),(5,15,120),(12,6,-30),
             (5,5,-90),(8,20,20)) if holdout else ((0,3,0),(0,16,0),(7,3,90),(7,7,45),
                                                    (7,7,90),(7,16,90),(7,7,180),(7,7,0))
    scenarios = [(0,level,0,0,0) for level in levels]
    scenarios.extend((offset,lamp,hz,image,gap) for offset in offsets for hz in (110000,190000)
                     for lamp,image,gap in cases)
    return {(board,step,*test,mode,t) for board in range(8) for step in (560,700)
            for test in scenarios for mode in modes for t in TRACKS}


def analyze(data, holdout=False, modes=MODES):
    unseen = expected(holdout,modes)
    raw = {}
    groups = defaultdict(lambda:dict.fromkeys(METRICS,0))
    for row in data:
        key = tuple(int(row[k]) for k in ("board","step_ns","offset_hz","lamp","image_hz","image",
                                          "separation_deg"))+(row["mode"],row["track"])
        if key not in unseen:
            raise ValueError(f"Duplicate or unexpected trial {key}")
        unseen.remove(key)
        counts = tuple(int(row[k]) for k in ("windows","seen","aligned","wrong","triple_wrong","longest_wrong"))
        windows,seen,right,wrong,triple,run = counts
        if (raw.setdefault(key[:-1],counts)!=counts or windows!=96 or seen!=right+wrong
                or not 0<=right<=seen<=96 or not 0<=run<=min(6,wrong)
                or not 0<=triple<=wrong//3 or (run>=3)!=(triple>0)):
            raise ValueError(f"Observation mismatch {key}")
        metrics = {k:int(row[k]) for k in METRICS}
        n,on,ok,bad,forward,ticks,active,err,move,turn,worst = metrics.values()
        if (n!=80 or ticks!=400 or not 0<=forward<=bad<=on<=n or not 0<=ok<=on<=ok+bad
                or not 0<=move<=err<=active<=ticks or not 0<=turn<=err or not 0<=worst<=min(5,err)
                or not bad<=err<=bad*5 or not forward<=move<=forward*5 or not ok<=active-err<=ok*5
                or bool(worst)!=bool(err) or (group(row)=="alias" and (right or ok))):
            raise ValueError(f"Invalid mission statistics {key}")
        dest=groups[group(row),row["mode"],row["track"]]
        for k,v in metrics.items():
            dest[k]=max(dest[k],v) if k=="worst_run" else dest[k]+v
    if unseen:
        raise ValueError(f"Missing {len(unseen)} replay cases")
    return dict(groups)


def course(spec, orders=FULL):
    layouts, step = spec
    trial, cmd = parameters((-2, 2, layouts, step, 40, orders, 0))
    data = subprocess.check_output([*cmd,"--sweep-clock"], cwd=ROOT, text=True)
    return [dict(clock="sweep", pitch_deg=-2, profile="arc-10", edge="wide-cut", shadow_retained=0, **r)
            for r in validate(trial, orders, list(csv.DictReader(data.splitlines())))]


SETTINGS = ("pitch_deg", "profile", "edge", "shadow_retained", "mount_deg", "configured_deg",
            "bias_deg", "emitter_mm", "radius_mm", "dwell_ms", "rise_mm", "mode", "scan_step_ns",
            "layouts", "layout", "order", "frame_ms", "capture_phase_ms", "jitter_ms")


def same_test(ref, r):
    return (all(ref[k] == r[k] for k in SETTINGS)
            and 0 <= int(r["triggers"]) <= 5
            and (r["outcome"] == "complete") == (int(r["triggers"]) == 5))


def routes(path):
    base, test = {}, {}
    for i, (mapping, source) in enumerate(((base, ROOT/"test/fixed-pitch-full.csv"), (test,path))):
        for r in rows(source):
            key = r["layout"],r["order"]
            if not i and (r["pitch_deg"],r["capture_phase_ms"]) != ("-2","0"):
                continue
            if key in mapping or (i and r["clock"]!="sweep"):
                raise ValueError("Invalid route or duplicate")
            mapping[key] = r
    if base.keys()!=test.keys() or set(test)!={(l,o) for l in "CDEF" for o in FULL.split(",")}:
        raise ValueError("Missing route")
    for key, r in test.items():
        if not same_test(base[key], r):
            raise ValueError("Route settings changed")
    return summary(base.values()),summary(test.values()),paired(base,test)


def matrix():
    return [dict(sweep=label,**r) for label,kw in (("noise",{}),("images",dict(images=True)),
                                                    ("cutoff",dict(cutoff=True)))
            for r in noise(True,stagger=True,sweep=True,**kw)]


def finish_jobs():
    from compare_finish_link import jobs
    return [j for j in jobs("full") if j[:2]==(3,"jitter")]


def finish(path):
    from compare_finish_link import stats, key
    ref = {key(r):r for r in rows(ROOT/"test/finish-link-full.csv")
           if (r["transport_ms"],r["transport_mode"])==("3","jitter")}
    current = {}
    for r in rows(path):
        k = key(r)
        if (k in current or k not in ref or not same_test(ref[k], r)
                or (r["transport_ms"], r["transport_mode"]) != ("3", "jitter")):
            raise ValueError("Mismatched finish route")
        if r["outcome"]=="complete":
            if int(r["first_gate"]) and not (r["first_detected"]=="1" and r["first_lock"]=="3"):
                raise ValueError("Drive without lock")
            end, rx, mixed, gate, last, ticks, resumed = (int(r[x]) for x in (
                "first_end_rel_ms", "first_rx_rel_ms", "first_transition", "first_gate",
                "last_gate_ms", "gate_ticks", "resumed"))
            if (not 0 <= rx <= 5 or not 2 <= rx-end <= 4 or mixed != int(0 < end < 4)
                    or gate not in (0,1) or last not in range(0,61,5) or not 0 <= ticks <= last//5
                    or bool(ticks) != bool(last) or resumed != int(ticks != last//5)
                    or (not resumed and gate != int(last > 0)) or (gate and ticks < 1 + int(last > 5))):
                raise ValueError("Inconsistent stop trace")
        current[k]=r
    if current.keys()!=ref.keys() or len(ref)!=480:
        raise ValueError("Incomplete stop set")
    return stats(ref),stats(current)


def write_matrix(path):
    data = matrix()
    save(path, [[{"lit_scans":"",**r} for r in data]])


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=(*CLOCKS,"matrix","routes","finish"))
    p.add_argument("path",type=Path)
    p.add_argument("--holdout",action="store_true")
    p.add_argument("--generate",action="store_true")
    args=p.parse_args()
    if args.holdout and args.kind not in CLOCKS:
        p.error("Holdout applies only to the three mission replays")
    if args.generate:
        if args.path.exists():
            p.error("Choose a fresh path")
        if args.kind=="routes":
            with ThreadPoolExecutor(2) as pool:
                save(args.path,list(pool.map(course,FIELDS)))
        elif args.kind=="finish":
            from compare_finish_link import run
            with ThreadPoolExecutor(2) as pool:
                save(args.path,list(pool.map(lambda j: run(j,sweep_clock=True),finish_jobs())))
        elif args.kind=="matrix":
            write_matrix(args.path)
        else:
            records=simulate(replay=True,clock=args.kind,holdout=args.holdout)
            analyze(records,args.holdout)
            save(args.path,[records])
    if args.kind=="routes":
        print(routes(args.path))
    elif args.kind=="finish":
        print(finish(args.path))
    elif args.kind=="matrix":
        data=rows(args.path)
        for label in ("noise","images","cutoff"):
            print(label,sum(int(r["windows"]) for r in data if r["sweep"]==label))
    else:
        for key, totals in analyze(rows(args.path),args.holdout).items():
            print(*key,totals)
