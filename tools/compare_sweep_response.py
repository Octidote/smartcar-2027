"""Evaluate clock-specific 40 kHz amplitude recovery, host-only. No firmware change."""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import csv
from math import degrees, isfinite, remainder
from pathlib import Path
import struct
import subprocess
import tempfile

from compare_clock_mission import analyze, METRICS, TRACKS
from compare_phase_mix import inputs, ROOT, rows
from compare_timer_drift import PPM, verify
from check_sweep_capture import check

MODES=("fixed","restored","restored18")
CLOCKS=(*PPM,15000)
COMMON=("gcc","-std=c11","-O2","-Werror","-Wconversion","-Wall","-Wextra","-Wshadow","-pedantic",
        "-Ifirmware/head","-DHEAD_BENCH_QUEUED","-DHEAD_BENCH_150K","-DTEST_STREAM_COHERENT",
        "-DTEST_STREAM_STAGGER","-DTEST_SWEEP_CLOCK","-DTEST_SWEEP_RESPONSE")
SAVED=ROOT/"test/swf1-restore.csv"


def compile_model(directory,estimate,actual=None):
    check(type(estimate)==int and abs(estimate)<=30500,"Calibration hypothesis")
    cmd=[*COMMON,f"-DTEST_SWEEP_FIT_PPM={estimate}"]
    if actual is None:
        cmd.extend(("-DTEST_STREAM_REASONS","-DTEST_RESPONSE_REPORT"))
    else:
        check(type(actual)==int and abs(actual)<=30000,"Clock")
        cmd.extend(("-DTEST_PHASE_HOLDOUT","-DTEST_SCAN_PHASE","-DTEST_PHASE_COMPARE",
                    "-DTEST_MISSION_REPLAY","-Ifirmware/common","-Ifirmware/body",
                    f"-DTEST_PHASE_TIMER_PPM={actual}","firmware/head/observation_link.c",
                    "firmware/common/head_link.c","firmware/body/mission.c","test/scan_phase_mix.c"))
    exe=Path(directory)/"response.exe"
    subprocess.run([*cmd,"test/sweep_response.c","-lm","-o",exe],cwd=ROOT,check=True)
    return exe


def measure(ppm,error,records):
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_model(tmp,ppm+error,ppm)
        data=subprocess.check_output([exe],cwd=ROOT,input=records,text=True)
    scores=analyze(csv.DictReader(data.splitlines()),True,MODES)
    return [dict(ppm=ppm,estimate_ppm=ppm+error,mode=m,scene=s,track=t,**scores[s,m,t])
            for m in MODES for s in ("lamp","mixed","alias") for t in TRACKS]


def validate(data):
    data=list(data)
    check(len(data)==len(CLOCKS)*len(MODES)*2*3*len(TRACKS),"Incomplete test matrix")
    result={}
    for error in (-100,100):
        ref=verify(rows(ROOT/f"test/sweep-clock-{'minus' if error<0 else 'plus'}100.csv"),error)
        for mode in MODES:
            tests=[r for r in data if int(r["estimate_ppm"])-int(r["ppm"])==error and r["mode"]==mode]
            scores=verify(tests,error,clocks=CLOCKS)
            if mode=="fixed":
                check({k:r for k,r in scores.items() if k[0] in PPM}==ref,
                      "Regression against saved SWF1 host baseline")
            for (ppm,s,t),row in scores.items():
                result[ppm,error,mode,s,t]=row
    check(len(result)==len(data),"Unexpected case")
    return result


def paired_limit():
    from check_swf_arm import stimulus, GROUPS
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_model(tmp,15000)
        raw=Path(tmp)/"input.u16"
        truth=[]
        with raw.open("wb") as f:
            for group in GROUPS:
                for i in range(50):
                    samples,angle=stimulus(group,i,15000)
                    f.write(struct.pack("<4800H",*samples))
                    truth.append(angle)
        header,*records=subprocess.check_output([exe,raw],text=True).splitlines()
    gain,recovery=map(float,header.split(","))
    check(.567<gain<.569 and 1.66<recovery<1.67,"Unexpected 40 kHz response")
    result=Counter()
    for line,desired in zip(records,truth,strict=True):
        row=line.split(",")
        check(len(row)==10,"Invalid model report")
        for start in [0,5]:
            reason,hit,angle,peak,trigger=row[start:start+5]
            check(trigger=="0" and hit in ("1","0") and isfinite(float(peak)),"Invalid level")
            if hit=="1":
                check(desired is not None and abs(remainder(degrees(float(angle))-desired,360))<=22.5,
                      "Unexpected false or off-axis report")
            if desired is not None and hit=="0":
                result["miss_after" if start else reason]+=1
            if desired is None:
                check(hit=="0","False alarm")
    check(result==Counter(peak=34),"Misses or recovery changed")
    return gain,recovery,result


def summary(table):
    for mode in MODES:
        for scene in ("lamp","mixed","alias"):
            for track in TRACKS:
                block=[r for (_,_,m,s,t),r in table.items() if (m,s,t)==(mode,scene,track)]
                # At least one correct decision does not exclude an error later.
                values=[sum(r[k] for r in block) for k in ("trials","any_enabled","any_wrong","any_wrong_forward")]
                total,on,bad,fwd=values
                print(mode,scene,track,total,on-bad,bad,total-on,fwd)


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument("--generate",type=Path,help="Save a new complete summary file")
    p.add_argument("--workers",type=int,choices=(1,2,3),default=1)
    p.add_argument("--limit",action="store_true",help="Recheck the 34 boundary misses with gcc")
    args=p.parse_args()
    if args.limit:
        print("Mean response, correction, misses before:",*paired_limit())
    if args.generate:
        check(not args.generate.exists(),"Use a new output filename")
        frozen="\n".join(inputs(range(8)))+"\n"
        data=[]
        with ThreadPoolExecutor(args.workers) as pool:
            cases=[(ppm,e) for ppm in CLOCKS for e in (-100,100)]
            for spec,batch in zip(cases,pool.map(lambda v:measure(*v,frozen),cases),strict=True):
                print(spec,"mixed/cold",[(r["mode"],r["any_wrong"],r["any_enabled"]) for r in batch
                                          if r["scene"]=="mixed" and r["track"]=="cold"],flush=True)
                data.extend(batch)
        table=validate(data)
        with args.generate.open("x",encoding="ascii",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=["ppm","estimate_ppm","mode","scene","track",*METRICS],
                                  lineterminator="\n")
            writer.writeheader()
            writer.writerows(data)
    else:
        table=validate(rows(SAVED))
    summary(table)


if __name__=="__main__":
    main()
