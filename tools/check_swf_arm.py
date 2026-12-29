"""Paired digital replay of the linked SWC1 and six isolated SWF1 images.

This test only uses generated edge records and ADC counts. With no --profiles,
the temporary calibration builds are removed automatically. No device access.
"""
from argparse import ArgumentParser
import csv
from hashlib import sha256
import io
import json
import math
from pathlib import Path
import random
import sys
import tempfile

import build_sweep_continuous as builder
from check_sweep_capture import check
from check_swc_capture import inspect
import fit_sweep_board as fit

sys.path.insert(0, str(builder.ROOT/"test"))
from test_clk_probe import digital, events, fixture

# Random order is not needed. The directory letters are for local reuse only.
CLOCKS = [("B",-30000),("F",-500),("D",0),("C",500),("A",15000),("E",30000)]
GROUPS = ("bright", "weak", "mixed", "image_only", "no_lamp")
FIELDS = ("clock_ppm","condition","version","windows","within_22_5","wrong_sector",
          "missed","false_alarm","correct_silence","interference","max_error_deg","adc_sha256")
REFERENCE = builder.ROOT/"test/swf1-paired.csv"


def prepare(directory, ppm, build, deps):
    pairs=[]
    if build:
        directory.mkdir(parents=True, exist_ok=False)
    for i,delta in enumerate([0,11,-9]):
        csvfile=directory/f"{i}.csv"
        dump=directory/f"{i}.bin"
        waveform="".join(digital(events(ppm+delta,phase=2+i*3,n=3001,samples=50)))
        data=fixture(tag=int.from_bytes(b"CLK1","little"),max_copy=380+i)
        if build:
            csvfile.write_text(waveform,encoding="utf8",newline="\n")
            dump.write_bytes(data)
        check(csvfile.read_text("utf8")==waveform and dump.read_bytes()==data,"Not our synthetic CLK1 input")
        pairs.append((csvfile,dump))
    meta=fit.calibrate("LAB-SYNTH",pairs,sample_msps=50.,edge_ns=24.,reference_ppm=20.)
    check(meta["estimate_ppm"]==ppm, "Unexpected synthetic clock estimate")
    with tempfile.TemporaryDirectory() as tmp:
        profile=fit.make_profile(meta,tmp)
    arm=directory/"arm"
    if build:
        builder.build(deps,arm,profile=profile)
    fit.verify(arm,profile)
    return arm/(builder.FIT_STEM+".elf"),profile["metadata"]["profile_crc"]


def stimulus(group, i, ppm):
    """Independent timing, quantization and source geometry. No firmware calls."""
    check(group in GROUPS and 0<=i<50, "Unknown condition")
    rng=random.Random(672019+i)
    angle=i*22.5 % 360
    wanted=group in ("bright","weak","mixed")
    amp=32 if group=="bright" else 3 if wanted else 0
    image=30 if group in ("mixed","image_only") else 0
    alias=(110000,190000)[i%2]+(-100,-50,0,50,100)[i//2%5]
    gain=[max(0.,math.cos(math.radians(45*c-angle)))**1.3 for c in range(8)]
    sideways=[gain[(c-2)%8] for c in range(8)]
    p,q,r=(math.tau*rng.random() for _ in range(3))
    skew=[rng.uniform(-.13,.13) for _ in range(8)]
    freq=12000000*(1+ppm/1e6)
    samples=[]
    for j in range(600):
        pos=j%75
        t=(80*j+2*min(pos,75-pos))/freq
        for c in range(8):
            arg=math.tau*(t+c*620e-9)
            v=2048+amp*gain[c]*math.sin(40000*arg+p+skew[c])
            v+=image*sideways[c]*math.sin(alias*arg+q)
            v+=18*math.sin(10000*arg+r)+rng.uniform(-1,1)
            samples.append(round(v))
    return samples,angle if wanted else None


def score(rows, truth):
    check(len(rows)==len(truth) and len(rows)>0, "Missing rows")
    counters=dict.fromkeys(FIELDS[4:10],0)
    errors=[]
    for row,angle in zip(rows,truth,strict=True):
        check(not row["clipped"],"Unexpected clipping")
        counters["interference"]+=row["interference"]
        if angle is None:
            key="false_alarm" if row["detected"] else "correct_silence"
        elif row["detected"]:
            error=abs(math.remainder(row["bearing_deg"]-angle,360))
            check(math.isfinite(error),"Invalid bearing")
            errors.append(error)
            key="within_22_5" if error<=22.5+1e-5 else "wrong_sector"
        else:
            key="missed"
        counters[key]+=1
    check(sum(counters[k] for k in FIELDS[4:9])==len(rows),"Missing classification")
    return dict(windows=len(rows),**counters,max_error_deg=f"{max(errors):.4f}" if errors else "")


def replay(nominal, measured, checksum, ppm):
    from check_swc_arm import Stream, blocks
    benches=[Stream(nominal),Stream(measured)]
    expected={}
    hashes={}
    for name in GROUPS:
        truth=[]
        digest=sha256()
        for i in range(50):
            samples,angle=stimulus(name,i,ppm)
            # One immutable set of E-DMA words per window goes into both ELFs.
            parts=tuple(blocks(samples))
            digest.update(b"".join(parts))
            for bench in benches:
                bench.push(parts)
            truth.append(angle)
        hashes[name]=digest.hexdigest()
        expected[name]=truth
    outputs=[inspect(bench.finish(),profile_crc=crc)[1]
             for bench,crc in zip(benches,(None,checksum),strict=True)]
    if ppm==0:
        check(outputs[0]==outputs[1],"At nominal clock all SWC1 and SWF1 decisions must be identical")
    for n,name in enumerate(GROUPS):
        for version,rows in zip(("SWC1","SWF1"),outputs,strict=True):
            yield dict(clock_ppm=ppm,condition=name,version=version,adc_sha256=hashes[name],
                       **score(rows[50*n:50*n+50],expected[name]))


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument("--deps",type=Path,default=builder.BASE)
    p.add_argument("--profiles",type=Path,help="Reuse six local synthetic fitA..fitF directories after verifying")
    p.add_argument("--out",type=Path,help="Write a new result file instead of checking the saved summary")
    args=p.parse_args()
    check(builder.inspect()==json.loads((builder.DEFAULT/(builder.STEM+".json")).read_bytes()),
          "Unexpected SWC1 image")
    nominal=builder.DEFAULT/(builder.STEM+".elf")
    output=io.StringIO(newline="")
    writer=csv.DictWriter(output,fieldnames=FIELDS,lineterminator="\n")
    writer.writeheader()
    with tempfile.TemporaryDirectory(prefix="synthetic-swf1-") as root:
        for name,ppm in CLOCKS:
            directory=(args.profiles or Path(root)).absolute()/("fit"+name)
            image,crc=prepare(directory,ppm,args.profiles is None,args.deps.absolute())
            results=list(replay(nominal,image,crc,ppm))
            writer.writerows(results)
            print(ppm,[(v["condition"],v["version"],v["within_22_5"],v["wrong_sector"],
                        v["missed"],v["false_alarm"]) for v in results],flush=True)
    if args.out:
        with args.out.open("x",encoding="utf8",newline="\n") as f:
            f.write(output.getvalue())
    else:
        check(REFERENCE.read_text("utf8")==output.getvalue(),"Paired comparison changed")
    print("1500 paired windows. Injected ADC and timers. No physical measurements.")


if __name__=="__main__":
    main()
