"""Estimate the SWP1 timer clock from two independently measured optical sine tones.
This is an offline stationary-fixture check. It never writes oscillator trim registers."""
import argparse
from hashlib import sha256
import json
from math import cos, sin, tau, isfinite, degrees, pi, remainder
from pathlib import Path
from statistics import median
import tempfile
import subprocess

from check_sweep_capture import MAX, build, check, decode, replay, validate

NOMINAL = 12000000
MIN_SD = 22.0
MIN_FIT = .97


def series(data):
    info, stamps, samples = validate(data)
    check(not info[1], "Clipped reference")
    angles = [tau*((q-stamps[0])&MAX)/NOMINAL for q in stamps]
    channels = []
    for c in range(8):
        x = samples[c::8]
        mean = sum(x)/len(x)
        y = [v-mean for v in x]
        power = sum(v*v for v in y)
        if power >= MIN_SD**2*len(x):
            channels.append((c+1,y,power))
    check(len(channels)>=2, "Need two sufficiently illuminated channels")
    return angles,channels


def score(rate, angles, channels):
    """Fit constant, cosine and sine by least squares at the true nonuniform timestamps."""
    n = len(angles)
    u = [cos(rate*x) for x in angles]
    v = [sin(rate*x) for x in angles]
    su,sv = sum(u),sum(v)
    uu = sum(x*x for x in u)-su*su/n
    vv = sum(x*x for x in v)-sv*sv/n
    uv = sum(x*y for x,y in zip(u,v))-su*sv/n
    det = uu*vv-uv*uv
    check(det>0,"Degenerate fit")
    energy = []
    for _,signal,total in channels:
        a = sum(x*y for x,y in zip(signal,u))
        b = sum(x*y for x,y in zip(signal,v))
        energy.append((vv*a*a-2*uv*a*b+uu*b*b)/(total*det))
    return sum(energy)/len(energy),min(energy)


def estimate(data, hz):
    check(isfinite(hz) and 37500<=hz<=42500, "Reference must be near 40 kHz")
    angles,channels=series(data)
    # Use one shared frequency and separate phase, level and DC for each channel.
    # The global grid spaces candidates by <46 Hz; main lobe ~250 Hz.
    def quality(ppm):
        return score(hz/(1+ppm/1e6), angles, channels)[0]
    best=max(range(-40000,40001,1000),key=quality)
    left,right=best-1000,best+1000
    for _ in range(20):
        a=(2*left+right)/3
        b=(left+2*right)/3
        if quality(a)>quality(b):
            right=b
        else:
            left=a
    ppm=(left+right)*.5
    apparent=hz/(1+ppm/1e6)
    _,weakest=score(apparent,angles,channels)
    check(weakest>=MIN_FIT,"Insufficient single-tone fit, check other lamps, clipping and reference")
    check(abs(ppm)<=30500,"Estimate out of range, verify the external frequency and clock")
    for part in (slice(0,300),slice(300,600)):
        selected=[]
        for c,wave,_ in channels:
            sub=wave[part]
            dc=sum(sub)/len(sub)
            centered=[x-dc for x in sub]
            power=sum(x*x for x in centered)
            check(power>=MIN_SD**2*len(sub)*.8,"Unstable reference level")
            selected.append((c,centered,power))
        check(score(apparent,angles[part],selected)[1]>=.96,"Reference changed mid-record")
    return dict(sha256=sha256(data).hexdigest(),reference_hz=hz,channels=[x[0] for x in channels],
                apparent_hz=round(apparent,4),weakest_fit=round(weakest,6),timer_ppm=round(ppm,2))


def measure(groups, uncertainty, exe, directory):
    check(isfinite(uncertainty) and 0<uncertainty<=100,"Specify an external reference uncertainty in (0,100] ppm")
    check(len(groups)==2 and groups[1][0]-groups[0][0]>=1000, "Separate the reference frequencies by at least 1 kHz")
    seen=set()
    rows=[]
    mid=[]
    for hz, group in groups:
        check(len(group)==3, "Acquire three records per reference")
        rates=[]
        for data in group:
            digest=sha256(data).hexdigest()
            check(digest not in seen, "Repeated file")
            seen.add(digest)
            replay(data,exe,directory)
            result=estimate(data,hz)
            rates.append(result["timer_ppm"])
            rows.append(result)
        mid.append(median(rates))
    ppm=sum(mid)*.5
    spread=max(abs(x["timer_ppm"]-ppm) for x in rows)
    check(abs(mid[0]-mid[1])<=150 and spread<=250, "Reference disagreement, drift or changed setup")
    ratio=1+ppm/1e6
    return dict(records=rows,median_by_tone_ppm=mid,timer_ppm=round(ppm,2),
                timer_hz=round(NOMINAL*ratio,1),apparent_40k_hz=round(40000/ratio,2),
                reference_uncertainty_ppm=uncertainty,max_deviation_ppm=round(spread,2),
                note="Bench estimate only. No trim, artifact rewrite or mission output.")


def analyze_targets(groups,uncertainty,cc,directory,targets):
    """Use the original SWP1 decision and six independent raw references every time.
    Never accept a fit loaded from a user-supplied results file.
    """
    exe=build(cc,directory)
    report=measure(groups,uncertainty,exe,directory)
    if not targets:
        return report
    seen={r["sha256"] for r in report["records"]}
    ppm=round(report["timer_ppm"])
    fitted=build(cc,directory,ppm)
    report.update(host_fit_ppm=ppm,comparisons=[])
    for data in targets:
        digest=sha256(data).hexdigest()
        check(digest not in seen,"Target repeats a reference or previous target")
        seen.add(digest)
        info=replay(data,exe,directory)
        values,_,samples=validate(data)
        fields,_=decode(samples,fitted,directory)
        clip,veto,found=map(int,fields[:3])
        theta,amp,quality=map(float,fields[3:])
        check(clip==info["clipped"] and not (found and (veto or clip)) and abs(theta)<=pi+1e-6 and
              0<=quality<=1.000001 and 0<=amp<=4095 and
              ((found and quality>0 and amp>0) or (not found and theta==amp==quality==0)),
              "Inconsistent fit decision")
        delta=round(degrees(remainder(theta-values[4],tau)),4) if found and info["detected"] else None
        report["comparisons"].append(dict(sha256=digest,original=info,host_only=dict(
            clipped=bool(clip),interference=bool(veto),detected=bool(found),
            bearing_deg=round(degrees(theta),4) if found else None,
            peak_counts=round(amp,5),directionality=round(quality,6)),delta_deg=delta))
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--low-hz",type=float,required=True)
    p.add_argument("--high-hz",type=float,required=True)
    p.add_argument("--reference-ppm",type=float,required=True)
    p.add_argument("--low",type=Path,nargs=3,required=True)
    p.add_argument("--high",type=Path,nargs=3,required=True)
    p.add_argument("--compare",type=Path,nargs="+",default=[],metavar="SWP1",
                   help="Separate target captures for offline comparison, never sent to the vehicle")
    p.add_argument("--cc",default="gcc")
    p.add_argument("--output",type=Path)
    args=p.parse_args()
    try:
        groups=[(frequency,[path.read_bytes() for path in paths])
                for frequency,paths in [(args.low_hz,args.low),(args.high_hz,args.high)]]
        with tempfile.TemporaryDirectory() as directory:
            result=analyze_targets(groups,args.reference_ppm,args.cc,directory,[p.read_bytes() for p in args.compare])
        report=json.dumps(result,indent=2)
        if args.output:
            with args.output.open("x",encoding="utf8",newline="\n") as f:
                f.write(report+"\n")
        print(report)
    except (ValueError,OSError,subprocess.CalledProcessError) as e:
        p.error(str(e))
