"""Measure apparent PCB2 pitch on a calibrated side video. No serial port or board access."""
import argparse
from bisect import bisect_left, bisect_right
import csv
from hashlib import sha256
from itertools import product
import json
from math import asin, atan2, degrees, hypot, isfinite
from pathlib import Path
from statistics import median

from align_odometry_video import read_csv
from check_head_bearing import capture_frames
from check_odometry_trace import numbers
from project_video_points import CONTROL, fit_projection

POINTS=("video_ms","video_margin_ms","rear_u_px","rear_v_px","front_u_px","front_v_px")
SYNC=("sequence","video_ms","video_margin_ms")
SOURCE_HZ=250  # the continuous 4 ms observation stream only, not the SWP1 single snapshot
PERIOD=1000/SOURCE_HZ


def measure(calibration,points,*,pixel,plane_mm,spacing_mm,spacing_margin_mm,mount_deg,mount_margin_deg):
    if (not all(isfinite(x) for x in (pixel,plane_mm,spacing_mm,spacing_margin_mm,mount_deg,mount_margin_deg))
        or min(pixel,plane_mm,spacing_mm,spacing_margin_mm,mount_margin_deg)<=0
        or spacing_margin_mm>=spacing_mm or abs(mount_deg)+mount_margin_deg>=90):
        raise ValueError("Specify positive finite margins and measured marker spacing, and a signed mounting angle")
    project,(xs,ys),residual=fit_projection(read_csv(calibration,CONTROL),plane_mm/1000)

    def mark(u,v):
        x,y=project(u,v)
        corners=[project(u+du,v+dv) for du,dv in product((-pixel,pixel),repeat=2)]
        if any(not (xs[0]+plane_mm/1000<=a<=xs[1]-plane_mm/1000 and
                    ys[0]+plane_mm/1000<=b<=ys[1]-plane_mm/1000) for a,b in corners):
            raise ValueError("Point outside reference rectangle including uncertainty")
        return x,y,plane_mm/1000+max(hypot(a-x,b-y) for a,b in corners)

    rows=[]
    for r in read_csv(points,POINTS):
        time,dt,u,v,p,q=numbers(r,*POINTS)
        if time<0 or dt<=0 or (rows and time-dt<=rows[-1]["video_ms"]+rows[-1]["video_margin_ms"]):
            raise ValueError("Use distinct chronological frames with positive time uncertainty")
        x0,y0,d0=mark(u,v)
        x1,y1,d1=mark(p,q)
        dx,dy=x1-x0,y1-y0
        span=hypot(dx,dy)
        bound=d0+d1
        if dx<=bound or abs(span*1000-spacing_mm)>spacing_margin_mm+bound*1000:
            raise ValueError("Check D5-to-D1 order, marker spacing, perspective, and turning out of plane")
        pitch=degrees(atan2(dy,dx))
        margin=degrees(asin(bound/span))+mount_margin_deg
        if abs(pitch-mount_deg)+margin>=90:
            raise ValueError("Ambiguous pitch")
        rows.append(dict(video_ms=time,video_margin_ms=dt,pcb_deg=pitch,base_deg=pitch-mount_deg,
                         base_margin_deg=margin,observed_span_mm=span*1000))
    if len(rows)<3:
        raise ValueError("Record at least three distinct frames")
    lo=[r["base_deg"]-r["base_margin_deg"] for r in rows]
    hi=[r["base_deg"]+r["base_margin_deg"] for r in rows]
    return dict(frames=rows,max_reference_error_mm=residual*1000,
                median_base_deg=median(r["base_deg"] for r in rows),
                median_range_deg=[median(lo),median(hi)],resolved_up=sum(x>0 for x in lo),
                resolved_down=sum(x<0 for x in hi),min_lower_deg=min(lo),max_upper_deg=max(hi),
                max_step_ms=max(r["video_ms"]-s["video_ms"] for s,r in zip(rows,rows[1:])),
                note="Sampled side-plane angles only. Positive is D1 up. No inference between samples.")


def synchronize(result,observations,anchors):
    """Two optical sync events in a short continuous 4 ms log. Interpolate in sequence space.
    Margins include full window duration, manual sync error, and any non-affine clock drift.
    Report only conservative classifications over *all* candidate windows.
    """
    frames,missing,_=capture_frames(observations)
    if missing or not 3<=len(frames)<=65535:
        raise ValueError("Need an uninterrupted 4 ms observation series shorter than one sequence cycle")
    with observations.open(encoding="utf-8-sig",newline="") as f:
        order=[int(r["sequence"]) for r in csv.DictReader(f)]
    if len(set(order))!=len(order) or len(order)!=len(frames):
        raise ValueError("Ambiguous sequence numbers")
    refs=read_csv(anchors,SYNC)
    if len(refs)!=2:
        raise ValueError("Use two independent optical synchronization events bracketing the marked frames")
    def anchor(row):
        i=order.index(int(row["sequence"]))
        t,dt=numbers(row,"video_ms","video_margin_ms")
        if t<0 or dt<PERIOD:
            raise ValueError("Allow at least a complete observation window in each sync uncertainty")
        return i,t,dt
    a,t0,m0=anchor(refs[0])
    b,t1,m1=anchor(refs[1])
    if not (a<b and t0+m0<t1-m1) or abs((t1-t0)/(b-a)-PERIOD)>.05*PERIOD:
        raise ValueError("Sync order or cadence invalid, use original video times and a continuous 4 ms session")
    # A timestamp marks a window center. Extend its possible coverage by half the
    # **largest** clock slope compatible with the anchor bounds.
    half=(t1+m1-t0+m0)/(b-a)/2
    def line(i,start,end):
        return start+(end-start)*((i-a)/(b-a))
    earliest=[line(i,t0-m0,t1-m1)-half for i in range(a,b+1)]
    latest=[line(i,t0+m0,t1+m1)+half for i in range(a,b+1)]
    counts={k:0 for k in ("usable","unusable","ambiguous")}
    for r in result["frames"]:
        t,dt=r["video_ms"],r["video_margin_ms"]
        if not (t0+m0<t-dt and t+dt<t1-m1):
            raise ValueError("Keep all marked frames between sync events including timing margins")
        start=a+bisect_left(latest,t-dt)
        end=a+bisect_right(earliest,t+dt)
        if start>=end:
            raise ValueError("Frame cannot be matched")
        good=[seen and age<20 for seen,_,age,_ in frames[start:end]]
        state="usable" if all(good) else "unusable" if not any(good) else "ambiguous"
        counts[state]+=1
        r.update(first_sequence=order[start],last_sequence=order[end-1],candidate_windows=end-start,
                 observation=state)
    result["optical_matches"]=counts
    result["synchronization_note"]="4 ms UART. Quality >=55 and age <20 ms, no ground truth bearing, optical cause or motor inference."
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("calibration",type=Path)
    p.add_argument("points",type=Path)
    p.add_argument("output",type=Path)
    for name in ("pixel","plane-mm","spacing-mm","spacing-margin-mm","mount-deg","mount-margin-deg"):
        p.add_argument("--"+name,type=float,required=True)
    p.add_argument("--observations",type=Path,help="Optional isolated 4 ms UART log, including the two optical sync events")
    p.add_argument("--anchors",type=Path)
    args=p.parse_args()
    if bool(args.observations)!=bool(args.anchors):
        p.error("--observations and --anchors must be supplied together")
    try:
        inputs={name:path for name,path in vars(args).items() if isinstance(path,Path) and name!="output"}
        options={name:value for name,value in vars(args).items() if isinstance(value,float)}
        def source_hashes():
            return {name:sha256(path.read_bytes()).hexdigest() for name,path in inputs.items()}
        hashes=source_hashes()
        report=measure(args.calibration,args.points,**options)
        if args.observations:
            synchronize(report,args.observations,args.anchors)
        if hashes!=source_hashes():
            raise ValueError("A source changed during analysis")
        report.update(inputs_sha256=hashes,measurement_settings=options)
        with args.output.open("x",encoding="utf-8",newline="\n") as out:
            out.write(json.dumps(report,indent=2,allow_nan=False)+"\n")
        print("frames",len(report["frames"]),"median angle bounds",report["median_range_deg"],
              report.get("optical_matches","video only"))
    except (ValueError,OSError) as e:
        p.error(str(e))


if __name__=="__main__":
    main()
