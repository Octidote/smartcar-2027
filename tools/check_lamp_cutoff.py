"""Check a clean end-of-light bench capture, not a power cut or a mechanical stop."""
import argparse
import csv
from hashlib import file_digest
import json
from math import isfinite
from pathlib import Path

from calibrate_head_link import (HEAD_LOCK_MIN_INTERVAL_MS, HEAD_MIN_QUALITY, HEAD_MAX_SAMPLE_AGE_MS,
                                 HEAD_LOCK_MAX_CHANGE_CDEG, read_logic2_capture)
from check_drive_cutoff import falling_edges,read_logic_samples

OUTPUTS=("run_req","drive_en_left","drive_en_right")


def digest(path):
    with path.open("rb") as f:
        return file_digest(f,"sha256").hexdigest()


def check_wire(path):
    # At 115200 baud successive 8N1 starts span at least 10 bit periods.
    # Allow 5% clock error, irrespective of the decoder's stop-bit convention.
    channels={"Head TX":[],"Body RX":[]}
    with path.open(encoding="utf-8-sig",newline="") as f:
        rows=csv.DictReader(f)
        if not rows.fieldnames or len(rows.fieldnames)!=len(set(rows.fieldnames)):
            raise ValueError("Missing or repeated UART column")
        for row in rows:
            if row.get("name") in channels:
                try:
                    t=float(row["start_time"])
                    duration=float(row["duration"])
                except (TypeError,KeyError,ValueError) as exc:
                    raise ValueError("Invalid UART timestamp") from exc
                channels[row["name"]].append((t,t+duration))
    for values in channels.values():
        values.sort()
        if any(start2-start<.95*10/115200 or end>start2+1e-8
               for (start,end),(start2,_) in zip(values,values[1:])):
            raise ValueError("Overlapping or implausibly fast UART bytes at 115200 8N1")


def analyze(uart,logic,error_ms,limit_ms=10.0,hold_ms=50.0,max_sample_ms=.05):
    if not all(isfinite(x) and x>0 for x in (error_ms,limit_ms,hold_ms,max_sample_ms)) or max_sample_ms>=1:
        raise ValueError("Use positive finite bounds and sub-ms sampling")
    check_wire(uart)
    obs,wire={},{}
    records,diag=read_logic2_capture(uart,obs,wire_details=wire)
    if any(diag.values()) or wire["partial_tx"] or wire["partial_rx"] or len(records)<5:
        raise ValueError("Need five or more clean, complete frames in a continuous TX/RX capture")
    times,signals=read_logic_samples(logic,("lamp_on",*OUTPUTS))
    time=[1000*x for x in times]
    if max(b-a for a,b in zip(time,time[1:]))>max_sample_ms+1e-8:
        raise ValueError("Insufficient logic sampling")
    def edge(name):
        state=signals[name]
        falls=falling_edges(state)
        if not state[0] or len(falls)!=1 or state[-1]:
            raise ValueError(name+" must start high, fall once and stay low")
        i=falls[0]
        return (time[i-1]-error_ms,time[i]+error_ms)
    off=edge("lamp_on")
    fall={n:edge(n) for n in OUTPUTS}
    def elapsed(a,b):
        return [round(b[0]-a[1],6),round(b[1]-a[0],6)]
    issues=[]
    before=[]
    dark=[]
    previous=None
    for seq,tx,rx,age in records:
        if rx is None or age<2 or age+rx-tx+2*error_ms>=HEAD_MAX_SAMPLE_AGE_MS:
            raise ValueError("Lost or expired frame, terminal alert or invalid window age")
        if tx-error_ms<time[0] or rx+error_ms>time[-1]:
            raise ValueError("Logic trace must cover the UART export")
        if previous:
            s,a,b=previous
            if ((seq-s)%65536!=1 or tx<wire["complete_tx"][s][1]-1e-6
                or not 3-1e-6<=tx-a<=5+1e-6 or not HEAD_LOCK_MIN_INTERVAL_MS-1e-6<=rx-b<=6+1e-6):
                raise ValueError("Need a continuous 4 ms stream without gaps, overlaps or reordered frames")
        previous=seq,tx,rx
        detected,bearing,quality=obs[seq]
        if rx+error_ms<off[0]:
            before.append((seq,detected,bearing,quality))
        if not detected and tx-error_ms<=off[1] and rx+error_ms>=off[0]:
            raise ValueError("Loss began before extinction or cannot be separated from it")
        if tx-error_ms>off[1] and not detected:
            dark.append((seq,tx,rx))
        if dark and detected:
            issues.append(f"Detection after dark frame at sequence {seq}")
    if len(before)<3 or any(not r[1] or r[3]<HEAD_MIN_QUALITY for r in before[-3:]):
        raise ValueError("Need three usable arrivals before lamp extinction")
    if any(abs((a[2]-b[2]+18000)%36000-18000)>HEAD_LOCK_MAX_CHANGE_CDEG
           for a,b in zip(before[-3:-1],before[-2:])):
        raise ValueError("Inconsistent pre-trigger direction")
    if len(dark)<2:
        raise ValueError("Need at least two no-detection frames after lamp extinction")
    seq,tx,rx=dark[0]
    tx_interval=(tx-error_ms,tx+error_ms)
    rx_interval=(rx-error_ms,rx+error_ms)
    intervals={name:elapsed(off,b) for name,b in fall.items()}
    for name,bounds in fall.items():
        if bounds[0]<=off[1]:
            issues.append(name+" fall cannot be resolved after the light went out")
        if bounds[1]-off[0]>limit_ms+1e-9:
            issues.append(name+" exceeds the end-to-end timing budget")
        if time[-1]-error_ms-bounds[1]<hold_ms-1e-9:
            issues.append(name+" low hold too short")
    if records[-1][2]-error_ms<max(b[1] for b in fall.values())+hold_ms:
        issues.append("UART coverage too short to verify continuous darkness during hold")
    if fall["run_req"][0]<=rx_interval[1]:
        issues.append("Cannot attribute shutdown to a delivered dark frame")
    return dict(passed=not issues,issues=issues,uart_sha256=digest(uart),logic_sha256=digest(logic),
                error_ms=error_ms,limit_ms=limit_ms,hold_ms=hold_ms,max_sample_ms=max_sample_ms,
                first_dark_sequence=seq,lamp_off_ms=off,off_to_dark_tx_ms=elapsed(off,tx_interval),
                dark_transport_ms=elapsed(tx_interval,rx_interval),dark_rx_to_run_off_ms=elapsed(rx_interval,fall["run_req"]),
                off_to_output_fall_ms=intervals,cutoff_before_dark_rx=fall["run_req"][1]<rx_interval[0])


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uart",type=Path)
    parser.add_argument("logic",type=Path)
    parser.add_argument("--error-ms",type=float,required=True)
    parser.add_argument("--limit-ms",type=float,default=10)
    parser.add_argument("--hold-ms",type=float,default=50)
    parser.add_argument("--max-sample-us",type=float,default=50)
    args=parser.parse_args()
    try:
        report=analyze(args.uart,args.logic,args.error_ms,args.limit_ms,args.hold_ms,args.max_sample_us/1000)
    except (OSError,ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(report,allow_nan=False,indent=2))
    raise SystemExit(int(not report["passed"]))
