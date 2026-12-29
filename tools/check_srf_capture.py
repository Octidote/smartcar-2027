"""Check 250 paired SRF1 windows. The only output path is SWD evidence."""
import argparse
import binascii
from collections import Counter
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import zlib

import check_nrf_capture as wire
import check_nrf_shadow as body
from check_swc_capture import META, ROW, SIZE, inspect as acquisition, elapsed, check

SESSION = int.from_bytes(b"SRF1","little")
TX = struct.Struct("<16I")
FIELDS = "tag version session channel submitted completed error stream max_submit max_transfer max_finish first last end capture_crc crc".split()
FILES = ("shadow_report", "shadow_frames", "stream_dump", "sweep_tx")
WINDOWS = 250


def load(directory):
    dumps=[]
    for name,n in zip(FILES,(body.SIZE,4016,SIZE,TX.size),strict=True):
        with (directory/(name+".bin")).open("rb") as f:
            data=f.read(n+1)
        check(len(data)==n, f"{name}: expected {n} bytes")
        dumps.append(data)
    return dumps


def encode(seq,seen,age,angle,quality):
    data=wire.FRAME.pack(0x10|seen,quality,SESSION,seq,age,angle,0,0)[:-2]
    return data+struct.pack("<H",binascii.crc_hqx(data,0xffff))


def tx_checksum(data):
    return zlib.crc32(bytes(4)+data[4:60]+bytes(4))


def float32(f):
    return struct.unpack("<f",struct.pack("<f",f))[0]


def quantize(value):
    return int(math.copysign(math.floor(abs(value)+.5),value))


def encoded_angles(bearing, confidence, detected):
    if not detected:
        return 0,0
    # The firmware rounds both the scale factor and the multiplication in float.
    angle=quantize(float32(float32(18000.0/float32(math.pi))*bearing))
    quality=quantize(float32(confidence*100))
    return max(-18000,min(18000,angle)),min(100,max(1,quality))


def inspect(report, frames, capture, transmitter, physical=False, *, dark=False, bearing=None, diagnostic=False):
    check(sum([dark,bearing is not None,diagnostic])==1,"Select exactly one lighting condition")
    optical,rows=acquisition(capture,dark=dark,bearing=bearing,radio=True)
    first,last,end=META.unpack_from(capture)[5:8]
    check(len(transmitter)==TX.size,"Wrong SRF1 TX size")
    tx=dict(zip(FIELDS,TX.unpack(transmitter),strict=True))
    check((tx["tag"],tx["version"],tx["session"],tx["channel"])==(SESSION,1,SESSION,42),"Wrong SRF1 TX")
    check(tx["crc"]==tx_checksum(transmitter) and tx["capture_crc"]==META.unpack_from(capture)[-1],
          "TX checksum or capture mismatch")
    check(tx["submitted"]==tx["completed"]==WINDOWS and not tx["error"],"Incomplete TX")
    check(0<tx["max_transfer"]<tx["max_submit"]<18000 and
          optical["max_edge_to_result_ticks"]<tx["max_submit"]<=tx["max_finish"]<24000,
          "TX timing bounds")
    for i,t,edge in [(0,tx["first"],first+48000-78),(-1,tx["last"],last)]:
        check(rows[i]["delay_ticks"]<elapsed(t,edge)<=tx["max_submit"],"Wrong first/last TX time")
    check(elapsed(tx["last"],last)<=elapsed(tx["end"],last)<=tx["max_finish"] and
          elapsed(tx["end"],last)<=elapsed(end,last),"Unexpected TX tail")
    h,ticks,packets,overflow=body.unpack(report,frames,sweep=True)
    check(len(packets)==WINDOWS and not overflow,"Incomplete RX")
    digest,locked,longest,run,first_lock,gap=wire.SEED,0,0,0,None,0
    previous=None
    for i,(row,packet,raw) in enumerate(zip(rows,packets,ROW.iter_unpack(capture[META.size:]),strict=True),1):
        t,seq,age,angle,quality,lock,distance,seen,reserved=packet
        check((seq,age,seen,distance,reserved)==(i,4,row["detected"],0,0),f"Unexpected RX fields {i}")
        check((angle,quality)==encoded_angles(raw[4],raw[6],seen),f"Head and RX decisions differ {i}")
        continuous=False
        if previous:
            dt=elapsed(t,previous[0])
            gap=max(dt,gap)
            check(1<=dt<=8,f"Unexpected spacing at {i}")
            diff=abs(angle-previous[3])
            continuous=dt>=3 and min(diff,36000-diff)<=4500
        expected=min(3,previous[5]+1 if continuous else 1) if seen and quality>=55 else 0
        check(expected==lock,f"Lock mismatch {i}")
        if lock==3:
            locked+=1
            first_lock=first_lock or i
            run=0
        else:
            run+=1
            longest=max(longest,run)
        digest=wire.fold(digest,encode(i,seen,age,angle,quality))
        previous=packet
        row.update(rx_ms=t,wire_age_ms=age,wire_cdeg=angle,wire_quality=quality,rx_lock=lock)
    check(digest==tx["stream"],"Submitted payloads differ from receiver")
    duration=elapsed(packets[-1][0],packets[0][0])
    check(abs(duration-4*(WINDOWS-1))<=40,"Unexpected burst duration")
    gates=body.inspect_ticks(h,ticks,packets,physical,sweep=True)
    issues=optical["optical_issues"].copy()
    if bearing is not None and (not locked or not gates):
        issues.append("no qualified initial lock or RAM requests")
    if dark and gates:
        issues.append("unexpected RAM request in darkness")
    summary={"session":"SRF1","source":"sensors" if physical else "fixed","channel":42,
             "packets":len(packets),"duration_ms":duration,"max_gap_ms":gap,"locked":locked,
             "longest_unlocked_frames":longest,"first_lock":first_lock,"max_submit_ticks":tx["max_submit"],
             "max_transfer_ticks":tx["max_transfer"],"max_completion_ticks":tx["max_finish"],
             "ram_requests":gates,"navigation_ticks":len(ticks),"cutoff_ms":210,
             "modes":dict(Counter(body.MODES[t["mode"]] for t in ticks)),"optical":optical,
             "issues":issues,"diagnostic_only":diagnostic,"power_approved":False,"one_way_delay_measured":False,
             "sha256":{k:sha256(v).hexdigest() for k,v in zip(FILES,(report,frames,capture,transmitter),strict=True)}}
    return summary,rows,ticks


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directory",type=Path)
    ap.add_argument("--source",choices=("fixed","sensors"),required=True)
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--bearing",type=float)
    mode.add_argument("--dark",action="store_true")
    mode.add_argument("--diagnostic",action="store_true",help="No stable light expected. No optical acceptance.")
    ap.add_argument("--csv",type=Path)
    ap.add_argument("--ticks",type=Path)
    args=ap.parse_args()
    try:
        summary,rows,ticks=inspect(*load(args.directory),args.source=="sensors",dark=args.dark,
                                  bearing=args.bearing,diagnostic=args.diagnostic)
        for name,records in [(args.csv,rows),(args.ticks,ticks)]:
            if name:
                with name.open("x",encoding="utf-8-sig",newline="") as f:
                    out=csv.DictWriter(f,fieldnames=list(records[0]))
                    out.writeheader()
                    out.writerows(records)
        print(json.dumps(summary,indent=2))
        if summary["issues"]:
            ap.error("Review the optical issues. Original recordings preserved.")
    except (ValueError,OSError,struct.error) as exc:
        ap.error(str(exc))


if __name__=="__main__":
    main()
