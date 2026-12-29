"""Inspect SWC1 evidence without inferring a physical clock or approving motion."""
import argparse
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import struct
import zlib

from check_sweep_capture import check, coefficients

META = struct.Struct("<24I")
ROW = struct.Struct("<IHBBfff")
KEYS = ("tag version error index start first last end produced processed windows hits clipped interference "
        "high_water max_copy max_age max_process max_delay weights_crc adc_flags trigger_flags dma_flags crc").split()
SIZE = META.size+250*ROW.size
OK, ERROR = 0x31435753, 0x45435753
MASK = 0xffffffff
REASONS = ("none","core clock","peripheral setup","DMA","ADC overflow or trigger","DMA buffer ownership",
           "queue full","IRQ timing","stalled consumer","trigger spacing","ADC tag","late result",
           "incomplete","manual stop")
FIELDS = ("window","last_trigger_ticks","elapsed_from_first_ticks","delay_ticks","queue_depth",
          "clipped","interference","detected","bearing_deg","peak_counts","directionality")


def elapsed(a, b):
    return (a-b)&MASK


def checksum(data):
    return zlib.crc32(bytes(4)+data[4:92]+bytes(4)+data[96:])


def inspect(data, *, dark=False, bearing=None, radio=False, probe=False, profile_crc=None):
    check(sum([radio,probe,profile_crc is not None])<=1, "Mixed capture conditions")
    tag,fail=(0x31435253,0x45435253) if radio else (OK,ERROR)
    kind="SRC1" if radio else "SWC1"
    if probe:
        tag,fail,kind=0x314b4c43,0x454b4c43,"CLK1"
    if profile_crc is not None:
        check(type(profile_crc) is int and 0<=profile_crc<=MASK,"Invalid SWF1 profile CRC")
        tag,fail,kind=0x31465753,0x45465753,"SWF1"
    causes=REASONS+(("radio init","busy","frame encode","TX input","TX too late",
                     "TX status","TX completion","submission count") if radio else ())
    check(len(data)==SIZE,f"Read exactly {SIZE} bytes, including the header")
    check(bearing is None or (not dark and math.isfinite(bearing) and -180<=bearing<=180),"Condition")
    h=dict(zip(KEYS,META.unpack_from(data),strict=True))
    if h["tag"]==fail and 0<h["error"]<len(causes):
        raise ValueError(f'Uncommitted {kind}: {causes[h["error"]]}, zero-based batch progress {h["index"]}, '
                         f'produced/processed {h["produced"]}/{h["processed"]}, '
                         f'ADC 0x{h["adc_flags"]:x}/0x{h["trigger_flags"]:x}, DMA 0x{h["dma_flags"]:x}')
    check((h["tag"],h["version"],h["error"],h["index"])==(tag,1,0,MASK),"Incomplete "+kind+" header")
    check(h["crc"]==checksum(data),kind+" checksum mismatch")
    expected=zlib.crc32(coefficients()) if profile_crc is None else profile_crc
    check(h["weights_crc"]==expected,"Unexpected weights or profile")
    check(h["produced"]==h["processed"]==2000 and h["windows"]==250,"Incomplete batch")
    check(not (h["adc_flags"]&2 or h["trigger_flags"]&15 or h["dma_flags"]),"Acquisition fault")
    check(12<=elapsed(h["first"],h["start"])<78 and elapsed(h["last"],h["first"])==12000000-78,
          "Bad first/last trigger")
    check(1<=h["high_water"]<=3 and 0<h["max_copy"]<5840 and 0<h["max_age"]<18000 and
          0<h["max_process"]<18000 and 28<h["max_delay"]<18000,"Queue/timing bounds")
    rows, offsets = [], []
    empty = max_empty = run = longest = 0
    for i,(stamp,delay,flags,depth,angle,peak,quality) in enumerate(ROW.iter_unpack(data[META.size:]),1):
        label=f"window {i}: "
        check(elapsed(stamp,h["first"])==i*48000-78, label+"trigger spacing")
        check(28<delay<=h["max_delay"] and 1<=depth<=h["high_water"],label+"delay or depth")
        clip,interference,seen=(int(bool(flags&k)) for k in (1,2,4))
        check(0<=flags<=4 and not (seen and (clip or interference)),label+"invalid flags")
        check(math.isfinite(angle) and abs(angle)<=math.pi+1e-6 and
              0<=peak<=4095 and 0<=quality<=1.000001 and
              (peak>0 and quality>0 if seen else angle==peak==quality==0),label+"decision fields")
        angle_deg=math.degrees(angle) if seen else None
        if seen and bearing is not None:
            offsets.append(abs(math.remainder(angle_deg-bearing,360)))
        run = run+1 if seen else 0
        empty = empty+1 if not seen else 0
        longest,max_empty = max(longest,run),max(max_empty,empty)
        rows.append(dict(zip(FIELDS,(i,stamp,elapsed(stamp,h["first"]),delay,depth,clip,interference,
                                      seen,angle_deg,peak,quality),strict=True)))
    for key,col in [("hits","detected"),("clipped","clipped"),("interference","interference")]:
        check(h[key]==sum(row[col] for row in rows),"Mismatched counter "+key)
    check(max(r["delay_ticks"] for r in rows)==h["max_delay"] and
          max(r["queue_depth"] for r in rows)==h["high_water"],"Unmatched queue peak")
    check(rows[-1]["delay_ticks"]<=elapsed(h["end"],h["last"])<(30000 if radio else 24000),"Unexpected stop time")
    # This checks the acquisition path and summarizes separately what the lamp
    # observations support. Darkness and known angle are stationary-only tests.
    issues=[]
    if h["clipped"]:
        issues.append("clipped")
    if dark and h["hits"]:
        issues.append("detection in darkness")
    if bearing is not None:
        if longest<3:
            issues.append("no three successive detections")
        if any(x>22.5+1e-5 for x in offsets):
            issues.append("angle outside the expected sector")
    return {"format":kind,"sha256":sha256(data).hexdigest(),"windows":250,"scans":150000,
            "conversions":1200000,"hits":h["hits"],"clipped":h["clipped"],"interference":h["interference"],
            "longest_detection_run":longest,"longest_nondetection_run":max_empty,
            "max_angle_error_deg":max(offsets,default=None),"max_depth":h["high_water"],
            "max_copy_ticks":h["max_copy"],"max_pending_ticks":h["max_age"],
            "max_processing_ticks":h["max_process"],"max_edge_to_result_ticks":h["max_delay"],
            "first_to_last_ticks":elapsed(h["last"],h["first"]),"timer_frequency_measured":False,
            "mode":"dark" if dark else "bearing" if bearing is not None else "capture_only",
            "optical_issues":issues,"power_approved":False},rows


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("dump",type=Path)
    group=ap.add_mutually_exclusive_group()
    group.add_argument("--dark",action="store_true")
    group.add_argument("--bearing",type=float)
    ap.add_argument("--csv",type=Path)
    args=ap.parse_args()
    try:
        with args.dump.open("rb") as f:
            report,rows=inspect(f.read(SIZE+1),dark=args.dark,bearing=args.bearing)
        if args.csv:
            with args.csv.open("x",encoding="utf-8-sig",newline="") as f:
                out=csv.DictWriter(f,FIELDS)
                out.writeheader()
                out.writerows(rows)
        print(json.dumps(report,indent=2))
        if report["optical_issues"]:
            ap.error("Review the optical issues. Original data preserved.")
    except (ValueError,OSError,struct.error) as error:
        ap.error(str(error))


if __name__=="__main__":
    main()
