"""Reject incomplete SWP1 dumps, replay their samples, optionally export 600 timestamped rows."""
import argparse
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import zlib

ROOT = Path(__file__).resolve().parents[1]
WEIGHTS = ROOT/"firmware/head/sweep_weights.h"
HEADER = struct.Struct("<24I3f9I")
STAMPS = struct.Struct("<600I")
RAW = struct.Struct("<4800I")
SIZE = HEADER.size + STAMPS.size + RAW.size
OK, FAILED, MAX = 0x31505753, 0x45505753, 0xffffffff
PERIOD = (82,)*37+(80,)+(78,)*37
ERRORS = ("none","core clock","ADC or timer setup","capture timeout","DMA error",
          "automatic stop missing","DMA length or table rewind","ADC overflow, active or interrupted",
          "trigger spacing","ADC tag","decode clock","first trigger","tail or additional trigger")


def check(ok, message):
    if not ok:
        raise ValueError(message)


def dump_crc(data):
    return zlib.crc32(bytes(4)+data[4:116]+bytes(4)+data[120:])


def coefficients(text=None):
    lines = (WEIGHTS.read_text(encoding="ascii") if text is None else text).splitlines()[2:-1]
    values = [list(map(int,re.findall(r"-?\d+",x))) for x in lines]
    check(len(values)==150 and all(len(row)==8 for row in values), "Table size")
    check(all(sum(col)==0 and sum(map(abs,col))*2048 < 2**31 for col in zip(*values)), "Unsafe weights")
    return struct.pack("<1200h",*(x for row in values for x in row))


def build(cc, directory, fit_ppm=None):
    check(fit_ppm is None or (type(fit_ppm)==int and abs(fit_ppm)<=30500),"Invalid clock estimate")
    exe = Path(directory)/("sweep-oracle.exe" if fit_ppm is None else f"sweep-fit-{fit_ppm}.exe")
    subprocess.run([cc,"-std=c11","-O2","-Werror","-Wall","-Wextra","-Wshadow","-Wconversion","-pedantic",
                    "-DHEAD_BENCH_QUEUED","-DHEAD_BENCH_150K","-DTEST_STREAM_COHERENT","-DTEST_SWEEP_CLOCK",
                    "-DTEST_STREAM_STAGGER",*([f"-DTEST_SWEEP_FIT_PPM={fit_ppm}"] if fit_ppm is not None else []),
                    "test/sweep_oracle.c","-lm","-o",exe],check=True,cwd=ROOT)
    weights=subprocess.check_output([exe,"--weights"],text=True)
    coefficients(weights)
    if fit_ppm is None or fit_ppm==0:
        check(weights==WEIGHTS.read_text(encoding="ascii"),
              "Stored weights differ from independent host generation")
    return exe


def validate(data):
    check(len(data)==SIZE, f"Expected {SIZE} bytes")
    (tag,error,index,hz,core,scans,n,start,finish,control,status,triggers,left,count,edges,periods,
     adc,reload,stamps_done,stop,cycles,clip,interference,detected,bearing,peak,quality,table,projection,
     crc,last,writes,capture,decode_ticks,before,after) = HEADER.unpack_from(data)
    if tag==FAILED and 0<error<len(ERRORS):
        pos = f", zero-based index {index}" if index!=MAX else ""
        raise ValueError(f"Uncommitted SWP1: {ERRORS[error]}{pos}, words={count}, edges={edges}, "
                         f"ADC=0x{status:x}/0x{triggers:x}, DMA={adc,reload,stamps_done,stop}")
    check((tag,error,index)==(OK,0,MAX),"Invalid SWP1 marker, error or index")
    check(crc==dump_crc(data),"Corrupt SWP1 record")
    check((hz,core,scans,n)==(12000000,96000000,600,8),"Unexpected clock or geometry")
    check((control,left,count,edges,periods,adc,stamps_done,stop,writes)==(0,0,4800,600,0,1,1,1,1)
          and reload in (0,1),"Incomplete DMA or automatic stop")
    check(not status & 0x802 and not triggers & 15,"ADC overflow, active or interrupted")
    elapsed=(finish-start)&MAX
    check(0<elapsed<60000 and before<1<<24 and after<1<<24 and
          0<capture<480000 and capture==(before-after)&0xffffff and
          elapsed*8*92<=capture*100<=elapsed*8*108,"Capture clock mismatch")
    check(0<cycles<1<<24 and 0<decode_ticks<1200000 and
          abs(cycles*elapsed-capture*decode_ticks)<=capture*decode_ticks//100+256*elapsed,
          "Invalid decode timing")
    check(table==zlib.crc32(coefficients()),"Coefficient fingerprint mismatch")
    check(clip<=1 and interference<=1 and detected<=1 and not (detected and (clip or interference)),
          "Invalid decision flags")
    check(all(map(math.isfinite,(bearing,peak,quality))) and abs(bearing)<=math.pi+1e-6 and
          0<=peak<=4095 and 0<=quality<=1.000001 and (not detected or (peak>0 and quality>0)) and
          (detected or bearing==peak==quality==0),"Invalid direction metadata")
    stamps = STAMPS.unpack_from(data,HEADER.size)
    check(12<=((stamps[0]-start)&MAX)<78,"First trigger out of range")
    for j in range(1,600):
        check((stamps[j]-stamps[j-1])&MAX==PERIOD[(j-1)%75],f"Trigger spacing at scan {j}")
    check(last==stamps[-1] and 28<=((finish-last)&MAX)<1024 and (finish-start)&MAX<60000,
          "Additional trigger or invalid tail")
    samples = []
    for i,value in enumerate(RAW.unpack_from(data,HEADER.size+STAMPS.size)):
        c = i%8
        expected = 0x82000000 if c==7 else 0x81000000 | (c<<20)
        check(value & 0x87f38000==expected,f"Bad ADC tag at scan {i//8} D{c+1}")
        samples.append((value>>3)&4095)
    check(bool(clip)==any(x in (0,4095) for x in samples),"Clipping mismatch")
    return (cycles,clip,interference,detected,bearing,peak,quality,projection),stamps,samples


def decode(samples,exe,directory):
    raw = Path(directory)/"input.u16"
    raw.write_bytes(struct.pack("<4800H",*samples))
    first,second = subprocess.check_output([exe,raw],text=True).splitlines()
    fields = first.split()
    q5 = list(map(int,second.split()))
    check(len(fields)==6 and all(x in ("0","1") for x in fields[:3]),"Invalid decision fields")
    check(all(math.isfinite(float(x)) for x in fields[3:]) and len(q5)==112,"Invalid reference decoder output")
    return fields,q5


def replay(data, exe, directory):
    values,stamps,samples = validate(data)
    cycles,clip,interference,detected,bearing,peak,quality,projection = values
    fields,q5=decode(samples,exe,directory)
    check(len(q5)==112 and projection==zlib.crc32(struct.pack("<112i",*q5)),"Q5 projection mismatch")
    check(len(fields)==6 and (clip,interference,detected)==tuple(map(int,fields[:3])),"Host decision mismatch")
    theta,mag,direction = map(float,fields[3:])
    check(abs(math.remainder(theta-bearing,2*math.pi))<2e-5 and
          math.isclose(mag,peak,rel_tol=2e-5,abs_tol=2e-5) and abs(direction-quality)<2e-5,
          "Host angle, amplitude or quality mismatch")
    h=HEADER.unpack_from(data)
    elapsed=(h[8]-h[7])&MAX
    return dict(capture_timer_ticks=elapsed,capture_core_cycles=h[32],decode_timer_ticks=h[33],
                core_per_timer_tick=round(h[32]/elapsed,6),sha256=sha256(data).hexdigest(),scans=len(stamps),words=len(samples),
                first_to_last_ticks=(stamps[-1]-stamps[0])&MAX,clipped=bool(clip),
                interference=bool(interference),detected=bool(detected),
                bearing_deg=round(math.degrees(bearing),4) if detected else None,
                peak_counts=round(peak,5),directionality=round(quality,6),decode_cycles=cycles,
                nominal_decode_ms=round(cycles/96000,6),decode_only_under_frame=h[33]<48000,
                min_adc=[min(samples[c::8]) for c in range(8)],max_adc=[max(samples[c::8]) for c in range(8)])


def export_csv(path,data):
    _,stamps,samples = validate(data)
    with path.open("x",encoding="ascii",newline="") as f:
        w = csv.writer(f,lineterminator="\n")
        w.writerow(["scan","edge_ticks","relative_ticks","interval_ticks",*(f"D{i+1}" for i in range(8))])
        for j,t in enumerate(stamps):
            w.writerow([j,t,(t-stamps[0])&MAX,((t-stamps[j-1])&MAX) if j else "",*samples[j*8:j*8+8]])


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("dump",type=Path)
    p.add_argument("--cc",default="gcc")
    p.add_argument("--csv",type=Path,help="Fresh path, written only after host replay")
    args = p.parse_args()
    try:
        capture = args.dump.read_bytes()
        validate(capture)
        with tempfile.TemporaryDirectory() as tmp:
            result = replay(capture,build(args.cc,tmp),tmp)
        if args.csv:
            export_csv(args.csv,capture)
        print(json.dumps(result,indent=2))
    except (OSError,ValueError,subprocess.CalledProcessError) as exc:
        p.error(str(exc))
