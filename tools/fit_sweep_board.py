"""Build or recheck one isolated SWF1 after three independently measured CLK1 runs.

Re-read all six originals on every invocation. No --ppm option, flash access,
motor output, wireless transmitter or in-place changes to any existing project image.
"""
from argparse import ArgumentParser
from hashlib import sha256
import json
import csv
import math
from pathlib import Path
import re
from statistics import median
import struct
import subprocess
import tempfile
import zlib

import build_sweep_continuous as builder
from check_clk_probe import inspect_files, NOMINAL
from check_swc_capture import inspect as inspect_capture, SIZE
from check_sweep_capture import build as oracle, check, coefficients


def calibrate(board, pairs, **limits):
    check(isinstance(board,str) and re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{1,31}',board),
          'Use a short local board ID such as PCB2-A01, without spaces')
    check(len(pairs)==3, 'Three independent CLK1 runs required')
    reports=[]
    for path,dump in pairs:
        info=inspect_files(path,dump,**limits)
        for prior in reports:
            check(all(info[k]!=prior[k] for k in ('csv_sha256','swd_sha256','interval_sha256')),
                  'Repeated CLK1 waveform, interval pattern or SWD dump')
        reports.append(info)
    estimate=round(median(r['timer_ppm'] for r in reports))
    check(abs(estimate)<=30500,'Measured frequency out of range')
    # Screening limits for this test image only. Supply and temperature are not
    # measured in this record. Do not extrapolate to another board or field run.
    bound=max(abs(x-estimate) for r in reports for x in r['bound_ppm'])
    check(bound<=100,'Spread including instrument error exceeds 100 ppm')
    check(max(r['max_4ms_span_ppm'] for r in reports)<=100,'Clock varies within a run')
    return dict(board=board,estimate_ppm=estimate,max_deviation_ppm=round(bound,4),
                records=[{k:r[k] for k in ('swd_sha256','csv_sha256','interval_sha256')} for r in reports],
                limits=limits,nominal_timer_hz=NOMINAL,radio=False,trim=False,power_approved=False)


def nearest(x):
    return int(math.copysign(math.floor(abs(x)+.5),x))


def rotation_table(ppm):
    scale=1+ppm/1e6
    seq=[]
    for b in range(4):
        for tone in (4,2,3,5):
            phase=math.tau*10*b*tone*(1/scale-1)
            seq.extend((nearest(65536*math.cos(phase)),nearest(65536*math.sin(phase))))
    return struct.pack('<32i',*seq)


def projection_bound(weights,rotation):
    rows=list(struct.iter_unpack('<8h',weights))
    pairs=list(struct.iter_unpack('<ii',rotation))
    check(len(rows)==150 and len(pairs)==16,'Coefficient shape')
    maxima=[]
    for col in zip(*rows,strict=True):
        # Every partial product fits int32 even before the exact DC cancellation.
        check(sum(col)==0 and sum(map(abs,col))*4095 < 2**31,'Partial sum overflow or nonzero DC')
        maxima.append(sum(map(abs,col))*2048)
    worst=0
    for i,(co,si) in enumerate(pairs):
        check(abs(math.hypot(co,si)-65536)<=1,'Not a unit phasor')
        x,y=maxima[(i%4)*2:(i%4+1)*2]
        tmp=max(x*abs(co)+y*abs(si), x*abs(si)+y*abs(co))+32768
        check(tmp<2**63 and tmp//65536+1200<2**31,'Unsafe fixed-point rotation')
        worst=max(worst,(tmp//65536+1200)//2400)
    # Sums of four harmonic blocks and all eight channels remain int64.
    check(worst*4<2**31 and 128*(4*worst)**2<2**63,'Unsafe power sum')
    return worst


def make_profile(calibration, directory, cc='gcc'):
    ppm=calibration['estimate_ppm']
    executable=oracle(cc,directory,ppm)
    header=subprocess.check_output([executable,'--weights'],text=True)
    weights=coefficients(header)
    rotation=rotation_table(ppm)
    bound=projection_bound(weights,rotation)
    meta=dict(calibration,weights_sha256=sha256(weights).hexdigest(),rotation_sha256=sha256(rotation).hexdigest(),
              q5_abs_bound=bound)
    crc=zlib.crc32(weights+rotation+json.dumps(meta,sort_keys=True,separators=(',',':')).encode('ascii'))
    meta['profile_crc']=crc
    header+='static const int32_t sweep_rotation[4][4][2] = {\n'
    for i in range(4):
        row=struct.unpack_from('<8i',rotation,i*32)
        header+='    {'+', '.join('{%d, %d}'%row[j:j+2] for j in range(0,8,2))+'},\n'
    header+='};\nstatic const uint32_t sweep_profile_crc = UINT32_C(%d);\n'%crc
    return {'weights':weights,'rotation':rotation,'header':header,'metadata':meta}


def verify(output,profile):
    result=builder.inspect(output,profile=profile)
    info=json.loads((output/(builder.FIT_STEM+'.json')).read_bytes())
    check(result==info,'SWF1 manifest does not match reanalysis of original files')
    return result


def read_run(path,profile,*,bearing=None,dark=False):
    with path.open('rb') as f:
        report,_=inspect_capture(f.read(SIZE+1),profile_crc=profile['metadata']['profile_crc'],
                                 bearing=bearing,dark=dark)
    return report


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument('--board',required=True)
    p.add_argument('--pair',type=Path,nargs=2,action='append',required=True,metavar=('CSV','CLK1_DUMP'))
    p.add_argument('--sample-msps',type=float,required=True)
    p.add_argument('--edge-ns',type=float,required=True)
    p.add_argument('--reference-ppm',type=float,required=True)
    p.add_argument('--deps',type=Path,default=builder.BASE)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--verify',action='store_true')
    p.add_argument('--arm',action='store_true',help='Run linked M33 functions with artificial stimuli')
    p.add_argument('--capture',type=Path,help='Evaluate a later SWF1 SWD dump, with --verify')
    condition=p.add_mutually_exclusive_group()
    condition.add_argument('--bearing',type=float)
    condition.add_argument('--dark',action='store_true')
    args=p.parse_args()
    try:
        check(not args.capture or args.verify,'Check captured windows against an existing image with --verify')
        check(args.capture or not (args.dark or args.bearing is not None),'Provide a capture with lighting conditions')
        check(args.verify or not args.out.exists(),'Please name a new output directory')
        meta=calibrate(args.board,args.pair,sample_msps=args.sample_msps,edge_ns=args.edge_ns,
                       reference_ppm=args.reference_ppm)
        with tempfile.TemporaryDirectory() as tmp:
            profile=make_profile(meta,tmp)
        if not args.verify:
            args.out.mkdir(parents=True,exist_ok=False)
            builder.build(args.deps.absolute(),args.out.absolute(),profile=profile)
        record=verify(args.out,profile)
        print(json.dumps({k:v for k,v in record.items() if k!='sources_lf'},indent=2))
        if args.arm:
            from check_swc_arm import run
            run(args.out/(builder.FIT_STEM+'.elf'),profile=profile)
        if args.capture:
            summary=read_run(args.capture,profile,bearing=args.bearing,dark=args.dark)
            print(json.dumps(summary,indent=2))
            check(not summary['optical_issues'],'Check optical issues before proceeding')
    except (ValueError, OSError, KeyError, csv.Error, subprocess.CalledProcessError) as error:
        p.error(str(error))


if __name__=='__main__':
    main()
