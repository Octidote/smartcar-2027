"""Stationary 16-angle screening of the actual 5096-byte SWC1 / SWF1 dumps.

A result describes only recorded optical decisions. No timing, link or drive approval.
"""
from argparse import ArgumentParser
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile

from calibrate_head_bench import percentile
from check_head_bearing import MIN_QUALITY, LOCK_FRAMES, LOCK_MAX_CHANGE_CDEG
from check_swc_capture import META, ROW, SIZE, inspect
from check_sweep_capture import check

HEADER = ('condition','bearing_deg','capture','reference_margin_deg')
GRID = (None, *(i*22.5 if i<=8 else (i-16)*22.5 for i in range(16)))
FRONT = (-10., -5., 5., 10.)
NAMES = ('dark', *(f'a{i:02d}' for i in range(16)), 'm10', 'm05', 'p05', 'p10')
POLICY = dict(min_fraction=.98,max_gap=10, p95=6.,worst=12.,quality=MIN_QUALITY,
              lock=LOCK_FRAMES,change_cdeg=LOCK_MAX_CHANGE_CDEG)
F32 = struct.Struct('<f')


def f32(n):
    return F32.unpack(F32.pack(n))[0]


RAD_SCALE = f32(18000./f32(math.pi))


def wire_fields(radians, directionality):
    """Match the float and lroundf steps in head/observation_link.c."""
    check(directionality<=1.,'Directionality out of wire range')
    value=f32(radians*RAD_SCALE)
    check(abs(value)<=18000.5,'Bearing out of wire range')
    angle=min(18000,math.floor(abs(value)+.5))*(-1 if value<0 else 1)
    quality=max(1,math.floor(f32(100*directionality)+.5))
    return angle,quality


def wrap(angle):
    return (angle+180.)%360.-180.


def rate(dump, expected, margin, mount, profile_crc=None):
    dark = expected is None
    check((dark and margin is None) or (not dark and math.isfinite(expected) and
        margin is not None and 0<margin<11.25),'Bad reference margin')
    check(math.isfinite(mount) and -180<=mount<=180,'Mount must be in [-180,180]')
    report,rows = inspect(dump, dark=dark, bearing=None if dark else wrap(expected-mount),
                          profile_crc=profile_crc)
    errors,absolute=[],[]
    run=gap=longest=longest_gap=qualified=acquired=0
    last=first=None
    worst_window=max_abs=None
    segment=None
    for row,raw in zip(rows, ROW.iter_unpack(dump[META.size:]),strict=True):
        index=row['window']
        angle,quality=wire_fields(raw[4],raw[6]) if row['detected'] else (None,0)
        if quality < MIN_QUALITY:
            gap+=1
            if gap>longest_gap:
                longest_gap=gap
                segment=[index-gap+1,index]
            run=0
            last=None
            continue
        qualified+=1
        gap=0
        delta=None if last is None else abs((angle-last+18000)%36000-18000)
        run=run+1 if last is not None and delta<=LOCK_MAX_CHANGE_CDEG else 1
        last=angle
        longest=max(run,longest)
        if run>=LOCK_FRAMES:
            acquired+=1
            if first is None:
                first=index
        if not dark:
            err=wrap(angle/100+mount-expected)
            errors.append(err)
            worst=min(180.,abs(err)+margin)
            if max_abs is None or worst>max_abs+1e-10:
                max_abs=worst
                worst_window=index
            absolute.append(worst)
    p95=percentile(absolute,.95) if absolute else None
    peak=max_abs
    issues=[]
    if report['clipped']:
        issues.append('clipped')
    if dark:
        if report['hits']:
            issues.append('dark_detection')
        if longest>=LOCK_FRAMES:
            issues.append('false_chain')
    else:
        if qualified<250*POLICY['min_fraction']:
            issues.append('low_detection')
        if longest_gap>POLICY['max_gap']:
            issues.append('long_gap')
        if first is None:
            issues.append('no_chain')
        if p95 is not None and p95>POLICY['p95']+1e-9:
            issues.append('p95')
        if peak is not None and peak>POLICY['worst']+1e-9:
            issues.append('peak')
        if 'angle outside the expected sector' in report['optical_issues']:
            issues.append('sector')
    return dict(sha256=report['sha256'],windows=250,hits=report['hits'],usable=qualified,
        longest_gap=None if dark else longest_gap, gap_windows=None if dark else segment,
        longest_chain=longest,first_chain_end=first,candidate_windows=acquired,
        clipped=report['clipped'],interference=report['interference'],delay_ticks=report['max_edge_to_result_ticks'],
        median_error=percentile(errors,.5) if errors else None, p95=p95, worst=peak,
        worst_window=worst_window, issues=issues)


def plan(path):
    check(path.stat().st_size<=64000,'Manifest is too large')
    conditions=set()
    sources=set()
    records={}
    with path.open(encoding='utf-8-sig',newline='') as stream:
        reader=csv.reader(stream,strict=True)
        check(tuple(next(reader,()))==HEADER,'Use '+','.join(HEADER))
        for i,line in enumerate(reader,2):
            label=f'Row {i}: '
            check(len(line)==4,label+'expected four fields')
            condition,field,name,uncertainty=(x.strip() for x in line)
            check(0<len(condition)<=100 and not re.search(r'[\x00-\x1f]',condition),label+'condition')
            conditions.add(condition)
            check(re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,78}\.bin',name,re.I|re.ASCII) and
                  name.casefold() not in sources,label+'use a distinct local binary filename')
            sources.add(name.casefold())
            if field:
                check(re.fullmatch(r'[+-]?\d{1,3}(?:\.\d{1,6})?',field),label+'angle')
                angle=float(field)
                check(-360<=angle<=360,label+'expected -360 to 360 degrees')
                angle=wrap(angle)
                if angle==-180:
                    angle=180.
                check(angle in GRID+FRONT and
                      re.fullmatch(r'(?:\d{1,2}(?:\.\d{0,6})?|\.\d{1,6})',uncertainty) and
                      0<float(uncertainty)<11.25,label+'angle or combined reference margin')
                margin=float(uncertainty)
            else:
                check(not uncertainty,label+'empty reference fields required for dark')
                angle=margin=None
            check(angle not in records,label+'duplicate angle or light-off')
            records[angle]=(name,margin)
    check(len(conditions)==1,'Use one fixed condition in this file')
    return conditions.pop(),records

def evaluate(manifest, *, mount=0., front=False, profile_crc=None, board=None):
    check(math.isfinite(mount) and -180<=mount<=180,'Provide a measured mounting angle')
    condition,records=plan(manifest)
    needs_front=front or bool(set(FRONT)&records.keys())
    rows=[]
    seen={}
    for angle in GRID+(FRONT if needs_front else ()):
        item={'bearing_deg':angle,'capture':None,'reference_margin_deg':None}
        rows.append(item)
        if angle not in records:
            item['problem']='Missing manifest entry'
            continue
        name,margin=records[angle]
        item.update(capture=name,reference_margin_deg=margin)
        file=manifest.parent/name
        try:
            check(file.is_file() and file.resolve().parent==manifest.resolve().parent and
                  file.stat().st_size==SIZE,'Need a 5096-byte regular file next to the manifest')
            with file.open('rb') as stream:
                data=stream.read(SIZE+1)
            digest=sha256(data).hexdigest()
            if digest in seen:
                other=seen[digest]
                other['problem']='Reused dump bytes'
                raise ValueError('Reused dump bytes')
            seen[digest]=item
            item.update(rate(data,angle,margin,mount,profile_crc))
        except (ValueError,OSError) as e:
            item['problem']=str(e) if isinstance(e,ValueError) else 'Cannot open dump'
    good=[q for q in rows if 'problem' not in q]
    failures=[q for q in good if q['issues']]
    verdict='incomplete' if len(good)!=len(rows) else 'review' if failures else 'within_targets'
    return dict(schema='wzu-swc-ring-1',condition=condition,board=board,
                kind='SWF1' if profile_crc is not None else 'SWC1',profile_crc=profile_crc,
                mount_deg=mount,include_front=needs_front,policy=POLICY,rows=rows,
                valid=len(good),flagged=len(failures),status=verdict,
                radio_verified=False,clock_verified=False,power_approved=False)


def fitted(args):
    if args.fitted is None:
        check(not args.pair and args.sample_msps is None and args.edge_ns is None and
              args.reference_ppm is None,'Provide --fitted with the original evidence')
        return None
    check(args.board and args.pair and args.sample_msps and args.edge_ns and args.reference_ppm,
          'Provide --board, --pair three times and the original CLK1 settings')
    import fit_sweep_board as fit
    meta=fit.calibrate(args.board,args.pair,sample_msps=args.sample_msps,edge_ns=args.edge_ns,
                       reference_ppm=args.reference_ppm)
    with tempfile.TemporaryDirectory() as tmp:
        profile=fit.make_profile(meta,tmp)
    fit.verify(args.fitted,profile)
    return profile['metadata']['profile_crc']


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument('manifest',type=Path)
    p.add_argument('--mount-deg',type=float,required=True,
                   help='Measured D1 relative to the body forward axis, positive towards D2')
    p.add_argument('--front',action='store_true',help='Require the four extra angles near the forward axis')
    p.add_argument('--out',type=Path)
    p.add_argument('--board',required=True)
    p.add_argument('--fitted',type=Path,help='SWF1 output to verify with the original calibration pairs')
    p.add_argument('--pair',type=Path,nargs=2,action='append',metavar=('CSV','CLK1_DUMP'))
    for field in ['sample-msps','edge-ns','reference-ppm']:
        p.add_argument('--'+field,type=float)
    args=p.parse_args()
    try:
        check(re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{1,31}',args.board),'Board ID, e.g. PCB2-01')
        result=evaluate(args.manifest,mount=args.mount_deg,front=args.front,
                        profile_crc=fitted(args),board=args.board)
        output=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n'
        if args.out:
            with args.out.open('x',encoding='utf8',newline='\n') as f:
                f.write(output)
            print(result['status'],result['valid'],'valid,',result['flagged'],'flagged')
        else:
            print(output,end='')
        return {'within_targets':0,'review':1,'incomplete':2}[result['status']]
    except (ValueError,OSError,csv.Error,ImportError,struct.error,subprocess.CalledProcessError) as exc:
        p.error(str(exc))


if __name__=='__main__':
    raise SystemExit(main())
