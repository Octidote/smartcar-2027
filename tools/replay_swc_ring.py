"""Generate independent, labelled stationary sensor cases with the linked M33 code.

All stimuli, including timing and interrupt latency, are synthetic. No device access.
Reused directions in the two paired comparisons receive the same phases and noise.
"""
import argparse
import csv
import hashlib
import json
from math import cos, radians, sin, tau
from pathlib import Path
import random
import struct

import build_sweep_continuous as builder
from check_fixed_head_yaw import rays
from check_sweep_capture import check
from check_swc_arm import Stream, blocks
from check_swc_capture import inspect

GRID = (None, *(i * 22.5 if i <= 8 else (i-16) * 22.5 for i in range(16)), -10., -5., 5., 10.)
NAMES = ('dark', *(f'a{i:02d}' for i in range(16)), 'm10', 'm05', 'p05', 'p10')
CASES = {
    'flat':        (0., 0, False, False),
    'shell0':      (0., 0, True, False),
    'shell225':    (-22.5, 0, True, False),
    'beforefit':   (0., 15000, False, False),
    'afterfit':    (0., 15000, False, True),
}
HEADER = ['condition','bearing_deg','capture','reference_margin_deg']


def shape(bearing, mount, shell, ray):
    if bearing is None:
        return 0, [0.] * 8
    angle = bearing - mount
    if shell:
        mask, _, _, gains = ray(300, angle)
        return mask,gains
    # Optimistic receiver response with neither PCB nor shell blocking the light.
    return 255, [32*max(0.,cos(radians(45*i-angle)))**1.3 for i in range(8)]


def waves(ppm, mask, gains, slot, window):
    rng = random.Random(6113700 + slot*256 + window)
    phase, background = tau*rng.random(),tau*rng.random()
    clock = 12e6*(1+ppm/1e6)
    amps = [(g if mask & (1<<ch) else 0.) for ch,g in enumerate(gains)]
    for j in range(600):
        pos = j%75
        first = (80*j+2*min(pos,75-pos))/clock
        for ch,amp in enumerate(amps):
            t = tau*(first+620e-9*ch)
            yield round(2048+amp*sin(40000*t+phase)+6*sin(10000*t+background)+rng.uniform(-.6,.6))


def run_one(image, condition, slot, profile, ray):
    mount,ppm,shell,_ = CASES[condition]
    mask,gains = shape(GRID[slot],mount,shell,ray)
    timer = random.Random(474001+slot+100*list(CASES).index(condition))
    h = hashlib.sha256()
    bench = Stream(image)
    for window in range(250):
        data = list(waves(ppm, mask, gains, slot, window))
        h.update(struct.pack('<4800H',*data))
        # Separate runs naturally differ in timing. Exercise this even in
        # total darkness, without modifying or re-signing a single dump byte.
        for buf in blocks(data):
            bench.irq(buf,copy=timer.randrange(450,550))
            code=bench.poll(decision=timer.randrange(6100,6800))
            check(code == 0, (bench.index, code))
    blob=bench.finish()
    info,_=inspect(blob, dark=slot==0,profile_crc=profile)
    # Rejected windows with an interference flag are evidence, even with
    # no 40 kHz source. Preserve and count them in both members of the pair.
    check(info['clipped']==0,'Stimulus must not clip')
    return blob, (hex(mask),h.hexdigest(),info['sha256'],info['hits'])


def replay(directory, labels, deps):
    directory.mkdir(parents=True,exist_ok=False)
    ray=rays()
    saved = builder.DEFAULT
    image=saved/(builder.STEM+'.elf')
    meta=builder.inspect()
    check(meta==json.loads((saved/(builder.STEM+'.json')).read_bytes()),'SWC1 image')
    if 'afterfit' in labels:
        from check_swf_arm import prepare
        fitted,crc=prepare(directory/'artificial-clock',15000,True,deps.absolute())
    with (directory/'synthetic.csv').open('x',encoding='utf8',newline='') as log:
        evidence=csv.writer(log,lineterminator='\n')
        evidence.writerow(['synthetic','condition','slot','mask','adc_sha256','dump_sha256','detected'])
        for condition in labels:
            dest=directory/condition
            dest.mkdir()
            mount,ppm,shell,fit = CASES[condition]
            stem=builder.FIT_STEM if fit else builder.STEM
            with (dest/'inputs.csv').open('x',encoding='utf8',newline='') as f:
                manifest=csv.writer(f,lineterminator='\n')
                manifest.writerow(HEADER)
                for slot,(name,angle) in enumerate(zip(NAMES,GRID,strict=True)):
                    binary,values=run_one(fitted if fit else image,condition,slot,crc if fit else None,ray)
                    (dest/(name+'.bin')).write_bytes(binary)
                    manifest.writerow(['SYNTH-'+condition,angle,name+'.bin',.5 if angle is not None else ''])
                    evidence.writerow([1,condition,name,*values])
                    log.flush()
                    print(condition,stem,mount,ppm,shell,name,values[-1],flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--case',choices=CASES,action='append')
    p.add_argument('--deps',type=Path,default=builder.BASE)
    a=p.parse_args()
    replay(a.out,a.case or list(CASES),a.deps)
