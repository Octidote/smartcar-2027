"""Build the stationary worksheet from verified release metadata and synthetic summaries."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import re
import zlib

from check_swc_ring import GRID, FRONT, NAMES
from check_sweep_capture import coefficients
import build_sweep_continuous as builder

ROOT=Path(__file__).resolve().parents[1]
TOOLS=ROOT/'tools'
INPUT=ROOT/'test/pcb2-swc-ring-arm.csv'
PAGE=ROOT/'firmware/八路方位记录.html'
PLAN=ROOT/'test/实验记录/连续采样方位_空表.csv'
EXAMPLES=['flat','shell0','shell225','beforefit','afterfit']


def load_examples(rows):
    result={}
    used=set()
    for group in EXAMPLES:
        data=[v for v in rows if v['condition']==group]
        if len(data)!=21:
            raise ValueError(group)
        items=[]
        for r,slot,angle in zip(data,NAMES,GRID+FRONT,strict=True):
            def number(key):
                return float(r[key]) if r[key] else None
            if (r['synthetic']!='1' or slot!=r['slot'] or number('angle')!=angle or
                r['dump_sha256'] in used or not re.fullmatch('[0-9a-f]{64}',r['dump_sha256'])):
                raise ValueError(slot)
            used.add(r['dump_sha256'])
            item={key:number(key) for key in ('hits','usable','longest_gap','longest_chain',
              'first_chain_end','candidate_windows','clipped','interference','delay_ticks','median_error',
              'p95','worst','worst_window')}
            item.update(bearing_deg=angle,reference_margin_deg=number('margin'),
                        issues=r['issues'].split('|') if r['issues'] else [])
            items.append(item)
        result[group]=dict(condition='SYNTH-'+group,kind=data[0]['kind'],board='LAB-SYNTH',
                           mount_deg=float(data[0]['mount']),valid=len(items),rows=items,
                           flagged=sum(bool(q['issues']) for q in items))
    if len(used)!=len(rows):
        raise ValueError('Unexpected example')
    return result


def build():
    base=builder.DEFAULT/builder.STEM
    info=json.loads(base.with_suffix('.json').read_bytes())
    if (info['image_sha256']!=sha256(base.with_suffix('.bin').read_bytes()).hexdigest() or
        info['swd']['bytes']!=5096 or info['sources_lf']!=builder.hashes(False)):
        raise ValueError('SWC1 release drift')
    with INPUT.open(encoding='utf8',newline='') as f:
        samples=load_examples(list(csv.DictReader(f)))
    data=dict(crc=zlib.crc32(coefficients()),samples=samples)
    page=(TOOLS/'swc_ring.html.in').read_text('utf8')
    style=(TOOLS/'head_balance.html.in').read_text('utf8').split('<style>')[1].split('</style>')[0]
    for key,body in [('DATA',json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':'))),
                     ('STYLE',style),('CORE',(TOOLS/'swc_ring.js').read_text('utf8')),
                     ('UI',(TOOLS/'swc_ring_ui.js').read_text('utf8'))]:
        tag='@@'+key+'@@'
        if page.count(tag)!=1 or '</script' in body.lower() or '</style' in body.lower():
            raise ValueError(tag)
        page=page.replace(tag,body)
    plan=['condition,bearing_deg,capture,reference_margin_deg']
    for name,angle in zip(NAMES,GRID+FRONT,strict=True):
        value='' if angle is None else f'{angle:g}'
        plan.append(f',{value},{name}.bin,')
    return {PAGE:page.encode('utf8'),PLAN:('\n'.join(plan)+'\n').encode('utf-8-sig')}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check',action='store_true')
    opts=p.parse_args()
    for path,raw in build().items():
        if opts.check:
            if raw!=path.read_bytes():
                p.error('Rebuild '+path.name)
        else:
            path.write_bytes(raw)
        print(path.name,len(raw))
