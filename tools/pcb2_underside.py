"""Recover PCB2 under-board features from the pinned, ordered fabrication file."""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from math import dist, isclose
from pathlib import Path
from zipfile import ZipFile

from build_pcb2_bench import OUT, ORIGINAL, ROOT, board_data, require
from verify_pcb_manufacturing import read_round_drills

TARGET = ROOT / 'hardware/结构/固定头横梁试样/板底焊点.json'


def read_pads():
    data = (OUT / 'PCB2.zip').read_bytes()
    require(sha256(data).hexdigest() == ORIGINAL, 'Check local prototype revision')
    with ZipFile(BytesIO(data)) as z:
        raw = z.read('FlyingProbeTesting.json')
        drills = read_round_drills(z.read('Drill_PTH_Through.DRL'), True)
        mount = read_round_drills(z.read('Drill_NPTH_Through.DRL'), False)
    for name in ('wide', 'extra'):
        with ZipFile(OUT.parent / '光窗对照试样' / (name+'-review.zip')) as z:
            require(z.read('FlyingProbeTesting.json') == raw, name+' pads differ')
            require(drills == read_round_drills(z.read('Drill_PTH_Through.DRL'), True) and
                    mount == read_round_drills(z.read('Drill_NPTH_Through.DRL'), False), name+' holes differ')
    d = json.loads(raw)
    require(d['lengthUnit'] == 'mil', 'Unexpected units')
    pins = {}
    for row in d['pins']['rows']:
        require(row[2:] == pins.setdefault(row[1], row[2:]), 'Mismatched duplicate')
    require(len(pins) == 389 and len(mount) == 4, 'Assembly revision')
    board = board_data()
    result = {}
    groups = {}
    for n, (x, y, face, style, net, _, shape, w, h, bore, _, degrees) in pins.items():
        if face == 'T' and style == 'SMD':
            continue
        key = n.split('_')[0]
        require((shape in ('R', 'C') and degrees % 90 == 0 and
                 (key.startswith('J') and style == 'DIP' or key == 'R206' and face == 'B')), n)
        if degrees % 180:
            w, h = h, w
        u, v = [round(a*.0254-101.6, 5) for a in (x, y)]
        if bore:
            require(any(dist((u+101.6,v+101.6), xy)<.002 and abs(mm-bore*.0254)<.002
                        for xy,mm in drills.items()), n+' not in drill file')
        w, h = round(w*.0254,4), round(h*.0254,4)
        if shape == 'C':
            require(isclose(w,h), n)
        result[n] = dict(x=u, y=v, shape=shape, w=w, h=h)
        groups[key] = groups.get(key, 0)+1
    require(groups == {'J1':10,'J201':2,'J202':10,'J203':10,'J301':2,'R206':2}, 'Check all pin tails')
    return {'source':ORIGINAL, 'probe':sha256(raw).hexdigest(), 'pins':result, 'mounts':board['mounts']}


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true')
    table = json.dumps(read_pads(), ensure_ascii=False, indent=2)+'\n'
    if parser.parse_args().write:
        TARGET.write_text(table, encoding='utf-8', newline='\n')
    require(TARGET.read_text(encoding='utf-8') == table, 'Board underside export is stale')
    print('PCB2: 3 identical drill sets and probe lists, 389 unique pins, 34 PTH joints and R206.')
