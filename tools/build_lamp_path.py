"""Build the standalone, local side-view measurement page."""
import argparse
import json
from pathlib import Path

from build_balance_page import build as balance_page
from check_head_balance import OUTPUT

HERE = Path(__file__).resolve().parent
DIR = HERE.parent/'hardware/结构'
TARGET = DIR/'过灯侧拍.html'


def extract(path, start, end):
    s=path.read_text('utf8')
    if s.count(start)!=1:
        raise ValueError(f'Expected one {start} in {path}')
    return s.split(start,1)[1].split(end,1)[0]


def render():
    balance_page()  # reject a stale geometry or mass record
    view=extract(DIR/'PCB2倾角试样/侧拍取点.html','<script id="geometry">','</script>')
    style=extract(HERE/'head_balance.html.in','<style>','</style>')
    model=json.loads(OUTPUT.read_bytes())
    parts={'GEOM':view,'STYLE':style,'MODEL':json.dumps(model,ensure_ascii=False,separators=(',',':'))}
    for k,file in [('BALANCE','head_balance'),('GAP','pcb2_gap'),('EDGE','lamp_outline'),('TRACE','lamp_path'),('UI','lamp_path_ui')]:
        parts[k]=(HERE/(file+'.js')).read_text('utf8')
    s=(HERE/'lamp_path.html.in').read_text('utf8')
    for key,code in parts.items():
        name='@@'+key+'@@'
        if s.count(name)!=1 or '</script' in code.lower() or '</style' in code.lower():
            raise ValueError(name)
        s=s.replace(name,code)
    return s.encode('utf8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    blob=render()
    if args.check:
        if TARGET.read_bytes()!=blob:
            parser.error('Regenerate the side-view page')
    else:
        TARGET.write_bytes(blob)
    print(TARGET.name,len(blob))
