"""Pack the 2D head force model and offline record worksheet."""
import argparse
from hashlib import sha256
from pathlib import Path
import json

from check_head_balance import LEDGER, OUTPUT

DIR = Path(__file__).resolve().parent
PAGE = DIR.parent/'hardware/结构/磁力与轮压.html'


def build():
    m=json.loads(OUTPUT.read_bytes())
    if m['ledger_sha256']!=sha256(LEDGER.read_bytes()).hexdigest():
        raise ValueError('Update the model after the mass ledger')
    drive=PAGE.parent/'传动后移试样/后移复核.json'
    if m['drive']['sha256']!=sha256(drive.read_bytes()).hexdigest():
        raise ValueError('Update the model after the transmission study')
    page=(DIR/'head_balance.html.in').read_text('utf8')
    specs={'MODEL':json.dumps(m,ensure_ascii=False,separators=(',',':')),
           'LOGIC':(DIR/'head_balance.js').read_text('utf8'),
           'UI':(DIR/'head_balance_ui.js').read_text('utf8')}
    for k,v in specs.items():
        placeholder='@@'+k+'@@'
        if page.count(placeholder)!=1 or '</script' in v.lower():
            raise ValueError(k)
        page=page.replace(placeholder,v)
    return page.encode('utf8')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check',action='store_true')
    opts=p.parse_args()
    blob=build()
    if opts.check:
        if PAGE.read_bytes()!=blob:
            raise ValueError('Stale worksheet')
    else:
        PAGE.write_bytes(blob)
    print(PAGE.name,sha256(blob).hexdigest()[:12])
