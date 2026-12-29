"""Archive a compact summary of the five explicitly synthetic stationary runs."""
import argparse
import csv
import io
from pathlib import Path

from check_swc_ring import evaluate, fitted, GRID, FRONT, NAMES
from check_sweep_capture import check
from replay_swc_ring import CASES, GRID as SIM_GRID, NAMES as SIM_NAMES

SAVED=Path(__file__).resolve().parents[1]/'test/pcb2-swc-ring-arm.csv'


def verified_profile(folder):
    pairs=[(folder/f'{i}.csv',folder/f'{i}.bin') for i in range(3)]
    return fitted(argparse.Namespace(fitted=folder/'arm',pair=pairs,board='LAB-SYNTH',
                  sample_msps=50.,edge_ns=24.,reference_ppm=20.))


def render(directory):
    check(GRID+FRONT==SIM_GRID and NAMES==SIM_NAMES,'Position order')
    profile=verified_profile(directory/'artificial-clock')
    with (directory/'synthetic.csv').open(encoding='utf8',newline='') as f:
        evidence=list(csv.DictReader(f))
    check(len(evidence)==len(CASES)*len(NAMES),'Some original dumps were not replayed')
    table={(r['condition'],r['slot']):r for r in evidence}
    check(len(evidence)==len(table),'Duplicate replay index')
    out=io.StringIO()
    seen=set()
    writer=None
    for kind,(mount,ppm,shell,fit) in CASES.items():
        report=evaluate(directory/kind/'inputs.csv',mount=mount,front=True,board='LAB-SYNTH',
                        profile_crc=profile if fit else None)
        check(report['valid']==21 and report['condition']=='SYNTH-'+kind,'Incomplete replay')
        for name,q in zip(NAMES,report['rows'],strict=True):
            meta=table[kind,name]
            check(meta['synthetic']=='1' and int(meta['detected'])==q['hits'] and
                  meta['dump_sha256']==q['sha256'] and q['sha256'] not in seen,'Different or repeated capture')
            seen.add(q['sha256'])
            if kind=='afterfit':
                check(meta['adc_sha256']==table['beforefit',name]['adc_sha256'],'Mismatched input')
            if name=='dark':
                check(not q['hits'],'Unexpected dark response')
            row=dict(synthetic=1,condition=kind,kind=report['kind'],mount=mount,ppm=ppm,
                     geometry=int(shell),slot=name,angle=q['bearing_deg'],margin=q['reference_margin_deg'],
                     mask=meta['mask'],adc_sha256=meta['adc_sha256'],dump_sha256=meta['dump_sha256'])
            for key in ('hits','usable','longest_gap','longest_chain','first_chain_end','candidate_windows',
                        'clipped','interference','delay_ticks','median_error','p95','worst','worst_window'):
                value=q[key]
                row[key]=round(value,6) if isinstance(value,float) else value
            row['issues']='|'.join(q['issues'])
            if writer is None:
                writer=csv.DictWriter(out,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
        print(kind,'valid',report['valid'],'review',report['flagged'],'usable',sum(q['usable'] for q in report['rows']))
    return out.getvalue()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--write',action='store_true')
    args=parser.parse_args()
    data=render(args.directory)
    if args.write:
        SAVED.write_text(data,'utf8',newline='\n')
    else:
        check(SAVED.read_text('utf8')==data,'Compare with recorded replay')
