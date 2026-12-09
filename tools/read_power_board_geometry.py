"""Extract PCB3 mounting features from the EasyEDA Pro portable project."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

from export_first_article_bom import load_documents


PCB_ID = 'e9be92e510ca103f'
CONNECTORS = {'J401', 'J402', 'J403', 'J404', 'J405', 'J406'}


def read_geometry(export):
    documents = load_documents(export, board_records=('PAD', 'POLY'))
    pcb = documents[('PCB', PCB_ID)]
    if pcb[('META', 'META')]['title'] != 'PCB3':
        raise ValueError('The expected power board was not found')

    outlines = [event['path'] for (kind, _), event in pcb.items() if kind == 'POLY' and event['layerId'] == 11]
    if len(outlines) != 1 or any(isinstance(token, str) and token != 'L' for token in outlines[0]):
        raise ValueError('Power board outline changed')
    outline = [token for token in outlines[0] if type(token) in (int, float)]
    points = list(zip(outline[::2], outline[1::2], strict=True))
    unique = set(points)
    xs, ys = map(sorted, (set(outline[::2]), set(outline[1::2])))
    if len(points) != 5 or len(unique) != 4 or len(xs) != 2 or len(ys) != 2 or points[0] != points[-1]:
        raise ValueError('The expected closed rectangular board outline was not found')
    cx, cy = (xs[0] + xs[1]) / 2, (ys[0] + ys[1]) / 2

    def mm(mil):
        return round(mil * 0.0254, 3)

    outline_mm = [[mm(x - cx), mm(y - cy)] for x, y in points]
    mounting = {}
    for (kind, _), pad in pcb.items():
        if kind == 'PAD' and pad.get('num') in ('MH1', 'MH2'):
            hole = pad['hole']
            if pad.get('plated') is not False or hole['holeType'] != 'ROUND' or hole['width'] != hole['height']:
                raise ValueError('Expected a round non-plated power-board mounting hole')
            mounting[pad['num']] = [mm(pad['centerX'] - cx), mm(pad['centerY'] - cy), mm(hole['width'])]
    if set(mounting) != {'MH1', 'MH2'}:
        raise ValueError('Power board mounting holes missing')

    attributes = defaultdict(dict)
    for (kind, _), event in pcb.items():
        if kind == 'ATTR':
            attributes[event['parentId']][event['key']] = event['value']
    hardware = {}
    for (kind, identifier), component in pcb.items():
        if kind != 'COMPONENT':
            continue
        info = attributes[identifier]
        ref = info.get('Designator')
        if ref not in CONNECTORS | {'C401'}:
            continue
        if component['layerId'] != 1:
            raise ValueError(f'{ref} was moved to the other side')
        device = documents[('DEVICE', info['Device'])][('META', 'META')]['attributes']
        hardware[ref] = [mm(component['x'] - cx), mm(component['y'] - cy), component['angle'], device['Supplier Part']]
    if set(hardware) != CONNECTORS | {'C401'}:
        raise ValueError('Connector or DC link component is missing')
    return {'pcb_id': PCB_ID, 'size_mm': [mm(xs[1] - xs[0]), mm(ys[1] - ys[0])], 'outline_mm': outline_mm,
            'mounting_npth_mm': mounting, 'major_components': hardware}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('export', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = read_geometry(args.export)
    args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
