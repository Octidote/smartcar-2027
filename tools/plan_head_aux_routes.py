"""Plan the reference buffer and battery monitor on the routed head PCB."""

import argparse
import json
from math import dist
from pathlib import Path

from plan_head_analog_routes import (TRACE_WIDTH, absolute, local, pad_mask,
                                    remove_collinear, search, trace_mask)


SPECS = [
    ('REFBUF', ['U9.1', 'U9.4', 'R35.1'], (-105, -115, 395, 360), 0),
    ('REFDIV', ['U9.3', 'C41.1', 'R33.2', 'R34.1'], (-105, -115, 495, 430), 0),
    ('REF165', ['R35.2', 'C42.1', 'C45.1'], (-105, -115, 580, 485), 16),
    ('BAT_SENSE', ['U200.4', 'C305.1', 'R302.2', 'R303.1'], (-823, -683, -324, -166), 0),
    ('BAT_1S', ['C301.1', 'R302.1'], (-575, -935, 488, -495), 0),
]


def auxiliary_plan(snapshot):
    pads = [(device['ref'], number, (x, y), net, rotation, shape)
            for device in snapshot['pads']
            for number, x, y, net, rotation, shape, _, layer in device['pads'] if layer in (1, 12)]
    terminals = {f'{ref}.{number}': (ref, number, point, net) for ref, number, point, net, _, _ in pads}
    for index, (x, y, net, diameter) in enumerate(snapshot['vias']):
        pads.append((f'via{index}', '', (x, y), net, 0, ('ELLIPSE', diameter, diameter)))

    existing = []
    for net, width, layer, path in snapshot['traces']:
        if layer == 1:
            coordinates = [v for v in path if isinstance(v, (int, float))]
            existing.append((net, width, list(zip(coordinates[::2], coordinates[1::2]))))
    plan = {'routes': [], 'anchors': [], 'expected': {}}
    for net, refs, bounds, residual in SPECS:
        selected = [terminals[ref] for ref in refs]
        if any(pad[3] != net for pad in selected):
            raise ValueError(f'PCB net mismatch: {net}')
        by_net = pad_mask(pads, 0, bounds)
        blocked = set().union(*(mask for other, mask in by_net.items() if other != net))
        blocked.update(trace_mask(existing + plan['routes'], net, 0))
        start, *targets = [local(pad[2], 0) for pad in selected]
        branches = []
        if net == 'BAT_SENSE':
            # Leave pin 4 perpendicular to its QFP row before joining the route grid.
            escape = (start[0], start[1] - 43)
            branches.append([net, TRACE_WIDTH, [absolute(start, 0), absolute(escape, 0)]])
            start = escape
        tree = {start}
        while targets:
            begin, end = min(((a, b) for a in tree for b in targets), key=lambda pair: dist(*pair))
            path = search(begin, end, bounds, blocked)
            if not path:
                break
            branches.append([net, TRACE_WIDTH, [absolute(point, 0) for point in remove_collinear(path)]])
            tree.update(path)
            targets.remove(end)
        if targets:
            print(f'{net}: keep the current PCB and revisit the placement')
            continue
        plan['routes'].extend(branches)
        plan['anchors'].extend([ref, number, name, *point] for ref, number, point, name in selected)
        plan['expected'][net] = residual
        print(f'{net}: {len(branches)} branches')
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    opts = parser.parse_args()
    snapshot = json.loads(opts.snapshot.read_text(encoding='utf-8-sig'))
    opts.output.write_text(json.dumps(auxiliary_plan(snapshot), separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
