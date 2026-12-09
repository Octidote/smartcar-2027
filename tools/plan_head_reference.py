"""Route the buffered optical reference to each sector on the two-layer head PCB."""

import argparse
import json
from math import dist
from pathlib import Path

from plan_head_power_jumpers import group_sites, rail_groups, read_layout
from plan_head_sampling import mixed_route, top_route


REFERENCE = 'REF165'
SECTORS = [f'U{i}' for i in range(1, 9)]
FEEDS = [('C45', 'U1'), ('C45', 'U8'), *zip(SECTORS[:4], SECTORS[1:5]),
         ('U8', 'U7'), ('U7', 'U6')]


def length(routes):
    return sum(dist(a, b) for _, _, points, _ in routes for a, b in zip(points, points[1:]))


def wiring(snapshot, net, first, second, traces, vias):
    sites = sorted({(dist(a, b), a, b, through)
                    for a, _ in group_sites(first) for b, through in group_sites(second)})
    if not sites:
        return None
    for _, a, b, _ in sites[:4]:
        direct = top_route(snapshot, net, traces, vias, a, b)
        if direct and length(direct[0]) < 1.65 * sites[0][0]:
            return direct
    for _, a, b, through in sites[:4]:
        route = mixed_route(snapshot, net, a, b, (1, 2) if through else (1,), traces, vias)
        if route:
            return route
    return None


def plan_reference(snapshot, locals_only):
    pads, traces, vias = read_layout(snapshot)
    groups = rail_groups(pads, traces, vias, REFERENCE, False)
    expected = snapshot['powerRatlines'].get(REFERENCE, 0)
    if len(groups) != expected + 1:
        raise ValueError(f'{REFERENCE}: {len(groups)} copper groups and {expected} editor ratlines')

    def group_for(ref):
        return next(group for group in groups if any(target[0] == ref for target in group[0]))

    pairs = [(f'R{2 + 4 * i}', ref) for i, ref in enumerate(SECTORS)]
    if not locals_only:
        pairs.extend(FEEDS)
    blocks = []
    for a, b in pairs:
        first, second = group_for(a), group_for(b)
        if first is second:
            continue
        route = wiring(snapshot, REFERENCE, first, second, traces, vias)
        if not route:
            print(f'{a} to {b}: no verified geometry candidate')
            continue
        routes, holes = route
        blocks.append({'net': REFERENCE, 'routes': routes, 'vias': holes, 'join': 1, 'refs': [a, b]})
        traces.extend((name, width, layer, points) for name, width, points, layer in routes)
        vias.extend((x, y, REFERENCE, diameter) for x, y, _, diameter in holes)
        first[0].extend(second[0])
        first[0].extend((f'refVia{x}_{y}', '', 12, (x, y, 1, 0, diameter / 2, diameter / 2))
                        for x, y, _, diameter in holes)
        first[1].extend(second[1])
        first[1].extend(tuple(p) for _, _, points, layer in routes if layer == 1 for p in points)
        groups.remove(second)
        print(f'{a} to {b}: {length(routes) * 0.0254:.1f} mm, {len(holes)} vias', flush=True)
    return {'mode': 'reference', 'ratlineVerification': True, 'retryBatchSize': 2, 'blocks': blocks,
            'anchors': [[ref, number, net, *shape[:2]] for ref, number, net, _, shape in pads if net == REFERENCE]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--locals-only', action='store_true')
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    plan = plan_reference(snapshot, args.locals_only)
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
