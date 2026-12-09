"""Plan local decoupling and top-layer power distribution for the head PCB."""

import argparse
import json
from math import dist
from pathlib import Path

from plan_head_analog_routes import absolute, local, pad_mask, remove_collinear, search, trace_mask
from plan_head_ground import MOUNTS


RAILS = ('V3V3_D', 'V3V3_A')
ROOTS = {'V3V3_D': 'R301.2', 'V3V3_A': 'R201.2'}
LOCAL = {
    'V3V3_D': [('U200.13', 'C201.1'), ('U200.29', 'C202.1'), ('U200.48', 'C203.1', 'C205.1'),
               ('U200.60', 'C204.1'), ('J203.1', 'C209.1')],
    'V3V3_A': [('U200.12', 'C206.1', 'C207.1'), ('U9.5', 'C43.1', 'C44.1', 'R33.1')]
              + [(f'U{i + 1}.5', f'C{5 + 5 * i}.1', f'D{i + 1}.2') for i in range(8)],
}
BOARD = (-1475, -1475, 1475, 1475)


def board_snapshot(data):
    pads = [(device['ref'], number, (x, y), net, rotation, shape)
            for device in data['pads']
            for number, x, y, net, rotation, shape, _, layer in device['pads'] if layer in (1, 12)]
    by_ref = {f'{ref}.{pin}': (ref, pin, xy, net) for ref, pin, xy, net, _, _ in pads}
    for i, (x, y, net, diameter) in enumerate(data['vias']):
        pads.append((f'via{i}', '', (x, y), net, 0, ('ELLIPSE', diameter, diameter)))
    for i, point in enumerate(MOUNTS):
        pads.append((f'MH{i}', '', point, None, 0, ('ELLIPSE', 232, 232)))
    traces = []
    for net, width, layer, path in data['traces']:
        if layer == 1:
            coords = [value for value in path if isinstance(value, (int, float))]
            traces.append((net, width, list(zip(coords[::2], coords[1::2]))))
    return pads, by_ref, traces


def nearby_bounds(a, b, margin):
    return tuple(max(BOARD[i], min(a[i], b[i]) - margin) for i in range(2)) + tuple(
        min(BOARD[i + 2], max(a[i], b[i]) + margin) for i in range(2))


def escape(point, mask):
    x, y = point
    # The QFP ring may need an exact perpendicular escape before entering the 5 mil grid.
    if abs(x - (3507.87 - 4000)) < 236 and abs(y) < 236:
        axis = 0 if abs(x - (3507.87 - 4000)) > abs(y) else 1
        offset = x - (3507.87 - 4000) if axis == 0 else y
        if abs(offset) > 215:
            direction = 1 if offset > 0 else -1
            for step in (37, -37, 48, -48):
                end = list(point)
                end[axis] += direction * step
                if all((round((x + (end[0] - x) * i / 12) / 2.5),
                        round((y + (end[1] - y) * i / 12) / 2.5)) not in mask for i in range(1, 13)):
                    yield tuple(end)


def plan_power(data, route_rails, full):
    pads, by_ref, traces = board_snapshot(data)
    result = {'blocks': [], 'anchors': []}
    for net in route_rails:
        rail_refs = {ref for ref, pad in by_ref.items() if pad[3] == net}
        route_blocks = result['blocks']
        pads_by_width = {width: pad_mask(pads, 0, BOARD, width, 6.75) for width in (8, 12, 16)}
        blocked_cache = {}

        def blocked(width):
            if width not in blocked_cache:
                mask = set().union(*(cells for name, cells in pads_by_width[width].items() if name != net))
                mask.update(trace_mask(traces, net, 0, width, 6.75))
                blocked_cache[width] = mask
            return blocked_cache[width]

        def pair(start, end, widths):
            for width in widths:
                obstacle = blocked(width)
                for margin in (45, 130, 280):
                    for a in (start, *escape(start, obstacle)):
                        for b in (end, *escape(end, obstacle)):
                            path = search(a, b, nearby_bounds(a, b, margin), obstacle, 1468)
                            if path:
                                route = remove_collinear([start, *path, end])
                                return [net, width, [absolute(p, 0) for p in route]], set(path)
            return None

        components = []
        for refs in LOCAL[net]:
            anchor, *ends = refs
            if any(ref not in rail_refs for ref in refs):
                raise ValueError(f'{net} decoupling pin mismatch {refs}')
            start = local(by_ref[anchor][2], 0)
            sites = {start}
            attached = {anchor}
            routes = []
            for ref in ends:
                target = local(by_ref[ref][2], 0)
                # Go from the nearest already-connected point, including intermediate trunk points.
                for candidate in sorted(sites, key=lambda point: dist(point, target))[:3]:
                    route = pair(candidate, target, (8,))
                    if route:
                        trace, path = route
                        routes.append(trace)
                        sites.update(path)
                        attached.add(ref)
                        break
            if routes:
                route_blocks.append({'net': net, 'routes': routes, 'join': len(attached) - 1, 'refs': sorted(attached)})
                components.append((attached, sites))
                rail_refs.difference_update(attached)
        if full:
            for ref in sorted(rail_refs):
                components.append(({ref}, {local(by_ref[ref][2], 0)}))
            root = next(i for i, (refs, _) in enumerate(components) if ROOTS[net] in refs)
            root_refs, tree = components.pop(root)
            while components:
                choices = []
                for i, (refs, sites) in enumerate(components):
                    a, b = min(((a, b) for a in tree for b in sites), key=lambda points: dist(*points))
                    choices.append((dist(a, b), i, a, b))
                for _, i, a, b in sorted(choices):
                    route = pair(a, b, (16, 12, 8))
                    if route:
                        refs, joined = components.pop(i)
                        trace, points = route
                        route_blocks.append({'net': net, 'routes': [trace], 'join': 1, 'refs': sorted(root_refs | refs)})
                        root_refs.update(refs)
                        tree.update(joined | points)
                        break
                else:
                    print(f'{net} still inaccessible: {sorted(ref for refs, _ in components for ref in refs)}')
                    break
        traces.extend(tuple(route) for group in route_blocks if group['net'] == net for route in group['routes'])
    keys = set(ref for group in result['blocks'] for ref in group['refs'])
    result['anchors'] = [[ref, pin, net, *xy] for key, (ref, pin, xy, net) in by_ref.items() if key in keys]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--rail', choices=RAILS, action='append')
    parser.add_argument('--local-only', action='store_true')
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    plan = plan_power(snapshot, args.rail or RAILS, not args.local_only)
    print({rail: sum(group['join'] for group in plan['blocks'] if group['net'] == rail) for rail in RAILS})
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
