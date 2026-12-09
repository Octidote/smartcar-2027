"""Connect the optional J1 monitor pins to nearby routed ADC copper."""

import argparse
import json
from math import dist
from pathlib import Path

from plan_head_power_jumpers import read_layout
from plan_head_sampling import mixed_route, top_route


def closest_point(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared if length_squared else 0
    fraction = max(0, min(1, fraction))
    return start[0] + fraction * dx, start[1] + fraction * dy


def plan_testpoints(snapshot):
    pads, traces, vias = read_layout(snapshot)
    plan = {'mode': 'sampling', 'ratlineVerification': True, 'anchors': [], 'blocks': []}
    layer_costs = {1: 1.08, 2: 1.25, 16: 1} if ['GND', 15] in snapshot['zones'] else {1: 1, 2: 1.04}
    for channel in range(8):
        net = f'ADC{channel}'
        open_count = snapshot['powerRatlines'].get(net, 0)
        if not open_count:
            continue
        if open_count != 1:
            raise ValueError(f'{net} already has an unconnected measurement path')
        source = next(shape[:2] for ref, _, name, _, shape in pads if ref == 'J1' and name == net)
        taps = set()
        for name, _, layer, nodes in traces:
            if name == net and layer in layer_costs:
                taps.update((closest_point(source, a, b), layer) for a, b in zip(nodes, nodes[1:]))
        options = sorted(taps, key=lambda tap: (dist(source, tap[0]), tap[1], tap[0]))[:4]
        candidate = None
        for target, layer in options:
            if layer == 1 and dist(source, target) < 100:
                candidate = top_route(snapshot, net, traces, vias, source, target, step=2.5)
                if candidate:
                    break
            for entry in ([16, 1, 2] if 16 in layer_costs else [1, 2]):
                candidate = mixed_route(snapshot, net, source, target, (layer,), traces, vias,
                                        start_layer=entry, step=2.5, margin=160, layer_costs=layer_costs)
                if candidate:
                    break
            if candidate:
                break
        if not candidate:
            print(f'{net}: no short monitor route', flush=True)
            continue
        routes, holes = candidate
        plan['anchors'].extend([ref, pin, net, *shape[:2]] for ref, pin, name, _, shape in pads if name == net)
        plan['blocks'].append({'net': net, 'join': 1, 'routes': routes, 'vias': holes})
        traces.extend((net, width, layer, points) for _, width, points, layer in routes)
        vias.extend((x, y, net, diameter) for x, y, _, diameter in holes)
        length = sum(dist(a, b) for _, _, points, _ in routes for a, b in zip(points, points[1:]))
        print(f'{net}: monitor stub {length * 0.0254:.1f} mm, {len(holes)} vias', flush=True)
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    plan = plan_testpoints(snapshot)
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
