"""Route the head MCU's programming, serial and wireless adapter connectors."""

import argparse
import json
from pathlib import Path

from plan_head_power_jumpers import rail_groups, read_layout
from plan_head_reference import wiring
from plan_head_sampling import mixed_route, top_route


CONNECTIONS = {
    'USB_BIAS_OFF': [('U200', 'R204')],
    'HEAD_RST_N': [('U200', 'C208'), ('C208', 'R202'), ('R202', 'J202')],
    'SWDIO': [('U200', 'J202')],
    'SWCLK': [('U200', 'J202')],
    'HEAD_ISP_N': [('U200', 'R203'), ('R203', 'J202')],
    'UART_RX': [('U200', 'J202')],
    'UART_TX': [('U200', 'J202')],
}

RADIO_CONNECTIONS = {
    'RF_CS_N': [('U200', 'J203'), ('R205', 'J203')],
    'RF_SCK': [('U200', 'J203')],
    'RF_MOSI': [('U200', 'J203')],
    'RF_MISO': [('U200', 'J203')],
    'RF_IRQ': [('U200', 'J203')],
    'RF_GPIO': [('U200', 'J203')],
}


def trace_connection(snapshot, net, start, destination, source_ref, traces, vias, step, layer_costs):
    end, end_layer = destination
    layers = tuple(layer_costs) if end_layer == 12 else (end_layer,)
    prefer_inner = 16 in layer_costs
    if source_ref != 'U200':
        return (top_route(snapshot, net, traces, vias, start, end) or
                mixed_route(snapshot, net, start, end, layers, traces, vias, step=step, layer_costs=layer_costs))
    x, y = start
    dx, dy = x - 3507.87, y - 4000
    if abs(dx) > abs(dy):
        outward = (1 if dx > 0 else -1, 0)
    else:
        outward = (0, 1 if dy > 0 else -1)
    for escape in (43, -43, 48, -48):
        lead = (x + escape * outward[0], y + escape * outward[1])
        if not prefer_inner:
            routed = top_route(snapshot, net, traces, vias, start, end, lead)
            if routed:
                return routed
        candidate = mixed_route(snapshot, net, lead, end, layers, traces, vias,
                                step=step, layer_costs=layer_costs)
        if candidate:
            return [[net, 8, [start, lead], 1], *candidate[0]], candidate[1]
    return None


def plan_interface(snapshot, requested, connections, mode, step):
    pads, traces, vias = read_layout(snapshot)
    layer_costs = {1: 1.08, 2: 1.23, 16: 1} if ['GND', 15] in snapshot['zones'] else {1: 1, 2: 1.03}
    plan = {'mode': mode, 'ratlineVerification': True, 'retryIndividually': True, 'anchors': [], 'blocks': []}
    for net in requested:
        groups = rail_groups(pads, traces, vias, net, False)
        expected = snapshot['powerRatlines'].get(net, 0)
        if len(groups) != expected + 1:
            raise ValueError(f'{net}: {len(groups)} copper groups and {expected} editor ratlines')
        anchors = [(ref, pin, layer, shape) for ref, pin, name, layer, shape in pads if name == net]
        terminals = {ref: (shape[:2], layer) for ref, _, layer, shape in anchors}

        def group_for(ref):
            return next(group for group in groups if any(target[0] == ref for target in group[0]))

        before = len(plan['blocks'])
        for a, b in connections[net]:
            first, second = group_for(a), group_for(b)
            if first is second:
                continue
            routed = trace_connection(snapshot, net, terminals[a][0], terminals[b], a, traces, vias, step, layer_costs)
            if not routed and a != 'U200':
                routed = wiring(snapshot, net, first, second, traces, vias)
            if not routed:
                print(f'{net}: no candidate for {a} to {b}', flush=True)
                continue
            routes, holes = routed
            first[0].extend(second[0])
            first[1].extend(second[1])
            first[1].extend(tuple(point) for _, _, points, layer in routes if layer == 1 for point in points)
            groups.remove(second)
            traces.extend((name, width, layer, points) for name, width, points, layer in routes)
            vias.extend((x, y, net, diameter) for x, y, _, diameter in holes)
            plan['blocks'].append({'net': net, 'routes': routes, 'vias': holes, 'join': 1, 'refs': [a, b]})
            print(f'{net}: {a} to {b}, {len(holes)} vias', flush=True)
        if before != len(plan['blocks']):
            plan['anchors'].extend([ref, pin, net, *shape[:2]] for ref, pin, _, shape in anchors)
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--radio', action='store_true')
    parser.add_argument('--nets', nargs='+', choices=(*CONNECTIONS, *RADIO_CONNECTIONS))
    parser.add_argument('--step', type=float, choices=(2.5, 5), default=5)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    connections = RADIO_CONNECTIONS if args.radio else CONNECTIONS
    requested = args.nets or list(connections)
    if any(net not in connections for net in requested):
        parser.error('Requested net does not belong to the selected connector')
    plan = plan_interface(snapshot, requested, connections, 'radio' if args.radio else 'debug', args.step)
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
