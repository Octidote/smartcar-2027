"""Route the two-layer encoder adapter from its placed EasyEDA pad snapshot."""

import argparse
import json
from math import dist
from pathlib import Path

import plan_body_interlock as routing
from plan_body_interlock import BOTTOM, TOP, Board, length


def plan(snapshot):
    routing.LAYERS = (TOP, BOTTOM)
    board = Board(snapshot)
    ground = 'GND'
    vias = {}

    def route(a, b, net, width, nearby=False):
        path = board.find(a.point, b.point, net, TOP, width, limit=120 if nearby else 420)
        limit = 190 if nearby else dist(a.point, b.point) * 1.6 + 90
        if path and length(path) <= limit:
            board.add_route(path, net, TOP, width)
            return
        for origin, target in ((a, b), (b, a)):
            if origin.name not in vias:
                vias[origin.name] = board.fan_out(origin, net, target.point, width)
        board.interconnect(vias[a.name].point, vias[b.name].point, net, width, (BOTTOM, TOP))

    def connect(a, b, width, nearby=False):
        first, net = board.parts[a]
        second, other = board.parts[b]
        if not net or net != other:
            raise ValueError(f'Pad net mismatch: {a}, {b}')
        route(first, second, net, width, nearby)

    for index, side in enumerate(('L', 'R')):
        u = 501 + index
        r = 501 + index * 6
        c = 501 + index * 3
        connect(f'U{u}.5', f'C{c+2}.1', 8, nearby=True)
        for phase, ri, ci, ui, uo in (('A', r, c, 1, 6), ('B', r+1, c+1, 3, 4)):
            connect(f'U{u}.{ui}', f'C{ci}.1', 8, nearby=True)
            connect(f'C{ci}.1', f'R{ri+2}.1', 8, nearby=True)
            connect(f'C{ci}.1', f'R{ri}.2', 8, nearby=True)
            connect(f'U{u}.{uo}', f'R{ri+4}.1', 8, nearby=True)
            assert board.parts[f'C{ci}.1'][1] == side + '_' + phase + '_RC'

    for node in sorted(board.net_pads[ground], key=lambda p: (not p.name.startswith('U'), p.name)):
        if node.surface == TOP:
            board.fan_out(node, ground, node.point, 9)

    for host, source in ((4, 505), (6, 506), (7, 511), (9, 512)):
        connect(f'R{source}.2', f'J503.{host}', 8)
    for ref, r in ((501, 501), (502, 507)):
        connect(f'J{ref}.3', f'R{r}.1', 8)
        connect(f'J{ref}.4', f'R{r+1}.1', 8)
    connect('J503.2', 'C507.1', 12)
    connect('J503.3', 'C508.1', 12)
    connect('J501.2', 'C507.1', 12)
    connect('J502.2', 'C507.1', 12)
    connect('C503.1', 'C508.1', 10)
    connect('C506.1', 'C508.1', 10)

    return {'pcb': snapshot['pcb'], 'tracks': board.new_routes, 'vias': board.new_vias,
            'anchors': [[name, net, *end.point] for name, (end, net) in board.parts.items() if net]}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('snapshot', type=Path)
    cli.add_argument('output', type=Path)
    args = cli.parse_args()
    result = plan(json.loads(args.snapshot.read_text(encoding='utf-8-sig'))['value'])
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(f"{len(result['tracks'])} traces, {len(result['vias'])} vias")


if __name__ == '__main__':
    main()
