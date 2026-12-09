"""Plan the short DRV8874 loops and PGND stitching from native pad geometry."""

import argparse
import json
from math import cos, radians, sin
from pathlib import Path

from plan_body_interlock import Board, TOP, length


def mil(mm):
    return round(4000 + mm / .0254, 2)


CAPS = {
    'C411': (-16.43, 11.85, 180), 'C416': (14.40, 11.87, 180),
    'C410': (-14.60, 10.67, 0), 'C415': (16.59, 10.74, 0),
}
BRIDGES = (
    ('U405', 'J404', 'C408', 'C409', 'C410', 'C411'),
    ('U406', 'J405', 'C413', 'C414', 'C415', 'C416'),
)


def snapshot(path, placement=CAPS):
    data = json.loads(path.read_text(encoding='utf-8-sig'))['value']
    return routing_board(data, placement)


def routing_board(data, placement, board_type=Board):
    parts = data['pads']
    for part in parts:
        if part['ref'] not in placement:
            continue
        new_x, new_y, angle = placement[part['ref']]
        turn = angle - part['angle']
        c, s = cos(radians(turn)), sin(radians(turn))
        for pad in part['pads']:
            dx, dy = pad[1] - part['x'], pad[2] - part['y']
            pad[1] = round(mil(new_x) + dx * c - dy * s, 2)
            pad[2] = round(mil(new_y) + dx * s + dy * c, 2)
            pad[4] += turn
    parts.append({'ref': 'Screw', 'pads': [
        [str(i), mil(x), mil(-15.5), '', 0, ['ELLIPSE', 232, 232], None, 12]
        for i, x in enumerate((-10, 10), start=1)
    ]})
    outline = [mil(-26), mil(-20), 'L', mil(26), mil(-20), mil(26), mil(20), mil(-26), mil(20), mil(-26), mil(-20)]
    return board_type({'parts': parts, 'polylines': [('', 6, 11, outline), *data['traces']],
                       'vias': [(*via, 0) for via in data['vias']]})


def connect(board, a, b, width, limit=130, max_mm=None):
    start, net = board.parts[a]
    end, other = board.parts[b]
    if net != other or not net:
        raise ValueError(f'Pad net mismatch: {a}, {b}')
    path = board.find(start.point, end.point, net, TOP, width, limit=limit)
    if not path or (max_mm and length(path) * .0254 > max_mm):
        raise RuntimeError(f'{net} {a} → {b}: {length(path) * .0254:.2f} mm' if path
                           else f'{net} {a} → {b}: no top-layer path')
    board.add_route(path, net, TOP, width)
    print(f'{net} {a} → {b}: {length(path) * .0254:.2f} mm', flush=True)


def local_power(board):
    for bridge, _, bulk, bypass, storage, flying in BRIDGES:
        for number, cap, limit in [(14, f'{flying}.2', 3.5), (13, f'{flying}.1', 3.5),
                                   (12, f'{storage}.1', 5.5), (11, f'{storage}.2', 5.5)]:
            connect(board, f'{bridge}.{number}', cap, 8, limit=80, max_mm=limit)
        for cap in (bypass, bulk):
            connect(board, f'{storage}.2', f'{cap}.1', 14, limit=140, max_mm=11)
    connect(board, 'J401.2', 'Q401.2', 65, max_mm=7)
    connect(board, 'Q401.1', 'D401.2', 10, max_mm=5)
    connect(board, 'D401.2', 'R401.1', 8, max_mm=12)


def stitch_ground(board):
    thermal = {'U401.9', *(f'{ref}.17' for ref, *_ in BRIDGES)}
    grounds = [node for node in board.net_pads['PGND'] if node.surface == TOP]
    for node in sorted(grounds, key=lambda item: (item.name not in thermal, item.name)):
        if node.name in thermal:
            # Keep the drills outside the solder lands. The top copper joins these vias to PowerPAD.
            x, y = node.point
            offsets = ((-88, -31), (-88, 0), (-88, 31), (88, -31), (88, 0), (88, 31))
            if node.name == 'U401.9':
                offsets = ((-58, -4), (57, 5))
            for dx, dy in offsets:
                point = (round(x + dx, 2), round(y + dy, 2))
                board.new_vias.append(['PGND', *point, 12, 24])
                board.via_geometry(point, 'PGND', 24)
                board.add_route([node.point, point], 'PGND', TOP, 19)
            board.clear_cache()
        else:
            destination = (node.point[0], node.point[1] + 25)
            board.fan_out(node, 'PGND', destination, 10)
    print(f'{len(grounds)} PGND pads, {len(board.new_vias)} ground vias', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    board = snapshot(args.snapshot)
    local_power(board)
    stitch_ground(board)
    anchors = [[name, net, *node.point] for name, (node, net) in board.parts.items() if net]
    args.output.write_text(json.dumps({'placement': [[ref, mil(x), mil(y), angle] for ref, (x, y, angle) in CAPS.items()],
                                      'anchors': anchors, 'vias': board.new_vias, 'tracks': board.new_routes}),
                           encoding='utf-8')


if __name__ == '__main__':
    main()
