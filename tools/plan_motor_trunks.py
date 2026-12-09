"""Route the four motor outputs and the protected battery bus on PCB3."""

import argparse
import json
from math import dist
from pathlib import Path

from plan_body_interlock import BOTTOM, INNER, TOP, length
from plan_motor_power_routes import mil, snapshot


def xy(point):
    return tuple(map(mil, point))


def stitch(board, net, points):
    sites = [xy(point) for point in points]
    for x, y in sites:
        board.new_vias.append([net, x, y, 12, 24])
        board.via_geometry((x, y), net, 24)
    board.clear_cache()
    return sites


def link(board, net, layer, start, end, width, margin=210):
    path = board.find(start, end, net, layer, width, margin)
    if not path:
        raise RuntimeError(f'No {width} mil route for {net} on layer {layer}: {start} to {end}')
    board.add_route(path, net, layer, width)
    return length(path) * .0254


def trunk(board, net, layer, starts, ends, widths):
    pairs = sorted(((a, b) for a in starts for b in ends), key=lambda p: dist(*p))
    for width in widths:
        for a, b in pairs:
            path = board.find(a, b, net, layer, width, 260)
            if path and length(path) < 1.8 * dist(a, b) + 55:
                board.add_route(path, net, layer, width)
                return length(path) * .0254, width * .0254
    raise RuntimeError(f'No full-width trunk for {net} on layer {layer}: {starts} to {ends}')


def terminal(board, name, net):
    node, observed = board.parts[name]
    if observed != net:
        raise ValueError(f'{name}: expected {net}, got {observed}')
    return node.point


OUTPUTS = (
    ('MOTOR1_L', 'U405.8', 'J404.1', [(-13.26, 2.10), (-13.75, 1.61)],
     [(-14.05, 1.31), (-14.86, .50), (-15.61, .50)]),
    ('MOTOR1_R', 'U406.8', 'J405.1', [(17.77, 2.02), (17.87, 1.72)],
     [(18.12, 1.45), (18.12, .61), (17.37, -.14)]),
    ('MOTOR2_L', 'U405.10', 'J404.2', [(-13.88, 7.68), (-12.77, 7.68)],
     [(-12.38, 7.68), (-11.64, 7.68), (-11.64, 6.90)]),
    ('MOTOR2_R', 'U406.10', 'J405.2', [(17.12, 7.68), (18.25, 7.68)],
     [(18.70, 7.68), (19.45, 7.68), (19.45, 6.89)]),
)


def motor_outputs(board):
    for net, source, load, escape, via_points in (*OUTPUTS[2:], *OUTPUTS[:2]):
        vias = stitch(board, net, via_points)
        pin = terminal(board, source, net)
        narrow = [pin, *map(xy, escape)]
        board.add_route(narrow, net, TOP, 12)
        board.add_route([narrow[-1], vias[0]], net, TOP, 26)
        board.add_route(vias, net, TOP, 31)
        board.add_route(vias, net, BOTTOM, 35)
        end = terminal(board, load, net)
        distance, width = trunk(board, net, BOTTOM, vias, [end], (59, 50, 43))
        print(f'{net}: {distance:.1f} mm × {width:.2f} mm, {length(narrow) * .0254:.1f} mm pin escape, 3 vias', flush=True)


BUS = 'DRV_VM'
BUS_LANDINGS = (
    ('Q401.3', [(3.63, 4.10), (4.40, 4.10), (5.17, 4.10)], 30),
    ('C401.1', [(-3.43, 1.98), (-2.67, 1.98), (-1.91, 1.98)], 34),
    ('D402.1', [(-5.45, 8.09), (-6.23, 8.09)], 33),
    ('C410.2', [(-12.56, 11.53), (-13.32, 11.53), (-13.32, 12.34)], 22),
    ('C415.2', [(17.11, 11.85), (17.11, 12.62), (17.11, 13.39)], 24),
)

SIGNALS = (
    'DRV_3V3', 'ISENSE_L', 'ISENSE_R', 'SLEEP_L_N', 'SLEEP_R_N', 'FAULT_N',
    'DRV_PWR_GOOD', 'PERMIT_L', 'PERMIT_R', 'IN1_L', 'IN2_L', 'IN1_R', 'IN2_R',
    'DIR_L_N', 'DIR_R_N', 'PWM_L', 'PWM_R', 'DIR_L', 'DIR_R',
)


def protected_bus(board):
    landings = {}
    for name, positions, width in BUS_LANDINGS:
        vias = stitch(board, BUS, positions)
        pad = terminal(board, name, BUS)
        board.add_route([pad, *vias], BUS, TOP, width)
        board.add_route(vias, BUS, INNER, 80)
        landings[name] = vias
    segments = (
        ('Q401.3', 'C401.1', 140), ('Q401.3', 'C415.2', 104),
        ('C401.1', 'D402.1', 104), ('D402.1', 'C410.2', 104),
    )
    for root, target, width in segments:
        distance, used = trunk(board, BUS, INNER, landings[root], landings[target], (width, 96, 80, 68, 58))
        print(f'{BUS} {root} to {target}: {distance:.1f} mm × {used:.2f} mm', flush=True)
    for a, b, width in [('D401.1', 'D402.1', 16), ('U401.8', 'Q401.3', 20),
                        ('C402.1', 'U401.8', 18), ('C402.1', 'U401.5', 12)]:
        link(board, BUS, TOP, terminal(board, a, BUS), terminal(board, b, BUS), width)


def control_signals(board):
    for net in SIGNALS:
        checkpoint = board.checkpoint()
        try:
            board.signal(net)
        except RuntimeError as error:
            board.restore(checkpoint)
            print(f'{net}: {error}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    tasks = {'outputs': motor_outputs, 'bus': protected_bus, 'control': control_signals}
    parser.add_argument('--phase', required=True, choices=tasks)
    args = parser.parse_args()
    board = snapshot(args.snapshot, placement={})
    tasks[args.phase](board)
    nets = sorted({route[0] for route in board.new_routes})
    anchors = [[name, net, *node.point] for name, (node, net) in board.parts.items() if net in nets]
    args.output.write_text(json.dumps({'nets': nets, 'anchors': anchors, 'vias': board.new_vias,
                                      'tracks': board.new_routes}), encoding='utf-8')


if __name__ == '__main__':
    main()
