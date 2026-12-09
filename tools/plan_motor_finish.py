"""Keep the motor high-current copper out of the DRV8874 signal escapes."""

import argparse
import json
from math import dist
from pathlib import Path

from plan_body_interlock import BOTTOM, CLEARANCE, INNER, STEP, TOP, Board, End, length
from plan_head_analog_routes import pad_mask
from plan_motor_power_routes import mil, routing_board
from plan_motor_trunks import OUTPUTS, SIGNALS, terminal, trunk


class MotorBoard(Board):
    def __init__(self, snapshot):
        self.recent_vias = []
        super().__init__(snapshot)

    def via_geometry(self, point, net, diameter):
        super().via_geometry(point, net, diameter)
        if hasattr(self, 'cache'):
            self.recent_vias.append(('via', '', point, net, 0, ('OVAL', diameter, diameter)))

    def clear_cache(self):
        # All new vias are through-hole. Update only their mask instead of rescanning all pads.
        by_width = {}
        for (_, width), masks in self.cache.items():
            if width not in by_width:
                by_width[width] = pad_mask(self.recent_vias, 0, self.bounds, width, CLEARANCE, STEP)
            for net, cells in by_width[width].items():
                masks[net].update(cells)
        self.recent_vias.clear()

    def restore(self, checkpoint):
        self.cache.clear()
        self.recent_vias.clear()
        super().restore(checkpoint)


MOTOR1 = ('MOTOR1_L', 'MOTOR1_R')
ESCAPE_REFS = [f'{bridge}.{pin}' for bridge in ('U405', 'U406') for pin in range(1, 7)]
CONTROL_ORDER = (
    'FAULT_N', 'DRV_PWR_GOOD', 'DRV_3V3', 'ISENSE_L', 'ISENSE_R', 'SLEEP_L_N', 'SLEEP_R_N',
    'IN1_L', 'IN2_L', 'IN1_R', 'IN2_R',
    'PERMIT_L', 'PERMIT_R', 'DIR_L_N', 'DIR_R_N', 'PWM_L', 'PWM_R', 'DIR_L', 'DIR_R',
)


def move_existing_copper(snapshot, seed=None):
    data = json.loads(snapshot.read_text(encoding='utf-8-sig'))['value']
    traces, vias = data['traces'], data['vias']
    data['traces'] = [item for item in traces if item[0] not in SIGNALS and
                      not (item[0] in MOTOR1 and item[2] == BOTTOM and item[1] == 59)]
    data['vias'] = [item for item in vias if item[2] not in SIGNALS]
    removed = {'controlNets': list(SIGNALS), 'motorNets': list(MOTOR1),
               'tracks': len(traces) - len(data['traces']), 'vias': len(vias) - len(data['vias'])}
    if seed:
        data['traces'].extend([net, width, layer, [*points[0], 'L', *(c for p in points[1:] for c in p)]]
                              for net, layer, width, points in seed['tracks'])
        data['vias'].extend([x, y, net, diameter] for net, x, y, _, diameter in seed['vias'])
    return routing_board(data, {}, MotorBoard), removed


def reserve_fanout(board):
    escapes = [(ref, None, 4.32, 8, 18) for ref in ESCAPE_REFS]
    escapes.extend([('U401.3', None, -1.46, 12, 22), ('U404.8', None, -3.8, 8, 18),
                    ('U404.7', None, -3.8, 8, 18), ('U404.5', None, -3.8, 8, 18),
                    ('U403.9', None, .06, 12, 22), ('U403.5', None, -3.07, 12, 22),
                    ('U402.1', -15.73, None, 12, 22), ('U402.3', -15.40, None, 12, 22)])
    for ref, x, y, drill, diameter in escapes:
        node, net = board.parts[ref]
        via = (node.point[0] if x is None else mil(x), node.point[1] if y is None else mil(y))
        board.add_route([node.point, via], net, TOP, 7)
        board.new_vias.append([net, *via, drill, diameter])
        board.via_geometry(via, net, diameter)
        board.existing_vias.setdefault(net, []).append(End(ref + ' via', via, 12))
    board.clear_cache()


def motor_escapes(board):
    for net, _, load, _, sites in OUTPUTS[:2]:
        start = [tuple(map(mil, pair)) for pair in sites]
        end = terminal(board, load, net)
        distance, width = trunk(board, net, BOTTOM, start, [end], (59,))
        print(f'{net}: {distance:.1f} mm × {width:.2f} mm, bottom', flush=True)


def rail_tree(board, left_reference_port):
    net = 'DRV_3V3'
    pads = board.net_pads[net]
    groups = [[node] for node in pads]
    # Join the nearby capacitors on top and then connect each group through its easiest available escape.
    pairs = sorted(((a, b) for i, a in enumerate(pads) for b in pads[i+1:]), key=lambda pair: dist(pair[0].point, pair[1].point))
    for a, b in pairs:
        gap = dist(a.point, b.point)
        if gap > 130:
            break
        left = next(group for group in groups if a in group)
        right = next(group for group in groups if b in group)
        if left is right:
            continue
        path = board.find(a.point, b.point, net, TOP, 7, 65)
        if path and length(path) < gap * 1.75 + 12:
            board.add_route(path, net, TOP, 7)
            left.extend(right)
            groups.remove(right)

    ports = [list() for _ in groups]
    existing = board.existing_vias.get(net, [])
    origin = board.parts['U401.1'][0].point
    for group, available in zip(groups, ports):
        for node in sorted(group, key=lambda item: dist(item.point, origin)):
            for _, _, points in board.traces[TOP]:
                for a, b in ((points[0],points[-1]), (points[-1],points[0])):
                    if dist(node.point, a) < .12:
                        available.extend(via for via in existing if dist(via.point, b) < .12 and via not in available)
        if not available:
            for node in sorted(group, key=lambda item: dist(item.point, origin)):
                try:
                    available.append(board.fan_out(node, net, origin, 7))
                except RuntimeError:
                    continue
                break
        if not available:
            raise RuntimeError(f'No rail escape on any member: {[pad.name for pad in group]}')
        if any(node.name == 'U405.5' for node in group):
            available.append(End('U405.5 breakout', left_reference_port, 12))

    print('DRV_3V3 rail clusters:', [[p.name for p in group] for group in groups], flush=True)
    while len(ports) > 1:
        candidates = sorted(((i, j, a, b) for i, group in enumerate(ports) for j in range(i+1,len(ports))
                             for a in group for b in ports[j]), key=lambda p: dist(p[2].point,p[3].point))
        for i, j, a, b in candidates:
            for layer in (INNER, BOTTOM, TOP):
                path = board.find(a.point, b.point, net, layer, 8, 300)
                if path:
                    board.add_route(path, net, layer, 8)
                    break
            else:
                continue
            ports[i].extend(ports.pop(j))
            break
        else:
            for i, j, a, b in candidates:
                try:
                    board.bridge_layers(a.point, b.point, net, 8)
                except RuntimeError:
                    continue
                ports[i].extend(ports.pop(j))
                break
            else:
                raise RuntimeError(f'No rail trunk between remaining via clusters {ports}')


def left_reference_escape(seed, snapshot):
    data = json.loads(snapshot.read_text(encoding='utf-8-sig'))['value']
    bridge = next(part for part in data['pads'] if part['ref'] == 'U405')
    _, x, _, net, *_ = next(pad for pad in bridge['pads'] if pad[0] == '5')
    start, end = (x, mil(4.32)), (x, mil(-.50))
    if not any(via[:3] == [net, *start] for via in seed['vias']):
        raise ValueError('Left VREF escape via is missing')
    # This one short excursion avoids the output trunk and the fault/sense routing.
    seed['vias'].append([net, *end, 8, 18])
    plane, _ = move_existing_copper(snapshot, seed)
    plane.traces[INNER] = []  # Use the through-hole keepouts on the ground layer.
    path = plane.find(start, end, net, INNER, 7, 140)
    if not path or length(path) * .0254 > 8:
        raise RuntimeError('Left VREF needs a longer ground-layer crossing than allowed')
    seed['tracks'].append([net, 15, 7, path])
    return end


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--rail-seed', type=Path)
    args = parser.parse_args()
    if args.rail_seed:
        seed = json.loads(args.rail_seed.read_text(encoding='utf-8'))
        left_reference_port = left_reference_escape(seed, args.snapshot)
        board, _ = move_existing_copper(args.snapshot, seed)
        rail_tree(board, left_reference_port)
        seed['nets'].append('DRV_3V3')
        seed['vias'].extend(board.new_vias)
        seed['tracks'].extend(board.new_routes)
        seed['anchors'].extend([name, net, *node.point] for name, (node, net) in board.parts.items() if net == 'DRV_3V3')
        args.output.write_text(json.dumps(seed), encoding='utf-8')
        return
    board, removed = move_existing_copper(args.snapshot)
    reserve_fanout(board)
    motor_escapes(board)
    failures = []
    for net in CONTROL_ORDER:
        checkpoint = board.checkpoint()
        try:
            board.signal(net)
        except RuntimeError as error:
            board.restore(checkpoint)
            failures.append(net)
            print(f'{net}: {error}', flush=True)
    if failures:
        print(f'Open networks: {", ".join(failures)}', flush=True)
    nets = sorted(set(CONTROL_ORDER).difference(failures).union(MOTOR1))
    anchors = [[name, net, *node.point] for name, (node, net) in board.parts.items() if net in nets]
    args.output.write_text(json.dumps({'replace': removed, 'nets': nets, 'anchors': anchors,
                                      'vias': board.new_vias, 'tracks': board.new_routes}), encoding='utf-8')


if __name__ == '__main__':
    main()
