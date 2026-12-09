"""Plan PCB1 interlock wiring from a fresh EasyEDA Pro coordinate snapshot.

Use only the outer surfaces and Inner2 for traces. Inner1 stays a ground plane.
Plans are checked in the editor before they are saved.
"""
import argparse
from dataclasses import dataclass
from heapq import heappop, heappush
import json
from math import ceil, dist, floor, sqrt
from pathlib import Path

from plan_head_analog_routes import (
    MOVES, absolute, grid_points_for_pad, local, pad_mask, rasterize, remove_collinear, search,
    segment_distance_sq, trace_mask,
)


TOP, BOTTOM, INNER = 1, 2, 16
LAYERS = (TOP, INNER, BOTTOM)
STEP, CLEARANCE = 4, 7.5
GROUND, RAIL = 'GND', 'P3V3_IMU'
SIGNALS = (
    'WDT_CWD', 'HW_CLR_N', 'ARMED_Q', 'FAULT_N', 'SAFE_LOOP_OK',
    'CTRL_HEARTBEAT', 'ARM_CLK', 'ARM_D', 'ARM_RAW', 'REQ_ARMED', 'DRIVE_EN', 'RUN_REQ',
    'DRIVE_EN_L', 'DRIVE_EN_R', 'START_PERMIT', 'STOP_LOOP_SUPPLY', 'ARM_SWITCH_SUPPLY',
)
FANOUT_GUIDES_MM = {
    'U103.1': (2.64, -17.14), 'U103.2': (1.22, -14.96),
    'U103.3': (.50, -13.92), 'U103.4': (1.22, -13.41), 'U103.5': (.48, -12.72),
    'U104.5': (-.67, -14.98), 'U104.6': (.27, -15.45),
    'U102.6': (21.24, 5.65),
}


@dataclass(frozen=True)
class End:
    name: str
    point: tuple
    surface: int


def coordinates(source):
    numbers = [a for a in source if isinstance(a, (int, float))]
    return list(zip(numbers[::2], numbers[1::2]))


def pad_geometry(pad, ref):
    pin, x, y, net, rotation, shape, _, layer = pad
    terminal = End(f'{ref}.{pin}', (x, y), layer)
    if shape[0] == 'POLYGON':
        xs, ys = zip(*coordinates(shape[1]))
        x, y = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        shape = ['RECT', max(xs) - min(xs), max(ys) - min(ys)]
        rotation = 0
    elif shape[0] == 'ELLIPSE' and shape[1] == shape[2]:
        shape = ['OVAL', shape[1], shape[2]]
    return terminal, (ref, pin, (x, y), net or '', rotation or 0, shape)


def board_limits(outline):
    half = STEP / 2
    boundary = [local(point, 0) for point in coordinates(outline)]
    left, right = min(x for x, _ in boundary), max(x for x, _ in boundary)
    low, high = min(y for _, y in boundary), max(y for _, y in boundary)
    edges = list(zip(boundary, boundary[1:]))
    outside = set()
    for row in range(floor(low / half), ceil(high / half) + 1):
        y = row * half
        crossings = sorted(a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])
                           for a, b in edges if (a[1] > y) != (b[1] > y))
        for col in range(floor(left / half), ceil(right / half) + 1):
            if all(not lo < col * half < hi for lo, hi in zip(crossings[::2], crossings[1::2])):
                outside.add((col, row))

    def keep_clear(clearance):
        result = outside.copy()
        for a, b in edges:
            xs, ys = sorted([a[0], b[0]]), sorted([a[1], b[1]])
            limits = (xs[0] - clearance, ys[0] - clearance, xs[1] + clearance, ys[1] + clearance)
            rasterize(result, half, limits, lambda p: segment_distance_sq(p, a, b) <= clearance ** 2)
        return result

    return (left, low, right, high), keep_clear(16.5), keep_clear(21), keep_clear(27)


class Board:
    def __init__(self, snapshot):
        self.parts = {}
        self.net_pads = {}
        self.pads = {layer: [] for layer in LAYERS}
        self.traces = {layer: [] for layer in LAYERS}
        outline = next(path for _, _, layer, path in snapshot['polylines'] if layer == 11)
        self.bounds, self.edge, self.wide_edge, self.via_edge = board_limits(outline)
        for part in snapshot['parts']:
            ref = part['ref']
            for pin in part['pads']:
                terminal, geometry = pad_geometry(pin, ref)
                self.parts[terminal.name] = (terminal, geometry[3])
                self.net_pads.setdefault(geometry[3], []).append(terminal)
                for layer in (LAYERS if terminal.surface == 12 else (terminal.surface,)):
                    self.pads[layer].append(geometry)
        for net, width, layer, source in snapshot['polylines']:
            if net and layer in LAYERS:
                self.traces[layer].append((net, width, coordinates(source)))
        self.existing_vias = {}
        for x, y, net, diameter, _ in snapshot['vias']:
            self.via_geometry((x, y), net, diameter)
            self.existing_vias.setdefault(net, []).append(End('existing via', (x, y), 12))
        self.new_vias = []
        self.new_routes = []
        self.cache = {}

    def via_geometry(self, point, net, diameter):
        for layer in LAYERS:
            self.pads[layer].append(('via', '', point, net, 0, ('OVAL', diameter, diameter)))

    def clear_cache(self):
        self.cache.clear()

    def checkpoint(self):
        return (len(self.new_routes), len(self.new_vias),
                [(layer, len(self.traces[layer]), len(self.pads[layer])) for layer in LAYERS])

    def restore(self, checkpoint):
        routes, vias, layers = checkpoint
        del self.new_routes[routes:]
        del self.new_vias[vias:]
        for layer, traces, pads in layers:
            del self.traces[layer][traces:]
            del self.pads[layer][pads:]
        self.clear_cache()

    def masks(self, layer, width):
        key = layer, width
        if key not in self.cache:
            self.cache[key] = pad_mask(
                self.pads[layer], 0, self.bounds, trace_width=width, clearance=CLEARANCE, step=STEP)
        return self.cache[key]

    def find(self, a, b, net, layer, width, limit=180):
        a, b = local(a, 0), local(b, 0)
        extent = (
            max(self.bounds[0], min(a[0], b[0]) - limit),
            max(self.bounds[1], min(a[1], b[1]) - limit),
            min(self.bounds[2], max(a[0], b[0]) + limit),
            min(self.bounds[3], max(a[1], b[1]) + limit),
        )
        edge = self.wide_edge if width > 8 else self.edge
        blocked = edge.union(*(mask for other, mask in self.masks(layer, width).items() if other != net))
        blocked.update(trace_mask(self.traces[layer], net, 0, trace_width=width, clearance=CLEARANCE,
                                  step=STEP, limits=extent))
        path = search(a, b, extent, blocked, step=STEP)
        if path:
            return [absolute(point, 0) for point in remove_collinear(path)]
        return None

    def add_route(self, path, net, layer, width):
        self.traces[layer].append((net, width, path))
        self.new_routes.append([net, layer, width, path])

    def fan_out(self, terminal, net, direction, width, shared=()):
        if terminal.surface == 12:
            return terminal
        for trace_net, _, points in self.traces[TOP]:
            if trace_net != net:
                continue
            for a, b in ((points[0], points[-1]), (points[-1], points[0])):
                if dist(a, terminal.point) <= .12:
                    via = next((v for v in self.existing_vias.get(net, ()) if dist(v.point, b) <= .12), None)
                    if via:
                        return via
        for via in sorted(shared, key=lambda node: dist(node.point, terminal.point)):
            if dist(via.point, terminal.point) > 72:
                break
            path = self.find(terminal.point, via.point, net, TOP, width, limit=60)
            if path and length(path) < 86:
                self.add_route(path, net, TOP, width)
                return via
        sizes = [(12, 24)] if net in (GROUND, RAIL) else [(12, 24), (12, 22)]
        for drill, diameter in sizes:
            escape = self.place_escape(terminal, net, direction, width, drill, diameter)
            if escape:
                return escape
        raise RuntimeError(f'No legal fan-out: {terminal.name} on {net}')

    def place_escape(self, terminal, net, direction, width, drill, diameter):
        blocked = self.via_edge.copy()
        for layer in LAYERS:
            for mask in self.masks(layer, diameter).values():
                blocked.update(mask)
            p = local(terminal.point, 0)
            limits = (p[0] - 120, p[1] - 120, p[0] + 120, p[1] + 120)
            blocked.update(trace_mask(self.traces[layer], net, 0, trace_width=diameter, clearance=CLEARANCE,
                                      step=STEP, limits=limits))
        p = local(terminal.point, 0)
        dest = local(direction, 0)
        offset = min(1, 30 / max(dist(p, dest), 0.1))
        preferred = (p[0] + (dest[0] - p[0]) * offset, p[1] + (dest[1] - p[1]) * offset)
        reserved = FANOUT_GUIDES_MM.get(terminal.name)
        path = None
        if reserved:
            target = tuple(round(mm / .0254 / STEP) * STEP for mm in reserved)
            if tuple(round(2 * a / STEP) for a in target) not in blocked:
                path = self.find(terminal.point, tuple(absolute(target, 0)), net, TOP, width, limit=67)
        if not path:
            path = self.escape_search(p, preferred, net, width, blocked)
        if not path:
            return None
        world = tuple(path[-1])
        self.add_route(path, net, TOP, width)
        self.new_vias.append([net, *world, drill, diameter])
        self.via_geometry(world, net, diameter)
        self.clear_cache()
        return End(f'{terminal.name} via', world, 12)

    def escape_search(self, start, preferred, net, width, via_blocked):
        radius = 118
        limits = (start[0] - radius, start[1] - radius, start[0] + radius, start[1] + radius)
        blocked = self.edge.union(*(mask for other, mask in self.masks(TOP, width).items() if other != net))
        blocked.update(trace_mask(self.traces[TOP], net, 0, trace_width=width,
                                  clearance=CLEARANCE, step=STEP, limits=limits))
        scores, parent, incoming, queue = {}, {}, {}, []
        for node in grid_points_for_pad(start, blocked, STEP):
            cost = dist((node[0] * STEP, node[1] * STEP), start)
            scores[node] = cost
            heappush(queue, (cost, cost, node))
        while queue:
            _, cost, node = heappop(queue)
            if cost != scores[node]:
                continue
            x, y = node
            if (2 * x, 2 * y) not in via_blocked:
                path = [(x * STEP, y * STEP)]
                while node in parent:
                    node = parent[node]
                    path.append((node[0] * STEP, node[1] * STEP))
                return [absolute(p, 0) for p in remove_collinear([start, *reversed(path)])]
            for heading, (dx, dy) in enumerate(MOVES):
                nx, ny = x + dx, y + dy
                end = nx * STEP, ny * STEP
                if dist(start, end) > radius or (2 * nx, 2 * ny) in blocked or (x + nx, y + ny) in blocked:
                    continue
                candidate = nx, ny
                g = cost + STEP * (sqrt(2) if dx and dy else 1)
                g += 1.6 if node in incoming and incoming[node] != heading else 0
                if g >= scores.get(candidate, float('inf')):
                    continue
                scores[candidate] = g
                incoming[candidate] = heading
                parent[candidate] = node
                heappush(queue, (g + .23 * dist(end, preferred), g, candidate))
        return None

    def interconnect(self, a, b, net, width, layers):
        alternatives = []
        for rank, layer in enumerate(layers):
            for limit in (110, 290, 465):
                path = self.find(a, b, net, layer, width, limit)
                if path:
                    alternatives.append((length(path) + rank * 15, layer, path))
                    break
        if not alternatives:
            raise RuntimeError(f'No legal trunk: {net} {a} → {b}')
        _, layer, path = min(alternatives)
        self.add_route(path, net, layer, width)

    def bridge_layers(self, a, b, net, width):
        start, end = local(a, 0), local(b, 0)
        limits = (
            max(self.bounds[0], min(start[0], end[0]) - 350),
            max(self.bounds[1], min(start[1], end[1]) - 350),
            min(self.bounds[2], max(start[0], end[0]) + 350),
            min(self.bounds[3], max(start[1], end[1]) + 350),
        )
        blocked = {}
        via_blocked = self.via_edge.copy()
        for layer in LAYERS:
            blocked[layer] = self.edge.union(*(mask for other, mask in self.masks(layer, width).items()
                                              if other != net))
            blocked[layer].update(trace_mask(self.traces[layer], net, 0, trace_width=width,
                                             clearance=CLEARANCE, step=STEP, limits=limits))
            via_blocked.update(*(mask for mask in self.masks(layer, 24).values()))
            via_blocked.update(trace_mask(self.traces[layer], net, 0, trace_width=24,
                                          clearance=CLEARANCE, step=STEP, limits=limits))

        goals = {layer: set(grid_points_for_pad(end, blocked[layer], STEP)) for layer in LAYERS}
        scores, parents, queue = {}, {}, []
        for layer in LAYERS:
            for x, y in grid_points_for_pad(start, blocked[layer], STEP):
                node = layer, x, y
                point = x * STEP, y * STEP
                cost = dist(point, start)
                scores[node] = cost
                heappush(queue, (cost + dist(point, end), cost, node))
        while queue:
            _, cost, node = heappop(queue)
            if cost != scores[node]:
                continue
            layer, x, y = node
            if (x, y) in goals[layer]:
                self.add_layer_bridge(node, parents, start, end, net, width)
                return

            options = []
            for dx, dy in MOVES:
                nx, ny = x + dx, y + dy
                if (limits[0] <= nx * STEP <= limits[2] and limits[1] <= ny * STEP <= limits[3] and
                        (2 * nx, 2 * ny) not in blocked[layer] and (x + nx, y + ny) not in blocked[layer]):
                    options.append(((layer, nx, ny), STEP * (sqrt(2) if dx and dy else 1)))
            if (2 * x, 2 * y) not in via_blocked:
                options.extend(((other, x, y), 128) for other in LAYERS if other != layer)
            for candidate, extra in options:
                g = cost + extra
                if g < scores.get(candidate, float('inf')):
                    scores[candidate] = g
                    parents[candidate] = node
                    _, nx, ny = candidate
                    heappush(queue, (g + dist((nx * STEP, ny * STEP), end), g, candidate))
        raise RuntimeError(f'No allowed copper path on any layer: {net}')

    def add_layer_bridge(self, node, parents, start, end, net, width):
        reverse = [node]
        while node in parents:
            node = parents[node]
            reverse.append(node)
        layer = node[0]
        path = [start]
        for next_layer, x, y in reversed(reverse):
            point = x * STEP, y * STEP
            path.append(point)
            if next_layer != layer:
                self.add_route([absolute(p, 0) for p in remove_collinear(path)], net, layer, width)
                via = tuple(absolute(point, 0))
                self.new_vias.append([net, *via, 12, 24])
                self.via_geometry(via, net, 24)
                layer, path = next_layer, [point]
        path.append(end)
        self.add_route([absolute(p, 0) for p in remove_collinear(path)], net, layer, width)
        self.clear_cache()

    def connectors(self, net):
        return [t for t in self.net_pads[net] if t.surface == 12]

    def ground(self):
        ground_ends = self.connectors(GROUND) + self.existing_vias[GROUND]
        pads = [node for node in self.net_pads[GROUND] if board_interlock(node)
                and node.surface == TOP and node.name != 'U102.9']
        pads.sort(key=lambda node: (node.name != 'C104.2', node.point[1]))
        for pad in pads:
            via = self.fan_out(pad, GROUND, pad.point, 8, ground_ends)
            ground_ends.append(via)
        print(f'{GROUND}: {len(pads)} interlock pads, continuous return on Inner1', flush=True)

    def rail(self):
        source = min(self.existing_vias[RAIL], key=lambda end: dist(end.point, (3777.56, 3579.53)))
        nodes = [node for node in self.net_pads[RAIL] if board_interlock(node)]
        contacts = self.connectors(RAIL)
        for pad in (node for node in nodes if node.surface == TOP):
            via = self.fan_out(pad, RAIL, source.point, 7.6, contacts)
            if via not in contacts:
                contacts.append(via)
        grow_tree(self, RAIL, [source], contacts, 15, (INNER,))
        print(f'{RAIL}: {len(nodes)} interlock pads connected to the regulator rail', flush=True)

    def signal(self, net):
        pads = self.net_pads[net]
        if len(pads) < 2:
            raise RuntimeError(f'Missing terminal: {net}')
        groups = [[pad] for pad in pads]
        for a, b in sorted(((a, b) for i, a in enumerate(pads) for b in pads[i + 1:]),
                           key=lambda pair: dist(pair[0].point, pair[1].point)):
            first = next(group for group in groups if a in group)
            second = next(group for group in groups if b in group)
            if first is second or (dist(a.point, b.point) > 165 and net != 'WDT_CWD'):
                continue
            path = self.find(a.point, b.point, net, TOP, 7, limit=78)
            if path and (length(path) < 1.7 * dist(a.point, b.point) + 18 or net == 'WDT_CWD'):
                self.add_route(path, net, TOP, 7)
                first.extend(second)
                groups.remove(second)
        if len(groups) == 1:
            print(f'{net}: {len(pads)} pads on top layer', flush=True)
            return
        escaped = {}
        while len(groups) > 1:
            a, b, first, second = min(
                ((a, b, group, other) for i, group in enumerate(groups) for other in groups[i + 1:]
                 for a in group for b in other),
                key=lambda pair: dist(pair[0].point, pair[1].point) -
                38 * ((pair[0] in escaped or pair[0].surface == 12) + (pair[1] in escaped or pair[1].surface == 12)))
            if a not in escaped:
                escaped[a] = self.fan_out(a, net, b.point, 7)
            if b not in escaped:
                escaped[b] = self.fan_out(b, net, a.point, 7)
            try:
                self.interconnect(escaped[a].point, escaped[b].point, net, 8, (INNER, BOTTOM, TOP))
            except RuntimeError:
                self.bridge_layers(escaped[a].point, escaped[b].point, net, 8)
            first.extend(second)
            groups.remove(second)
        print(f'{net}: {len(pads)} pads', flush=True)


def board_interlock(node):
    ref = node.name.partition('.')[0]
    return len(ref) >= 4 and ref[-3:].isdigit() and 101 <= int(ref[-3:]) <= 199


def length(path):
    return sum(dist(a, b) for a, b in zip(path, path[1:]))


def grow_tree(board, net, tree, targets, width, layers):
    pending = targets.copy()
    while pending:
        a, b = min(((a, b) for a in tree for b in pending), key=lambda pair: dist(pair[0].point, pair[1].point))
        board.interconnect(a.point, b.point, net, width, layers)
        tree.append(b)
        pending.remove(b)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('snapshot', type=Path)
    cli.add_argument('plan', type=Path)
    cli.add_argument('--phase', choices=['power', 'signals'], required=True)
    args = cli.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    board = Board(snapshot)
    pending = {net for name, _, items in snapshot['drc'] if name == 'Connection Error' for net, _ in items}
    nets = [GROUND, RAIL] if args.phase == 'power' else [net for net in SIGNALS if net in pending]
    if args.phase == 'power':
        board.ground()
        board.rail()
    else:
        routed = []
        for net in nets:
            checkpoint = board.checkpoint()
            try:
                board.signal(net)
            except RuntimeError as error:
                board.restore(checkpoint)
                print(f'{net}: {error}', flush=True)
            else:
                routed.append(net)
        nets = routed
    anchors = [[name, net, *terminal.point] for name, (terminal, net) in board.parts.items() if net in nets]
    args.plan.write_text(json.dumps({
        'phase': args.phase, 'nets': nets, 'anchors': anchors,
        'keptTracks': sum(1 for net, *_ in snapshot['polylines'] if net),
        'keptVias': len(snapshot['vias']), 'viaSpecs': board.new_vias, 'tracks': board.new_routes,
    }, ensure_ascii=False, separators=(',', ':')), encoding='utf-8')
    print(f'{len(board.new_routes)} tracks, {len(board.new_vias)} vias', flush=True)


if __name__ == '__main__':
    main()
