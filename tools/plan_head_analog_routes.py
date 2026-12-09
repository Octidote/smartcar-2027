"""Plan top-layer optical fan-in from a current EasyEDA pad and trace snapshot.

Coordinates are in mil. The planner only proposes copper. Apply and verify the
result in EasyEDA before saving the board.
"""

import argparse
from collections import defaultdict
from heapq import heappop, heappush
import json
from math import ceil, cos, floor, hypot, radians, sin, sqrt
from pathlib import Path


ORIGIN = 4000
STEP = 5
TRACE_WIDTH = 8
EDGE_CLEARANCE = 8
MOVES = ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1))


def local(point, angle):
    x, y = point[0] - ORIGIN, point[1] - ORIGIN
    return (x * cos(angle) + y * sin(angle), y * cos(angle) - x * sin(angle))


def absolute(point, angle):
    x, y = point
    return [round(ORIGIN + x * cos(angle) - y * sin(angle), 3),
            round(ORIGIN + x * sin(angle) + y * cos(angle), 3)]


def segment_distance_sq(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_sq = dx * dx + dy * dy
    fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_sq if length_sq else 0
    fraction = min(1, max(0, fraction))
    return (point[0] - start[0] - fraction * dx) ** 2 + (point[1] - start[1] - fraction * dy) ** 2


def rasterize(blocked, half, bounds, intersects):
    low_x, low_y, high_x, high_y = bounds
    for x in range(floor(low_x / half), ceil(high_x / half) + 1):
        for y in range(floor(low_y / half), ceil(high_y / half) + 1):
            if intersects((x * half, y * half)):
                blocked.add((x, y))


def pad_mask(pads, angle, bounds, trace_width=TRACE_WIDTH, clearance=EDGE_CLEARANCE, step=STEP):
    by_net = defaultdict(set)
    margin = clearance + trace_width / 2 + step / 2
    for _, number, world, net, rotation, shape in pads:
        x, y = local(world, angle)
        width, height = shape[1] / 2, shape[2] / 2
        reach = hypot(width, height) + margin
        if x + reach < bounds[0] or x - reach > bounds[2] or y + reach < bounds[1] or y - reach > bounds[3]:
            continue
        axis = radians(rotation) - angle
        ux, uy = cos(axis), sin(axis)
        radius = min(width, height) if shape[0] == 'OVAL' else 0

        def intersects(point):
            dx, dy = point[0] - x, point[1] - y
            along = max(0.0, abs(dx * ux + dy * uy) - (width - radius))
            across = max(0.0, abs(dy * ux - dx * uy) - (height - radius))
            return along ** 2 + across ** 2 <= (margin + radius) ** 2

        mask = by_net[net]
        rasterize(mask, step / 2, (x - reach, y - reach, x + reach, y + reach), intersects)
    return by_net


def trace_mask(traces, net, angle, trace_width=TRACE_WIDTH, clearance=EDGE_CLEARANCE, step=STEP, limits=None):
    blocked = set()
    for trace_net, width, points in traces:
        if trace_net == net:
            continue
        polyline = [local(point, angle) for point in points]
        margin = clearance + (trace_width + width) / 2 + step / 2
        for start, end in zip(polyline, polyline[1:]):
            bounds = (min(start[0], end[0]) - margin, min(start[1], end[1]) - margin,
                      max(start[0], end[0]) + margin, max(start[1], end[1]) + margin)
            if limits is not None:
                bounds = (max(bounds[0], limits[0]), max(bounds[1], limits[1]),
                          min(bounds[2], limits[2]), min(bounds[3], limits[3]))
                if bounds[0] > bounds[2] or bounds[1] > bounds[3]:
                    continue
            rasterize(blocked, step / 2, bounds, lambda point: segment_distance_sq(point, start, end) <= margin ** 2)
    return blocked


def grid_points_for_pad(point, blocked, step=STEP):
    x, y = round(point[0] / step), round(point[1] / step)
    nodes = ((x + dx, y + dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1))
    return [node for node in nodes if (2 * node[0], 2 * node[1]) not in blocked]


def search(start, end, bounds, blocked, radius=None, step=STEP):
    goals = set(grid_points_for_pad(end, blocked, step))
    if not goals:
        return None

    def heuristic(node):
        return min(hypot(node[0] - gx, node[1] - gy) for gx, gy in goals)

    parents = {}
    incoming = {}
    scores = {}
    queue = []
    for x, y in grid_points_for_pad(start, blocked, step):
        state = x, y
        g = hypot(x - start[0] / step, y - start[1] / step)
        scores[state] = g
        heappush(queue, (g + heuristic((x, y)), g, state))
    while queue:
        _, cost, state = heappop(queue)
        if cost != scores[state]:
            continue
        x, y = state
        previous = incoming.get(state, -1)
        if (x, y) in goals:
            path = [(x * step, y * step)]
            while state in parents:
                state = parents[state]
                path.append((state[0] * step, state[1] * step))
            return [start, *reversed(path), end]
        for direction, (dx, dy) in enumerate(MOVES):
            nx, ny = x + dx, y + dy
            if not bounds[0] <= nx * step <= bounds[2] or not bounds[1] <= ny * step <= bounds[3]:
                continue
            if radius is not None and (nx * step) ** 2 + (ny * step) ** 2 > radius ** 2:
                continue
            if (nx * 2, ny * 2) in blocked or (x + nx, y + ny) in blocked:
                continue
            candidate = nx, ny
            next_cost = cost + (sqrt(2) if dx and dy else 1) + (0.42 if previous not in (-1, direction) else 0)
            if next_cost < scores.get(candidate, float('inf')):
                scores[candidate] = next_cost
                parents[candidate] = state
                incoming[candidate] = direction
                heappush(queue, (next_cost + heuristic((nx, ny)), next_cost, candidate))
    return None


def remove_collinear(points):
    result = []
    for c in points:
        if result and hypot(c[0] - result[-1][0], c[1] - result[-1][1]) < 0.05:
            continue
        if len(result) >= 2:
            a, b = result[-2:]
            ab = b[0] - a[0], b[1] - a[1]
            bc = c[0] - b[0], c[1] - b[1]
            if abs(ab[0] * bc[1] - ab[1] * bc[0]) < 0.05 and ab[0] * bc[0] + ab[1] * bc[1] > 0:
                result.pop()
        result.append(c)
    return result


def route_sector(channel, pads, traces):
    angle = channel * radians(45)
    bounds = (875, -210, 1450, 235)
    by_net = pad_mask(pads, angle, bounds)
    required = [f'{kind}{channel}' for kind in ('SUM', 'PD', 'BP', 'OUT')]
    selected = {net: [p for p in pads if p[3] == net] for net in required}
    counts = [3, 3, 4, 4]
    if [len(selected[net]) for net in required] != counts:
        raise ValueError(f'Unexpected optical topology in channel {channel}')

    def route_remaining(pending, proposed):
        if not pending:
            return proposed
        for net in pending:
            blocked = set().union(*(mask for other, mask in by_net.items() if other != net))
            blocked.update(trace_mask(traces + proposed, net, angle))
            sites = [local(point, angle) for _, _, point, _, _, _ in selected[net]]
            connected = {sites.pop(0)}
            branch = []
            while sites:
                start, end = min(((a, b) for a in connected for b in sites),
                                 key=lambda pair: hypot(pair[0][0] - pair[1][0], pair[0][1] - pair[1][1]))
                path = search(start, end, bounds, blocked)
                if path is None:
                    break
                branch.append((net, TRACE_WIDTH, [absolute(p, angle) for p in remove_collinear(path)]))
                connected.update(path)
                sites.remove(end)
            if not sites:
                result = route_remaining([item for item in pending if item != net], proposed + branch)
                if result is not None:
                    return result
        return None

    proposed = route_remaining(required, [])
    if proposed is None:
        return None
    anchors = [[ref, number, net, *point] for net in required for ref, number, point, _, _, _ in selected[net]]
    return proposed, anchors


def route_adc_caps(pads, traces):
    bounds = (-665, -520, 30, 115)
    by_net = pad_mask(pads, 0, bounds)
    adc = []
    anchors = []
    for channel in range(8):
        net = f'ADC{channel}'
        endpoints = [p for p in pads if p[3] == net and p[0] in ('U200', f'C{4 + 5 * channel}')]
        if len(endpoints) != 2:
            raise ValueError(f'Unexpected ADC endpoints {net}')
        cap, chip = sorted(endpoints)
        start, goal = local(chip[2], 0), local(cap[2], 0)
        # Leave the QFP pad perpendicular to its row before turning across the fan-out.
        exit_point = (start[0], start[1] - 43) if int(chip[1]) <= 16 else (start[0] + 43, start[1])
        lead = (net, TRACE_WIDTH, [absolute(start, 0), absolute(exit_point, 0)])
        adc.append((net, lead, exit_point, goal))
        anchors.extend([[ref, number, net, *point] for ref, number, point, _, _, _ in endpoints])

    leads = [lead for _, lead, _, _ in adc]
    pending = sorted(adc, key=lambda route: hypot(route[2][0] - route[3][0], route[2][1] - route[3][1]))
    routes = []
    for net, lead, start, goal in pending:
        blocked = set().union(*(mask for other, mask in by_net.items() if other != net))
        blocked.update(trace_mask(traces + leads + routes, net, 0))
        path = search(start, goal, bounds, blocked)
        if path:
            nodes = [local(lead[2][0], 0), *path]
            routes.append((net, TRACE_WIDTH, [absolute(p, 0) for p in remove_collinear(nodes)]))
    names = {net for net, _, _ in routes}
    return {'mode': 'adc', 'routes': routes,
            'anchors': [anchor for anchor in anchors if anchor[2] in names],
            'channels': [i for i in range(8) if f'ADC{i}' in names]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--channels', type=int, nargs='+', default=list(range(8)), choices=range(8))
    parser.add_argument('--adc-caps', action='store_true')
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    pads = [(device['ref'], number, (x, y), net, rotation, shape)
            for device in snapshot['pads']
            for number, x, y, net, rotation, shape, _, layer in device['pads'] if layer in (1, 12)]
    existing = []
    for net, width, layer, path in snapshot['traces']:
        if layer == 1:
            coordinates = [v for v in path if isinstance(v, (int, float))]
            existing.append((net, width, list(zip(coordinates[::2], coordinates[1::2]))))
    if args.adc_caps:
        plan = route_adc_caps(pads, existing)
        args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')
        print(f'ADC capacitor connections proposed for channels {plan["channels"]}')
        return
    plan = {'routes': [], 'anchors': [], 'channels': []}
    for channel in args.channels:
        result = route_sector(channel, pads, existing + plan['routes'])
        if result is None:
            print(f'Channel {channel} needs a placement adjustment')
            continue
        routes, anchors = result
        plan['routes'].extend(routes)
        plan['anchors'].extend(anchors)
        plan['channels'].append(channel)
        length = max(sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
                     for _, _, points in routes)
        print(f'Channel {channel}: {len(routes)} segments, longest {length * 0.0254:.2f} mm')
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
