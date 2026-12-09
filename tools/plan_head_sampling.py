"""Plan two-layer routes for the head ADC nets from an EasyEDA layout snapshot."""

import argparse
from heapq import heappop, heappush
import json
from math import dist, hypot
from pathlib import Path

from plan_head_analog_routes import (
    MOVES, STEP, absolute, grid_points_for_pad, local, pad_mask, remove_collinear, search, segment_distance_sq,
    trace_mask,
)
from plan_head_ground import MOUNTS, gap_to_pad
from plan_head_power_jumpers import candidates, group_sites, lower_mask, rail_groups, read_layout
from plan_head_power_routes import nearby_bounds


def top_route(snapshot, net, traces, vias, start, end, lead=None, *, step=STEP, margin=120):
    pads = [(part['ref'], pin, (x, y), name, rotation, shape)
            for part in snapshot['pads']
            for pin, x, y, name, rotation, shape, _, layer in part['pads'] if layer in (1, 12)]
    pads.extend((f'via{i}', '', (x, y), name, 0, ('ELLIPSE', d, d))
                for i, (x, y, name, d) in enumerate(vias))
    a, b = local(lead or start, 0), local(end, 0)
    bounds = nearby_bounds(a, b, margin)
    pads_by_net = pad_mask(pads, 0, bounds, 8, 6.5, step)
    obstacles = set().union(*(mask for name, mask in pads_by_net.items() if name != net))
    obstacles.update(trace_mask([(n, w, p) for n, w, layer, p in traces if layer == 1],
                                net, 0, 8, 6.5, step, bounds))
    path = search(a, b, bounds, obstacles, 1310, step=step)
    if not path:
        return None
    points = [local(start, 0), *path] if lead else path
    return [[net, 8, [absolute(p, 0) for p in remove_collinear(points)], 1]], []


def bottom_route(net, first, second, pads, traces, vias):
    blocked = lower_mask(pads, vias, traces, net, trace_width=8)
    copper = [(a, b, width / 2 + 19) for name, width, layer, points in traces if name != net and layer == 2
              for a, b in zip(points, points[1:])]
    plated = [shape for _, _, name, layer, shape in pads if name != net and layer == 12]

    def accept_landing(landing):
        point, _, new_via = landing
        if not grid_points_for_pad(local(point, 0), blocked):
            return False
        return not new_via or (
            all(gap_to_pad(point, pad) > 19 for pad in plated) and
            all(segment_distance_sq(point, a, b) > clearance ** 2 for a, b, clearance in copper)
        )

    options = candidates(first, second, pads, traces, vias, net, accept_landing=accept_landing, limit=48)
    for _, a, b in options:
        p0, p1 = local(a[0], 0), local(b[0], 0)
        path = search(p0, p1, nearby_bounds(p0, p1, 180), blocked, 1455)
        if path:
            routes = [[net, 8, points, 1] for _, points, _ in (a, b) if points]
            routes.append([net, 8, [absolute(p, 0) for p in remove_collinear(path)], 2])
            return routes, [[*point, 12, 24] for point, _, create in (a, b) if create]
    return None


def mixed_route(snapshot, net, start, end, end_layers, traces, vias, *,
                start_layer=1, step=STEP, bottom_cost=1.03, margin=480, layer_costs=None):
    if layer_costs is None:
        layer_costs = {1: 1, 2: bottom_cost}
    if start_layer not in layer_costs or any(layer not in layer_costs for layer in end_layers):
        raise ValueError('Route endpoints must use the enabled signal layers')
    shortest_layer_cost = min(layer_costs.values())
    start, end = local(start, 0), local(end, 0)
    bounds = nearby_bounds(start, end, margin)
    holes = [(f'MH{i}', '', p, '', 0, ('ELLIPSE', 232, 232)) for i, p in enumerate(MOUNTS)]
    drills = [(f'via{i}', '', (x, y), name, 0, ('ELLIPSE', d, d))
              for i, (x, y, name, d) in enumerate(vias)]
    features = [(layer, (part['ref'], pin, (x, y), name, rotation, shape))
                for part in snapshot['pads']
                for pin, x, y, name, rotation, shape, _, layer in part['pads']]
    masks, via_mask = {}, set()
    for layer in layer_costs:
        pads = [feature for pad_layer, feature in features if pad_layer in (layer, 12)] + holes + drills
        copper = [(name, width, points) for name, width, z, points in traces if z == layer]
        obstacles = pad_mask([pad for pad in pads if pad[3] != net], 0, bounds, 8, 7, step)
        masks[layer] = set().union(*obstacles.values(), trace_mask(copper, net, 0, 8, 7, step, bounds))
        via_mask.update(*pad_mask(pads, 0, bounds, 24, 7, step).values(),
                        trace_mask(copper, net, 0, 24, 7, step, bounds))
    existing_via_cells = {tuple(round(coord / step) for coord in local((x, y), 0))
                          for x, y, name, _ in vias if name == net}
    goals = {(x, y, layer) for layer in end_layers for x, y in grid_points_for_pad(end, masks[layer], step)}
    if not goals:
        return None

    scores, parents, previous, queue = {}, {}, {}, []
    for x, y in grid_points_for_pad(start, masks[start_layer], step):
        state = (x, y, start_layer)
        scores[state] = dist(start, (x * step, y * step)) / step
        heappush(queue, (0, scores[state], state))
    while queue:
        _, cost, state = heappop(queue)
        if scores[state] != cost:
            continue
        x, y, layer = state
        if state in goals:
            nodes = [state]
            while nodes[-1] in parents:
                nodes.append(parents[nodes[-1]])
            path = reversed(nodes)
            break
        layer_mask = masks[layer]
        steps = [(x + dx, y + dy, layer, direction, hypot(dx, dy) * layer_costs[layer])
                 for direction, (dx, dy) in enumerate(MOVES)
                 if (2 * x + 2 * dx, 2 * y + 2 * dy) not in layer_mask
                 and (2 * x + dx, 2 * y + dy) not in layer_mask]
        if (x, y) in existing_via_cells or (2 * x, 2 * y) not in via_mask:
            switch_cost = (2.5 if (x, y) in existing_via_cells else 70) / step
            steps.extend((x, y, target, -1, switch_cost) for target in layer_costs if target != layer)
        for nx, ny, target_layer, direction, length in steps:
            sx, sy = nx * step, ny * step
            if not (bounds[0] <= sx <= bounds[2] and bounds[1] <= sy <= bounds[3] and
                    hypot(sx, sy) < (1310 if target_layer == 1 else 1440)):
                continue
            next_state = nx, ny, target_layer
            bend = 1.75 / step if direction >= 0 and previous.get(state, -1) not in (-1, direction) else 0
            new_cost = cost + length + bend
            if new_cost < scores.get(next_state, float('inf')):
                scores[next_state] = new_cost
                parents[next_state] = state
                previous[next_state] = direction
                remaining = hypot(nx - end[0] / step, ny - end[1] / step) * shortest_layer_cost
                heappush(queue, (new_cost + remaining, new_cost, next_state))
    else:
        return None

    points = [start]
    routes, additions = [], []
    layer = start_layer
    for x, y, next_layer in path:
        point = x * step, y * step
        if next_layer == layer:
            points.append(point)
            continue
        if (x, y) not in existing_via_cells:
            additions.append([*absolute(point, 0), 12, 24])
        routes.append([net, 8, [absolute(p, 0) for p in remove_collinear(points)], layer])
        points = [point]
        layer = next_layer
    points.append(end)
    routes.append([net, 8, [absolute(p, 0) for p in remove_collinear(points)], layer])
    return [route for route in routes if len(route[2]) > 1], additions


def route_pair(snapshot, net, first, second, pads, traces, vias, local_cap):
    if local_cap:
        start = next(shape[:2] for ref, _, _, shape in first[0] if ref == 'U200')
        end = second[0][0][3][:2]
        for length in (34, 37, 40, 43, 45, 48, 52, 57, 62, 70, 78):
            lead = (start[0] + length, start[1])
            direct = top_route(snapshot, net, traces, vias, start, end, lead)
            if direct:
                return direct
    else:
        nearest = sorted((dist(a, b), a, b) for a, _ in group_sites(first) for b, _ in group_sites(second))
        for _, a, b in nearest[:4]:
            direct = top_route(snapshot, net, traces, vias, a, b)
            if direct:
                detour = sum(dist(p, q) for p, q in zip(direct[0][0][2], direct[0][0][2][1:]))
                if detour <= dist(a, b) * 1.6:
                    return direct
    return bottom_route(net, first, second, pads, traces, vias)


def solve(snapshot, channel_order, stage, use_mixed):
    pads, traces, vias = read_layout(snapshot)
    plan = {'mode': 'sampling', 'ratlineVerification': True, 'retryIndividually': True,
            'anchors': [], 'blocks': []}
    for channel in channel_order:
        net = f'ADC{channel}'
        cap, source = f'C{4 + 5 * channel}', f'R{4 + 4 * channel}'
        groups = rail_groups(pads, traces, vias, net, False)
        if len(groups) != snapshot['powerRatlines'][net] + 1:
            raise ValueError(f'{net}: copper groups do not match the editor ratlines')

        def group_for(ref):
            return next(group for group in groups if any(target[0] == ref for target in group[0]))

        before = len(plan['blocks'])
        for a, b in [('U200', cap), (cap, source), (cap, 'J1')]:
            if (stage == 'cap' and a != 'U200') or (stage == 'signal' and b == 'J1'):
                continue
            first, second = group_for(a), group_for(b)
            if first is second:
                continue
            if use_mixed and a != 'U200':
                start = next(shape[:2] for ref, _, _, shape in first[0] if ref == a)
                layer, end = next((layer, shape[:2]) for ref, _, layer, shape in second[0] if ref == b)
                connection = mixed_route(snapshot, net, start, end, (1, 2) if layer == 12 else (layer,), traces, vias)
            else:
                connection = route_pair(snapshot, net, first, second, pads, traces, vias, a == 'U200')
            if not connection:
                print(f'{net}: no safe proposal between {a} and {b}')
                if b != 'J1':
                    break
                continue
            routes, holes = connection
            plan['blocks'].append({'net': net, 'routes': routes, 'vias': holes, 'join': 1,
                                   'refs': [a, b]})
            vias.extend((x, y, net, diameter) for x, y, _, diameter in holes)
            traces.extend((name, width, layer, points) for name, width, points, layer in routes)
            first[0].extend(second[0])
            first[1].extend(second[1])
            first[1].extend(p for _, _, points, layer in routes if layer == 1 for p in points)
            groups.remove(second)
            print(f'{net}: {a} to {b}, {len(holes)} vias')
        if len(plan['blocks']) > before:
            plan['anchors'].extend([ref, pin, name, *shape[:2]]
                                   for ref, pin, name, _, shape in pads if name == net)
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--channels', type=int, nargs='+', choices=range(8), default=range(8))
    parser.add_argument('--stage', choices=('cap', 'signal', 'all'), default='all')
    parser.add_argument('--multilayer', action='store_true')
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    plan = solve(snapshot, args.channels, args.stage, args.multilayer)
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
