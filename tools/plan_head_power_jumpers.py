"""Bridge isolated head power branches with short bottom-layer crossings."""

import argparse
from itertools import combinations
import json
from math import cos, dist, hypot, radians, sin
from pathlib import Path

from plan_head_analog_routes import absolute, local, pad_mask, remove_collinear, search, segment_distance_sq, trace_mask
from plan_head_ground import CENTER, DIRECTIONS, MOUNTS, gap_to_pad, offset
from plan_head_power_routes import nearby_bounds, RAILS


def read_layout(snapshot):
    pads = []
    for part in snapshot['pads']:
        for pin, x, y, net, angle, shape, _, layer in part['pads']:
            xaxis = radians(angle)
            pads.append((part['ref'], pin, net, layer, (x, y, cos(xaxis), sin(xaxis), shape[1] / 2, shape[2] / 2)))
    traces = []
    for net, width, layer, polygon in snapshot['traces']:
        coords = [v for v in polygon if isinstance(v, (int, float))]
        points = list(zip(coords[::2], coords[1::2]))
        traces.append((net, width, layer, points))
    vias = [(float(x), float(y), net, diameter) for x, y, net, diameter in snapshot['vias']]
    return pads, traces, vias


def projected_point(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    square = dx * dx + dy * dy
    t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / square if square else 0
    t = min(1, max(0, t))
    return (a[0] + t * dx, a[1] + t * dy)


def rail_groups(pads, traces, vias, net, rim):
    targets = [(ref, pin, layer, shape) for ref, pin, name, layer, shape in pads if name == net]
    targets += [(f'via{i}', '', 12, (x, y, 1, 0, d / 2, d / 2))
                for i, (x, y, name, d) in enumerate(vias) if name == net]
    tracks = [(width, layer, points) for name, width, layer, points in traces if name == net]
    roots = list(range(len(targets) + len(tracks)))

    def root(index):
        while roots[index] != index:
            index = roots[index]
        return index

    def join(a, b):
        roots[root(a)] = root(b)

    for i, (_, _, pad_layer, shape) in enumerate(targets):
        for j, (width, layer, points) in enumerate(tracks, len(targets)):
            if pad_layer in (layer, 12) and any(gap_to_pad(projected_point(shape[:2], a, b), shape) < width / 2
                   for a, b in zip(points, points[1:])):
                join(i, j)
    for (i, (wa, la, a)), (j, (wb, lb, b)) in combinations(enumerate(tracks, len(targets)), 2):
        if la != lb:
            continue
        threshold = ((wa + wb) / 2 - 1) ** 2
        if any(segment_distance_sq(p, first, second) < threshold for p in a for first, second in zip(b, b[1:])) or \
           any(segment_distance_sq(p, first, second) < threshold for p in b for first, second in zip(a, a[1:])):
            join(i, j)
    if rim and net == 'V3V3_A':
        edge = [i for i, (ref, pin, _, _) in enumerate(targets) if ref in {f'D{n}' for n in range(1, 9)} and pin == '2']
        if len(edge) != 8:
            raise ValueError('Optical rail no longer matches the verified edge copper')
        for i in edge[1:]:
            join(edge[0], i)

    groups = {}
    for i, target in enumerate(targets):
        groups.setdefault(root(i), [[], []])[0].append(target)
    for i, (_, layer, points) in enumerate(tracks, len(targets)):
        if layer == 1 and root(i) in groups:
            groups[root(i)][1].extend(points)
    return list(groups.values())


def landing_options(origin, plated, pads, traces, vias, net):
    if plated:
        return [(origin, (), False)]
    foreign = [pad for _, _, name, _, pad in pads if name != net and dist(origin, pad[:2]) < 180]
    nearby = [pad for _, _, _, _, pad in pads if dist(origin, pad[:2]) < 180]
    copper = [(a, b, width / 2) for name, width, layer, points in traces if name != net and layer == 1
              for a, b in zip(points, points[1:]) if segment_distance_sq(origin, a, b) < 180 ** 2]

    def board_clear(point, radius):
        return dist(point, CENTER) < 1468 - radius and all(dist(point, p) > 112 + radius for p in MOUNTS)

    def via_clear(point):
        if not board_clear(point, 12):
            return False
        return (all(gap_to_pad(point, pad) >= (16 if pad not in foreign else 20) for pad in nearby)
                and all(segment_distance_sq(point, a, b) >= (hw + 20) ** 2 for a, b, hw in copper)
                and all(dist(point, (x, y)) >= (diameter / 2 + 20) for x, y, _, diameter in vias))

    def stub_clear(start, point):
        for step in range(17):
            q = tuple(a + (b - a) * step / 16 for a, b in zip(start, point))
            if not board_clear(q, 4) or any(gap_to_pad(q, pad) < 10.7 for pad in foreign):
                return False
            if any(segment_distance_sq(q, a, b) < (hw + 10.7) ** 2 for a, b, hw in copper):
                return False
            if any(name != net and dist(q, (x, y)) < diameter / 2 + 10.7 for x, y, name, diameter in vias):
                return False
        return True

    options = []
    for direction in DIRECTIONS:
        for length in (0, 24, 33, 42, 50, 60, 75, 90, 112):
            point = offset(origin, direction, length)
            if via_clear(point) and stub_clear(origin, point):
                options.append((point, [origin, point] if length else [], True))
                break
    if not options:
        for direction in DIRECTIONS:
            for distance in (34, 44, 56):
                elbow = offset(origin, direction, distance)
                if not stub_clear(origin, elbow):
                    break
                for second in DIRECTIONS:
                    for length in (20, 32, 44, 56):
                        point = offset(elbow, second, length)
                        if via_clear(point) and stub_clear(elbow, point):
                            options.append((point, [origin, elbow, point], True))
                            break
    return sorted(set((point, tuple(stub), via) for point, stub, via in options), key=lambda item: dist(origin, item[0]))


def lower_mask(pads, vias, traces, net, trace_width=12):
    features = [(ref, pin, shape[:2], name, 0, ('RECT', shape[4] * 2, shape[5] * 2))
                for ref, pin, name, layer, shape in pads if layer == 12]
    features.extend((f'via{i}', '', (x, y), name, 0, ('ELLIPSE', d, d)) for i, (x, y, name, d) in enumerate(vias))
    features.extend((f'MH{i}', '', point, None, 0, ('ELLIPSE', 232, 232)) for i, point in enumerate(MOUNTS))
    masks = pad_mask(features, 0, (-1470, -1470, 1470, 1470), trace_width, 7)
    blocked = set().union(*(mask for name, mask in masks.items() if name != net))
    blocked.update(trace_mask([(name, w, p) for name, w, layer, p in traces if layer == 2], net, 0, trace_width, 7))
    return blocked


def group_sites(group):
    pads, tracks = group
    return [(shape[:2], layer == 12) for _, _, layer, shape in pads] + [(point, False) for point in set(tracks)]


def candidates(first, second, pads, traces, vias, net, *, accept_landing=None, limit=30):
    first_sites = group_sites(first)
    second_sites = group_sites(second)
    nearest = sorted((dist(a[0], b[0]), a, b) for a in first_sites for b in second_sites)[:48]
    options = []
    cached = {}
    for _, a, b in nearest:
        for site in (a, b):
            if site not in cached:
                landings = landing_options(*site, pads, traces, vias, net)
                if accept_landing is not None:
                    landings = [landing for landing in landings if accept_landing(landing)]
                cached[site] = landings[:5]
        options.extend((dist(la[0], lb[0]) + 0.35 * (dist(a[0], la[0]) + dist(b[0], lb[0])), la, lb)
                       for la in cached[a] for lb in cached[b] if dist(la[0], lb[0]) >= 32)
    return sorted(set(options), key=lambda item: item[0])[:limit]


def solve(data, net, limit):
    pads, traces, vias = read_layout(data)
    groups = rail_groups(pads, traces, vias, net, ['V3V3_A', 1] in data['zones'])
    expected = data['powerRatlines'][net] + 1
    if len(groups) != expected:
        names = [[f'{ref}.{pin}' for ref, pin, _, _ in group] for group, _ in groups]
        raise ValueError(f'{net}: physical groups {len(groups)}, editor groups {expected}, {names}')
    plan = {'blocks': [], 'anchors': [[ref, pin, name, *shape[:2]] for ref, pin, name, _, shape in pads if name == net]}
    while len(groups) > 1 and len(plan['blocks']) < limit:
        options = sorted((min(dist(a[0], b[0]) for a in group_sites(groups[i]) for b in group_sites(groups[j])), i, j)
                         for i, j in combinations(range(len(groups)), 2))
        blocked = lower_mask(pads, vias, traces, net)
        connection = None
        for _, i, j in options:
            for _, a, b in candidates(groups[i], groups[j], pads, traces, vias, net):
                p0, p1 = local(a[0], 0), local(b[0], 0)
                path = search(p0, p1, nearby_bounds(p0, p1, 180), blocked, 1455)
                if path:
                    connection = i, j, a, b, path
                    break
            if connection:
                break
        if connection is None:
            break
        i, j, a, b, path = connection
        additions = [[*point, 12, 24] for point, _, create in (a, b) if create]
        routes = [[net, 8, points, 1] for _, points, _ in (a, b) if points]
        routes.append([net, 12, [absolute(point, 0) for point in remove_collinear(path)], 2])
        vias.extend((x, y, net, diameter) for x, y, _, diameter in additions)
        traces.extend((name, width, layer, points) for name, width, points, layer in routes)
        terminals = groups[i][0] + groups[j][0]
        group_traces = groups[i][1] + groups[j][1]
        group_traces.extend(point for _, nodes, _ in (a, b) for point in nodes)
        groups[i] = (terminals, group_traces)
        groups.pop(j)
        plan['blocks'].append({'net': net, 'routes': routes, 'vias': additions, 'join': 1,
                               'refs': [f'{ref}.{pin}' for ref, pin, _, _ in terminals]})
    print(f'{net}: {len(plan["blocks"])} crossings; {len(groups)} outstanding groups in the proposal')
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--rail', choices=RAILS, required=True)
    parser.add_argument('--limit', type=int, default=8)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    args.output.write_text(json.dumps(solve(snapshot, args.rail, args.limit), separators=(',', ':')), encoding='utf-8')


if __name__ == '__main__':
    main()
