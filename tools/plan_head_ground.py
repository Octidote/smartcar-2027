"""Plan short ground stubs and through vias for the head board's bottom return plane."""

import argparse
import json
from math import ceil, cos, dist, hypot, pi, radians, sin
from pathlib import Path

from plan_head_analog_routes import segment_distance_sq


CENTER = 4000, 4000
VIA_DIAMETER = 24
DRILL_DIAMETER = 12
STUB_WIDTH = 8
CLEARANCE = 8
MOUNTS = [(4000 + x / 0.0254, 4000 + y / 0.0254) for x in (-22, 22) for y in (-13, 13)]
DIRECTIONS = [(cos(step * pi / 4), sin(step * pi / 4)) for step in range(8)]


def offset(point, direction, length):
    return (round(point[0] + direction[0] * length, 2), round(point[1] + direction[1] * length, 2))


def gap_to_pad(point, pad):
    px, py, ux, uy, half_x, half_y = pad
    dx, dy = point[0] - px, point[1] - py
    return hypot(max(0, abs(dx * ux + dy * uy) - half_x),
                 max(0, abs(dy * ux - dx * uy) - half_y))


def ground_plan(snapshot):
    pads = []
    for device in snapshot['pads']:
        for number, x, y, net, rotation, shape, _, layer in device['pads']:
            angle = radians(rotation)
            outline = (x, y, cos(angle), sin(angle), shape[1] / 2, shape[2] / 2)
            pads.append((device['ref'], number, net, layer, outline, (device['x'], device['y'])))
    traces = []
    for net, width, layer, path in snapshot['traces']:
        if net == 'GND' or layer != 1:
            continue
        coords = [number for number in path if isinstance(number, (int, float))]
        points = list(zip(coords[::2], coords[1::2]))
        traces.extend((a, b, width / 2) for a, b in zip(points, points[1:]))

    vias = []
    anchors = []
    stubs = []
    deferred = []
    ground = [pad for pad in pads if pad[2] == 'GND' and pad[3] == 1]
    ground.sort(key=lambda pad: (pad[0] not in ('U301', 'U200'), pad[4][4] * pad[4][5], pad[0], pad[1]))
    thermal = next(pad[4][:2] for pad in ground if pad[:2] == ('U301', '11'))
    for ref, number, _, _, pad, center in ground:
        start = pad[:2]
        if ref == 'U301' and number in ('3', '9'):
            # Join switching and control returns to the exposed pad beside the converter.
            stubs.append([ref, number, [start, (thermal[0], start[1]), thermal]])
            anchors.append([ref, number, *start])
            continue

        nearby = [(net, shape) for _, _, net, _, shape, _ in pads if dist(start, shape[:2]) < 245]
        copper = [(a, b, width) for a, b, width in traces if segment_distance_sq(start, a, b) < 245 ** 2]
        other_vias = [via for via in vias if dist(start, via) < 275]

        def point_fits(point, radius, station=False):
            if dist(point, CENTER) > 1496.05 - radius - 15:
                return False
            if any(dist(point, hole) < 110 + radius for hole in MOUNTS):
                return False
            for net, shape in nearby:
                if station or net != 'GND':
                    margin = (4 if net == 'GND' else CLEARANCE) + radius
                    if gap_to_pad(point, shape) < margin:
                        return False
            if any(segment_distance_sq(point, a, b) < (width + radius + CLEARANCE) ** 2 for a, b, width in copper):
                return False
            return not station or all(dist(point, via) >= VIA_DIAMETER + 8 for via in other_vias)

        def segment_fits(a, b):
            samples = max(1, ceil(dist(a, b) / 2))
            vector = (b[0] - a[0], b[1] - a[1])
            return all(point_fits((a[0] + vector[0] * step / samples, a[1] + vector[1] * step / samples),
                                  STUB_WIDTH / 2 + 0.65) for step in range(samples + 1))

        proposals = []
        for direction in DIRECTIONS:
            for length in range(28, 151, 4):
                end = offset(start, direction, length)
                if point_fits(end, VIA_DIAMETER / 2, station=True) and segment_fits(start, end):
                    inward_cost = 14 if dist(end, center) < dist(start, center) and ref != 'U301' else 0
                    proposals.append((length + inward_cost, [start, end]))
                    break
        if not proposals:
            for first in DIRECTIONS:
                for distance in (18, 26, 36, 48):
                    turn = offset(start, first, distance)
                    if not segment_fits(start, turn):
                        break
                    for second in DIRECTIONS:
                        for length in range(18, 100, 5):
                            end = offset(turn, second, length)
                            if point_fits(end, VIA_DIAMETER / 2, station=True) and segment_fits(turn, end):
                                proposals.append((distance + length + 9, [start, turn, end]))
                                break
        if not proposals:
            deferred.append(f'{ref}.{number}')
            continue
        _, path = min(proposals)
        vias.append(path[-1])
        stubs.append([ref, number, path])
        anchors.append([ref, number, *start])

    return {'stubs': stubs, 'anchors': anchors, 'vias': vias, 'diameter': VIA_DIAMETER, 'drill': DRILL_DIAMETER,
            'width': STUB_WIDTH, 'deferred': deferred}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    plan = ground_plan(snapshot)
    args.output.write_text(json.dumps(plan, separators=(',', ':')), encoding='utf-8')
    print(f'{len(plan["vias"])} through vias, {len(plan["stubs"])} return stubs, deferred: {plan["deferred"]}')


if __name__ == '__main__':
    main()
