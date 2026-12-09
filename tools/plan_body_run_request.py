"""Connect the drive request through the open band between two latch vias."""
import argparse
import json
from pathlib import Path

from plan_body_interlock import BOTTOM, INNER, TOP, Board, End


NET = 'RUN_REQ'


def xy(x, y):
    return round(4000 + x / .0254, 2), round(4000 + y / .0254, 2)


def connect(board, a, b):
    try:
        board.interconnect(a, b, NET, 8, (INNER, BOTTOM, TOP))
    except RuntimeError:
        board.bridge_layers(a, b, NET, 8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('plan', type=Path)
    args = parser.parse_args()
    snapshot = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    board = Board(snapshot)
    pads = {pad.name: pad for pad in board.net_pads[NET]}
    if set(pads) != {'J101.2', 'U103.5', 'R103.1', 'U105.2'}:
        raise ValueError('RUN_REQ terminal list changed')
    [gate] = board.existing_vias[NET]
    if gate.point != xy(.5, -13.079):
        raise ValueError('RUN_REQ gate escape moved')

    input_via = End('R103.1 via', (3992.0, 3608.0), 12)
    board.new_vias.append([NET, *input_via.point, 12, 24])
    board.via_geometry(input_via.point, NET, 24)
    board.add_route([pads['R103.1'].point, input_via.point], NET, TOP, 7.5)

    # The two REQ_ARMED via centers are 44 mil apart. At their midpoint a
    # 7 mil track leaves 6.5 mil clearance on both sides of the 24 mil rings.
    left = next(v for v in board.existing_vias['REQ_ARMED'] if v.point == (3980.0, 3516.0))
    right = next(v for v in board.existing_vias['REQ_ARMED'] if v.point == (4024.0, 3516.0))
    middle = (left.point[0] + right.point[0]) / 2
    turns = [(middle, gate.point[1] + gate.point[0] - middle), (middle, 3546.0),
             (input_via.point[0], 3556.0)]
    board.add_route([gate.point, *turns, input_via.point], NET, BOTTOM, 7)

    connect(board, pads['J101.2'].point, input_via.point)
    drive = board.fan_out(pads['U105.2'], NET, input_via.point, 7)
    connect(board, drive.point, input_via.point)
    anchors = [[name, NET, *item.point] for name, item in pads.items()]
    args.plan.write_text(json.dumps({
        'phase': 'signals', 'nets': [NET], 'anchors': anchors,
        'keptTracks': sum(1 for net, *_ in snapshot['polylines'] if net),
        'keptVias': len(snapshot['vias']), 'viaSpecs': board.new_vias, 'tracks': board.new_routes,
    }, ensure_ascii=False, separators=(',', ':')), encoding='utf-8')
    print(f'{len(board.new_routes)} tracks, {len(board.new_vias)} vias')


if __name__ == '__main__':
    main()
