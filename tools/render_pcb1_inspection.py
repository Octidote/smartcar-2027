"""Render a top-side location reference from the native PCB1 export."""

import argparse
from collections import defaultdict
from math import cos, radians, sin
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from export_first_article_bom import load_documents


LABELS = {
    'J1': '3S INPUT', 'J101': 'CONTROL', 'J102': 'STOP LOOP', 'J103': 'ARM',
    'J104': 'DUAL ENABLE', 'J105': 'START', 'J106': 'IMU', 'D201': 'SS36B', 'D203': 'SS36B',
    'F201': 'FUSE', 'U1': '5 V BUCK', 'U2': 'IMU', 'U3': '3.3 V LDO',
    'U101': 'RESET', 'U102': 'WATCHDOG', 'TP201': 'PROTECTED IN',
    'TP202': '5 V', 'TP203': '3.3 V', 'TP204': 'GND',
}
# Callouts are placed relative to the boundaries of the current 62 x 39 mm outline.
LABEL_LAYOUT = {
    'J1': (.03, -.09), 'J102': (.34, -.09), 'J101': (.62, -.09),
    'F201': (.16, .19), 'D201': (.17, .32), 'TP201': (-.02, .20), 'D203': (-.02, .47),
    'U1': (.16, .52), 'U101': (.82, .21), 'U102': (.80, .43), 'TP203': (.34, .28),
    'TP204': (-.02, .65), 'TP202': (-.02, .76), 'J104': (.98, 1.10),
    'J106': (.26, 1.10), 'U3': (.36, .67), 'U2': (.47, .68), 'J103': (.62, 1.10), 'J105': (.79, 1.10),
}


def poly_points(event):
    path = event['path']
    if any(isinstance(token, str) and token != 'L' for token in path):
        raise ValueError('Expected a straight-segment PCB outline')
    coordinates = [value for value in path if type(value) in (int, float)]
    return list(zip(coordinates[::2], coordinates[1::2], strict=True))


def read_board(export):
    documents = load_documents(export, board_records=('PAD', 'POLY'), footprint_records=('PAD',))
    pcb, = (board for (kind, _), board in documents.items()
            if kind == 'PCB' and board['META', 'META']['title'] == 'PCB1')
    outline, = (poly_points(event) for (kind, _), event in pcb.items() if kind == 'POLY' and event['layerId'] == 11)
    if outline[0] != outline[-1]:
        raise ValueError('Board outline is open')
    attributes = defaultdict(dict)
    for (kind, _), item in pcb.items():
        if kind == 'ATTR':
            attributes[item['parentId']][item['key']] = item['value']
    footprints, locations, test_points = [], {}, {}
    for (kind, identifier), part in pcb.items():
        if kind == 'PAD' and part['padType'] == 'TEST':
            test_points[part['num']] = part
        if kind != 'COMPONENT' or part['layerId'] != 1:
            continue
        ref = attributes[identifier]['Designator']
        model = documents['FOOTPRINT', attributes[identifier]['Footprint']]
        pads = [pad for (record, _), pad in model.items() if record == 'PAD']
        if not pads:
            raise ValueError(f'{ref} has no pads in its native footprint')
        footprints.append((ref, part, pads))
        locations[ref] = (part['x'], part['y'])
    locations.update({ref: (pad['centerX'], pad['centerY']) for ref, pad in test_points.items()})
    if not LABELS.keys() <= locations.keys():
        raise ValueError('Review callouts against missing PCB1 placements')
    return outline, footprints, locations, test_points


def render(export, path):
    outline, footprints, locations, test_points = read_board(export)
    min_x, max_x = min(x for x, _ in outline), max(x for x, _ in outline)
    min_y, max_y = min(y for _, y in outline), max(y for _, y in outline)
    scale = 1470 / (max_x - min_x)
    left, top = 190, 260
    height = (max_y - min_y) * scale

    def point(x, y):
        return left + (x - min_x) * scale, top + (max_y - y) * scale

    def circle(x, y, radius):
        return x - radius, y - radius, x + radius, y + radius

    image = Image.new('RGB', (1850, int(top + height + 235)), '#071422')
    draw = ImageDraw.Draw(image)
    title = ImageFont.load_default(42)
    font = ImageFont.load_default(21)
    small = ImageFont.load_default(18)
    draw.text((60, 40), 'PCB1   First power-up and interlock', font=title, fill='#e1edf7')
    draw.text((60, 98), 'TOP VIEW   /   Blue pad = pin 1   /   Green pad = test point', font=font, fill='#adc7da')
    draw.polygon([point(x, y) for x, y in outline], fill='#0d2e48', outline='#7ca3bd', width=3)
    for ref, part, pads in footprints:
        ca, sa = cos(radians(part['angle'])), sin(radians(part['angle']))
        for pad in pads:
            x, y = pad['centerX'], pad['centerY']
            px, py = point(part['x'] + x * ca - y * sa, part['y'] + x * sa + y * ca)
            size = min(pad['defaultPad'].get(key, 16) for key in ('width', 'height')) * scale / 2
            primary = str(pad['num']) == '1' and ref in LABELS and ref.startswith(('D', 'J', 'U'))
            draw.ellipse(circle(px, py, max(1.4, size)), fill='#6ed4ff' if primary else '#d3ad62')
            if pad.get('hole'):
                radius = min(pad['hole'][key] for key in ('width', 'height')) * scale / 2
                draw.ellipse(circle(px, py, radius), fill='#071422')
    for pad in test_points.values():
        px, py = point(pad['centerX'], pad['centerY'])
        draw.ellipse(circle(px, py, 12), fill='#8ee6b1', outline='#e2f8ec', width=2)
    for ref, (u, v) in LABEL_LAYOUT.items():
        x, y = left + u * 1470, top + v * height
        px, py = point(*locations[ref])
        color = '#9de4b6' if ref in test_points else '#a9dcff'
        draw.line(((px, py), (x, y)), fill=color, width=2)
        draw.ellipse(circle(px, py, 4), outline=color, width=2)
        label = f'{ref}  {LABELS[ref]}'
        box = draw.textbbox((x, y), label, font=small, anchor='mm')
        draw.rounded_rectangle((box[0]-8, box[1]-6, box[2]+8, box[3]+6), 6, fill='#071422', outline=color, width=1)
        draw.text((x, y), label, font=small, fill=color, anchor='mm')
    draw.text((60, int(top + height + 155)), 'Location reference only  /  Use the EDA footprint for exact package orientation',
              font=font, fill='#adc7da')
    image.save(path, optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('export', type=Path)
    parser.add_argument('png', type=Path)
    args = parser.parse_args()
    render(args.export, args.png)


if __name__ == '__main__':
    main()
