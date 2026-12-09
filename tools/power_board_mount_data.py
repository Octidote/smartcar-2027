"""Exact PCB3 datums with catalog envelopes for its six mating plugs."""

import json
from pathlib import Path

from build_mechanical_model import PCB_CENTER, FRAME_BOTTOM, Vec, box


INTERFACE = Path(__file__).resolve().parents[1] / 'hardware' / 'PCB' / '双路功率板-机械接口.json'
PCB_CENTER_MM = Vec(27, 0, -8)
PCB_THICKNESS_MM = 1.5862
FRAME_ANCHOR_X_MM = PCB_CENTER[0] + 33.6
# Planar width/depth, connector projection, reserved wired projection, straight removal allowance.
PACKAGES = {
    'C428721': (11.0, 5.8, 10.7, 28.0, 12.0),  # AMASS XT30UPB-M
    'C144400': (27.4, 5.75, 7.0, 20.0, 10.0),  # JST XH-10
    'C144395': (12.4, 5.75, 7.0, 20.0, 10.0),  # JST XH-4
    'C160315': (9.2, 10.5, 9.0, 28.0, 10.0),   # JST VH-2
    'C53237859': (6.5, 6.5, 7.7, 7.7, 0.0),   # C401
}


def pcb3_mount_geometry(path=INTERFACE, marking_tabs=False):
    data = json.loads(path.read_text(encoding='utf-8'))
    if data['pcb_id'] != 'e9be92e510ca103f' or data['size_mm'] != [52.0, 40.0]:
        raise ValueError('PCB3 outline changed. Review the mounting geometry.')
    holes = [data['mounting_npth_mm'][name] for name in ('MH1', 'MH2')]
    if holes != [[-10.0, -15.5, 3.2], [10.0, -15.5, 3.2]]:
        raise ValueError('PCB3 mounting pattern changed. Review the carrier.')
    front = PCB_CENTER_MM.x + PCB_THICKNESS_MM / 2
    back = PCB_CENTER_MM.x - PCB_THICKNESS_MM / 2
    parts, service, solder = [], [], []
    for ref, (x, y, angle, package) in data['major_components'].items():
        name = f'PCB3 {ref}'
        width, depth, height, cable, withdrawal = PACKAGES[package]
        if angle % 90:
            raise ValueError(f'Review {ref} placement angle')
        if angle % 180:
            width, depth = depth, width
        yz = (PCB_CENTER_MM.y + x, PCB_CENTER_MM.z + y)
        parts.append(box(f'{name} body', 'Power board', 'chip', Vec(front + height / 2, *yz), (height, width, depth)))
        if withdrawal:
            service_depth = cable + withdrawal
            service.append(box(f'{name} wiring and withdrawal', 'Power board', 'spacer',
                               Vec(front + service_depth / 2, *yz), (service_depth, width + 0.8, depth + 1.0)))
            solder.append(box(f'{name} rear lead allowance', 'Power board', 'spacer', Vec(back - 1.25, *yz),
                              (2.5, width, depth)))
    inputs = {'center': tuple(PCB_CENTER_MM), 'size': [PCB_THICKNESS_MM, *data['size_mm']],
              'front': front, 'back': back, 'holes': holes, 'frame_anchor_x': FRAME_ANCHOR_X_MM,
              'frame_bottom': FRAME_BOTTOM}
    if marking_tabs:
        # PCB3 marking-trial Gerber, relative to the original 52 x 40 mm outline center.
        inputs['marking_tab'] = {'center': [PCB_CENTER_MM.x, PCB_CENTER_MM.y + 31.75, PCB_CENTER_MM.z + 7.0],
                                 'size': [PCB_THICKNESS_MM, 11.5, 12.5]}
    return inputs, parts, solder, service
