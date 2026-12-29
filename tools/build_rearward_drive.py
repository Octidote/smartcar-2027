"""Evaluate a separate 14 degree side drive on the 240 x 2 four-board assembly.

The old 26 degree build is unchanged.  Requires the same local Manifold 3.5.5
library as build_drive_mount.  No motor or screw outside this screen is qualified.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from build_ballast_tray import PACK_X
from build_drive_mount import (GEOMETRY, LIBRARY, ROOT, MotorEnvelope, Spec, export_plate_dxf,
                               export_stl, frame_at, generate, pack_mesh, part_from)
from build_mechanical_model import Vec, battery_pack, PACK_MAXIMUM, check_meshes
from check_motor_packaging import belt_center, wheel_datum

STRUCTURE = ROOT/'hardware/结构'
TARGET = STRUCTURE/'传动后移试样'
BASE = STRUCTURE/'四板扩边装配-240mm-2mm.glb'
VIEW = STRUCTURE/'固定头横梁试样/试装网格.json'
FACE = STRUCTURE/'小磁座试样/方片网格.json'
DRIVE_ANGLE = 14.


class RollingSpec(Spec):
    def wheel_tangent(self, normal):
        # Unit opposite of Y cross n. A straight rolling shell then has
        # no lateral velocity relative to the two nominal tread centres.
        return Vec(-normal.z, 0, normal.x).unit()


SPEC = RollingSpec(wall=2.)
# Width includes face flanges and the example 0.05 mm allowance.  Geometry
# for fit testing only. The wheel uses the wider half of the same envelope.
PULLEY = (7., (-4.25, 4.15, 15.05), (-4.25, 4.25, 17.65))
MESH_INDEX = (*range(4), *range(80, 94), *range(111, 119), *range(146, 150), *range(152, 160))
STL = {'Left drive yoke': '左连接座14', 'Right drive yoke': '右连接座14',
       'Motor side plate': '沉头长槽侧板'}


REUSE = {'Bearing holder': '侧置传动支架试样/624双轴承座.stl',
         'Bearing keeper': '侧置传动支架试样/轴承压盖.stl',
         'Lower battery tray': '后滚珠支架试样/电池托架-带分支保险座.stl',
         'Power board carrier': '功率板支架试样/PCB3竖装支架.stl',
         'Encoder adapter carrier': '壳内控制线束试样/PCB4托架-带J402线槽.stl',
         'Encoder adapter retainer': '壳内控制线束试样/PCB4侧压条.stl'}


def rolling_geometry(spec, side):
    n, tangent, axle, hub = wheel_datum(spec, side)
    forward = n.cross(Vec(0., 1., 0.))*spec.inside
    spin = Vec(0., 0., 1.).cross(n)*spec.inside
    return {'side': side, 'n': tuple(n), 'f': tuple(tangent), 'shaft': tuple(axle), 'hub': tuple(hub),
            'straight_axial_mm_per_m': forward.dot(axle)*1000/spec.outside,
            'forward_lever_mm': forward.dot(tangent), 'spin_lever_mm': spin.dot(tangent),
            'spin_axial_mm_per_rad': spin.dot(axle)}


def digest(p):
    return sha256(p.read_bytes()).hexdigest()


def dump(p, data):
    p.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', 'utf8', newline='\n')


def files_for_angle(library, degree, station='center', checked=True):
    if station not in PACK_X:
        raise ValueError(station)
    assembly, result = generate(
        SPEC, library, with_power_board=True, with_harness=True, with_encoder_adapter=True,
        with_encoder_carrier=True, with_controller_harness=True, with_battery_harness=True,
        marking_tabs=True, motor_screen=MotorEnvelope(), rear_caster_shim_mm=1.,
        check_ballast_ties=True, check_power_probes=True, motor_angle_deg=degree,
        ballast_position=station, pulley_fit=PULLEY, flush_drive=True)
    overlaps = {key: value for key, value in result.items()
                if key.endswith('overlaps') and value}
    gaps = result['drive_clearances']
    report = {'degree': degree, 'station': station,
              'min_gap_mm': min(gaps.values()), 'local_gaps_mm': gaps,
              'conflicts': overlaps, 'clear_probe_routes_old_mast': [
                  name for name, hits in result['power_probe_access'].items() if not hits]}
    if not checked:
        return report
    if overlaps or min(gaps.values()) < 1.2:
        raise ValueError(report)
    for k in ('motor', 'pulley_fit', 'service'):
        gap = min(result[k+'_shell_gaps_mm'].values())
        if gap < 1.2:
            raise ValueError((k, gap))
        report[k+'_shell_min_mm'] = gap
    body = [part_from(name, part) for name, part in result['world'].items()]
    bench = {name: part_from(name, data) for name, data in result['bench'].items() if name in STL}
    if degree == DRIVE_ANGLE and station == 'center':
        report['reuse'] = {}
        with TemporaryDirectory(dir=ROOT/'tmp') as temp:
            probe = Path(temp)/'reuse.stl'
            for name, rel in REUSE.items():
                export_stl(part_from(name, result['bench'][name]), probe)
                if digest(probe) != digest(STRUCTURE/rel):
                    raise ValueError('Reused component differs '+rel)
                report['reuse'][rel] = digest(probe)
    database = {p.name: p for p in assembly+body}
    meta = BASE.read_bytes()
    names = [p['name'] for p in json.loads(meta[20:20+int.from_bytes(meta[12:16], 'little')])['nodes']]
    moved = {i: database[names[i]] for i in MESH_INDEX}
    check_meshes([*moved.values(), *bench.values()])
    leads = {k: r for k, r in result['harness'].items() if k in {names[i] for i in range(146, 150)}}
    if len(leads) != 4:
        raise ValueError(list(leads))
    report['leads'] = leads
    return report, result['plate_contours'], moved, bench


def export_stage(stage, library):
    report, contours, moved, bench = files_for_angle(library, DRIVE_ANGLE)
    for name, part in bench.items():
        export_stl(part, stage/(STL[name]+'.stl'))
    # The polyline cut is the through profile. Seat cuts are defined separately.
    export_plate_dxf(contours, stage/'侧板通孔-另铣沉头.dxf')
    input_file = stage/'input.json'
    dump(input_file, {'base': digest(BASE), 'mast': digest(VIEW), 'flat': digest(FACE),
                      'angle': DRIVE_ANGLE, 'pitch': belt_center(), 'geometry': GEOMETRY,
                      'frame': frame_at(SPEC, DRIVE_ANGLE), 'pulley': PULLEY,
                      'max_pack': pack_mesh(battery_pack(PACK_MAXIMUM)),
                      'parts': {i: {'name': p.name, 'origin': tuple(p.mass_center), 'grams': p.mass_g,
                                    **pack_mesh(p)} for i, p in moved.items()}})
    subprocess.run(['node', str(Path(__file__).with_suffix('.mjs')), str(input_file),
                    str(library.resolve())], check=True, cwd=ROOT)
    mesh = stage/'后移网格.json'
    detail = json.loads((stage/'audit.json').read_bytes())
    outputs = [stage/(name+'.stl') for name in STL.values()]
    outputs += [stage/'侧板通孔-另铣沉头.dxf', mesh]
    axes = {key: [rolling_geometry(spec, side) for side in (1, -1)]
            for key, spec in (('original', Spec(wall=2.)), ('rolling', SPEC))}
    if any(abs(q['straight_axial_mm_per_m']) > 1e-7 for q in axes['rolling']):
        raise ValueError('Lateral slip during level straight roll')
    info = {'axes': axes, 'source': digest(BASE), 'mast': digest(VIEW), 'flat': digest(FACE), 'pitch_mm': belt_center(),
            'pulley': PULLEY, 'materials': {n: p.mass_g for n, p in bench.items()},
            **report, 'fixture': detail, 'sha256': {p.name: digest(p) for p in outputs}}
    outputs.append(stage/'后移复核.json')
    dump(outputs[-1], info)
    return outputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, default=LIBRARY)
    parser.add_argument('--write', action='store_true')
    parser.add_argument('--compare', action='store_true', help='Rerun neighbouring angles and cargo stations')
    args = parser.parse_args()
    if not args.library.exists():
        parser.error('Use --library to locate manifold-3d 3.5.5')
    (ROOT/'tmp').mkdir(exist_ok=True)
    with TemporaryDirectory(prefix='drive-13-', dir=ROOT/'tmp') as temp:
        outputs = export_stage(Path(temp), args.library)
        if args.write:
            TARGET.mkdir(parents=True, exist_ok=True)
        if args.compare:
            others = [files_for_angle(args.library, angle, checked=False) for angle in (9, 11, 12, 13, 14, 26)]
            for item in others:
                print(item['degree'], item['min_gap_mm'], list(item['conflicts']))
            for position in ('front', 'rear'):
                sample = files_for_angle(args.library, DRIVE_ANGLE, station=position)
                print(position, sample[0]['min_gap_mm'])
            if args.write:
                dump(TARGET/'角度对照.json', others)
            elif others != json.loads((TARGET/'角度对照.json').read_bytes()):
                raise ValueError('Angle scan changed')
        for p in outputs:
            dest = TARGET/p.name
            if args.write:
                dest.write_bytes(p.read_bytes())
            if dest.read_bytes() != p.read_bytes():
                raise ValueError('Output changed '+str(dest))
            print(p.name, digest(dest)[:10], dest.stat().st_size)


if __name__ == '__main__':
    main()
