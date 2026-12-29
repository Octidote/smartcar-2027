"""Build the side-belt transmission fixture and check its nominal installation."""

import argparse
import json
from math import cos, isfinite, radians, sin
from dataclasses import replace
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from build_ballast_tray import PACK_X, ballast_tie_envelopes, fit_ballast
from build_bar_magnet_mount import trial_assembly
from body_battery_harness import (
    FACTORY_BALANCE, FACTORY_LEAD, LOGIC_POSITIVE, LOGIC_RETURN, battery_fuse_mount, battery_harness_geometry,
    factory_lead_fits,
)
from body_harness_data import (
    CONTROLLER_ENCODER_LEAD, CONTROLLER_GUIDE_XY, CONTROLLER_POWER_LEAD, controller_harness_geometry, encoder_adapter_geometry,
    harness_geometry, rounded_path, tube,
)
from build_mechanical_model import (
    CLIP_CRADLE_TOP, CLIP_MOUNT_X, CLIP_MOUNT_Y, CLIP_THICKNESS, FRAME_BOTTOM, PACK_MAXIMUM, PCB_CENTER, PCB_TOP,
    NOMINAL_SHELL_DIAMETERS_MM, ROOT, TRAY_BOTTOM, TRAY_FLOOR, TRAY_NAME, TRAY_REAR_MOUNT, Part, Spec, Vec,
    battery_pack, body_interface, box, check_meshes, cylinder, export_glb, export_stl, shaft,
)
from check_motor_packaging import (
    BELT_ADJUST_MM, MOTOR_ANGLE_DEG, PCB3_CENTER, PCB3_WITH_HARNESS_MM,
    MotorEnvelope, belt_center, enclosure_gap, side_belt_assembly, side_drive, wheel_datum,
)
from check_pulley_fit import assembly_pulley_fit
from power_board_mount_data import pcb3_mount_geometry
from rear_caster_geometry import (
    NOMINAL_SHIM_MM, SECOND_MOUNT_Y_MM, SHIM_HEIGHTS_MM, SHIM_STACKS_MM,
    rear_caster_clearance, rear_caster_fastener_fit, rear_caster_parts, rear_caster_shim,
)


LIBRARY = ROOT / 'tmp' / 'motor-cad' / 'node_modules' / 'manifold-3d'
GEOMETRY = {
    'plateLo': 16.5, 'plateHi': 19.0, 'earSlots': ((20., -15.), (29., -15.)),
    'boltSpacing': 17., 'motorScrewSlot': 3.4, 'driveBore': 9., 'adjust': BELT_ADJUST_MM, 'pilotSlot': 8.2,
    'seatDiameter': 13.10, 'insertDiameter': 4.0,
    'trayFloor': TRAY_FLOOR, 'trayBottom': TRAY_BOTTOM, 'trayHoles': (6.5, 15.),
}
EXPORTS = {
    'Motor side plate': '皮带侧板试样', 'Bearing holder': '624双轴承座', 'Bearing keeper': '轴承压盖',
    'Left drive yoke': '左侧托架连接座', 'Right drive yoke': '右侧托架连接座', TRAY_NAME: '电池托架_v3试样',
    'Power board carrier': 'PCB3竖装支架', 'Encoder adapter carrier': 'PCB4托架',
    'Encoder adapter retainer': 'PCB4侧压条',
}
ENCODER_INSERTION_TRAVEL_MM = 12
ENCODER_LATERAL_TRAVEL_MM = 32


def pack_mesh(part):
    return {'vertices': [tuple(v) for v in part.vertices], 'faces': part.faces}


def frame_at(spec, motor_angle_deg=MOTOR_ANGLE_DEG):
    n, f, axle, hub = wheel_datum(spec, 1)
    angle = radians(motor_angle_deg)
    u = f * sin(angle) - n * cos(angle)
    v = axle.cross(u).unit()
    return {'origin': tuple(hub), 'u': tuple(u), 'v': tuple(v), 'w': tuple(axle)}


def shaft_hardware(spec):
    for side, label in ((1, 'Left'), (-1, 'Right')):
        _, _, w, hub = wheel_datum(spec, side)
        yield shaft(f'{label} 4 mm wheel shaft', f'{label} drive', 'metal', hub - w * 8, hub + w * 39, 2.0, 4.6)
        for index, offset in enumerate((21.525, 28.575), 1):
            yield cylinder(f'{label} 624 bearing {index}', f'{label} drive', 'metal', hub + w * offset, w,
                           6.5, 5.0, 3.1, 2.0)
        yield cylinder(f'{label} 4 mm shaft collar', f'{label} drive', 'metal', hub + w * 36.3, w, 4.5, 4.0, 1.5, 2.0)


def power_probe_approaches():
    tilt = radians(25)
    directions = {'vertical': Vec(0, 0, 1), 'toward -X': Vec(-sin(tilt), 0, cos(tilt)),
                  'toward +X': Vec(sin(tilt), 0, cos(tilt)), 'toward -Y': Vec(0, -sin(tilt), cos(tilt)),
                  'toward +Y': Vec(0, sin(tilt), cos(tilt))}
    points = {ref: (x, y) for ref, pad, x, y, *_ in body_interface()['pads'] if pad == '1'}
    approaches = {}
    for ref, signal in (('TP201', 'VIN'), ('TP202', '5V'), ('TP203', '3V3'), ('TP204', 'GND')):
        x, y = points[ref]
        tip = Vec(x + PCB_CENTER[0], y + PCB_CENTER[1], PCB_TOP)
        for direction, axis in directions.items():
            name = f'{ref} {signal}, {direction}'
            # Start the cylindrical envelope just above the pad so its tilted rim clears the board plane.
            needle = shaft(name, 'Service tools', 'metal', tip + axis * 0.25, tip + axis * 5, 0.5)
            body = shaft(name, 'Service tools', 'spacer', tip + axis * 5, tip + axis * 30, 3)
            approaches[name] = [pack_mesh(needle), pack_mesh(body)]
    return approaches


def generate(spec, library, with_power_board=False, with_harness=False, with_encoder_adapter=False,
             with_encoder_carrier=False, with_controller_harness=False, with_battery_harness=False,
             ballast_position='center', check_power_probes=False, check_ballast_ties=False,
             core_screen=None, rear_caster_shim_mm=None, motor_screen=None, short_balance_lead=False,
             seat_diameter_mm=GEOMETRY['seatDiameter'], insert_diameter_mm=GEOMETRY['insertDiameter'],
             pulley_fit=None, marking_tabs=False, motor_angle_deg=MOTOR_ANGLE_DEG, flush_drive=False):
    if core_screen is not None and not all((with_power_board, with_harness, with_encoder_adapter,
                                            with_encoder_carrier, with_controller_harness, with_battery_harness)):
        raise ValueError('Core screening requires the complete four-board assembly and its wiring')
    marking_tabs = marking_tabs or core_screen is not None
    motor = motor_screen or MotorEnvelope()
    assembly = side_belt_assembly(fit_ballast(trial_assembly(spec)[0], ballast_position), spec,
                                  motor.body_mm, motor.tail_mm, motor.diameter_mm, pulley_fit=pulley_fit,
                                  motor_angle_deg=motor_angle_deg)
    original_tray = next(part for part in assembly if part.name == TRAY_NAME)
    assembly = [part for part in assembly if part is not original_tray and
                not part.name.endswith(('bearing support allowance', 'new wheel axle'))]
    if with_battery_harness:
        assembly = [part for part in assembly if part.name != 'Battery lead bend allowance']
    rear_caster = []
    if rear_caster_shim_mm is not None:
        assembly = [part for part in assembly if not part.name.startswith('Rear support ')]
        rear_caster = rear_caster_parts(spec, rear_caster_shim_mm)
        assembly.extend(rear_caster)
    ties = list(ballast_tie_envelopes()) if check_ballast_ties else []
    assembly.extend(shaft_hardware(spec))
    pcb_keepout = box('PCB3 with connectors and wires', 'Inner chassis', 'spacer', PCB3_CENTER, PCB3_WITH_HARNESS_MM)
    fixed = [part for part in assembly if not part.group.startswith('Shell') and part.group != 'Outer head' and
             part.name != 'PCB3 power board nominal space']
    obstacles = {part.name: pack_mesh(part) for part in (*fixed, pcb_keepout, battery_pack(PACK_MAXIMUM))}
    pulley_keepouts = {part.name: part for part in fixed if pulley_fit is not None and
                       ('pulley flanges' in part.name or 'belt span' in part.name)}
    motor_moving = {part.name: part for part in fixed if motor_screen is not None and
                    ('encoder motor' in part.name or 'encoder lead bend allowance' in part.name)}
    for shift in (-BELT_ADJUST_MM, BELT_ADJUST_MM):
        for side in (1, -1):
            for part in side_drive(spec, side, belt_center() + shift, motor.body_mm, motor.tail_mm, motor.diameter_mm,
                                   pulley_fit=pulley_fit, motor_angle_deg=motor_angle_deg):
                if any(mark in part.name for mark in ('encoder motor', 'lead bend', 'gearbox shaft', '16T pulley', 'belt span')):
                    name = f'{part.name}, motor adjustment {shift:+} mm'
                    obstacles[name] = pack_mesh(part)
                    if pulley_fit is not None and ('pulley flanges' in part.name or 'belt span' in part.name):
                        pulley_keepouts[name] = part
                    if motor_screen is not None and ('encoder motor' in part.name or 'lead bend' in part.name):
                        motor_moving[name] = part
    geometry = {**GEOMETRY, 'seatDiameter': seat_diameter_mm, 'insertDiameter': insert_diameter_mm}
    request = {'geometry': geometry, 'pitch': belt_center(), 'frame': frame_at(spec, motor_angle_deg), 'tray': pack_mesh(original_tray),
               'obstacles': obstacles, 'flush_drive': flush_drive}
    if motor_screen is not None:
        request['motor_screen'] = list(motor_moving)
    if pulley_fit is not None:
        request['pulley_fit_keepouts'] = list(pulley_keepouts)
    if rear_caster:
        request['rear_caster'] = [part.name for part in rear_caster]
        x, y = TRAY_REAR_MOUNT
        request['rear_caster_holes'] = ((x, y), (x, y + SECOND_MOUNT_Y_MM))
    service_gaps = {}
    harness_lengths = {}
    if with_power_board:
        dimensions, pcb_parts, solder, service = pcb3_mount_geometry(marking_tabs=marking_tabs)
        obstacles.pop(pcb_keepout.name)
        obstacles.update({part.name: pack_mesh(part) for part in (*pcb_parts, *solder)})
        request.update({'power_board': dimensions, 'services': {part.name: pack_mesh(part) for part in service}})
        assembly = [part for part in assembly if part.name != 'PCB3 power board nominal space'] + pcb_parts
        service_gaps = {part.name: round(spec.inside - max(v.length() for v in part.vertices), 3) for part in service}
        if with_harness:
            pcb1 = {part.name: part for part in fixed if part.name.startswith('PCB1 J')}
            adapter, adapter_services, ports, adapter_solder = (
                encoder_adapter_geometry(host_ph=with_controller_harness, marking_tabs=marking_tabs)
                if with_encoder_adapter else ([], {}, None, [])
            )
            pcb3 = {part.name: part for part in pcb_parts}
            leads, splice = harness_geometry(spec, pcb1, pcb3, dimensions['front'], ports, with_encoder_carrier,
                                             motor, motor_angle_deg)
            battery_parts, battery_services = [splice], {}
            if with_battery_harness:
                battery_leads, battery_parts, battery_services = battery_harness_geometry(
                    pcb3, dimensions['front'], short_balance_lead=short_balance_lead)
                leads = battery_leads + leads[2:]
                request['battery_fuse_mount'] = battery_fuse_mount(short_balance_lead)
            if with_controller_harness:
                leads.extend(controller_harness_geometry(pcb3, dimensions['front'], ports))
            request['harness'] = {}
            request['harness_fixture'] = {p.name: pack_mesh(p) for p in [*battery_parts, *adapter]}
            if marking_tabs and with_encoder_adapter:
                marking_tab = next(part for part in adapter if part.name == 'PCB4 marking tab')
                service_gaps[marking_tab.name] = round(spec.inside - max(v.length() for v in marking_tab.vertices), 3)
            request['harness_services'] = {name:pack_mesh(volume) for name,volume in adapter_services.items()}
            request['harness_fixture_services'] = list(adapter_services)
            if battery_services:
                request['harness_services'].update({name: pack_mesh(part) for name, (part, _) in battery_services.items()})
                request['harness_fixture_services'].extend(battery_services)
                request['service_fixture_owner'] = {name: owner for name, (_, owner) in battery_services.items()}
                paired = box('PCB1 J1 paired wire approach', 'Battery harness', 'spacer', Vec(-42, 15, -8), (9, 10, 28))
                request['harness_shared_joint'] = {'leads': [LOGIC_POSITIVE, LOGIC_RETURN], 'mesh': pack_mesh(paired)}
                service_gaps.update({p.name:round(spec.inside-max(v.length() for v in p.vertices),3)
                                     for p in [*battery_parts, *(part for part, _ in battery_services.values())]})
            if with_encoder_carrier:
                board = adapter[0]
                request['encoder_carrier'] = {
                    'center': tuple(board.mass_center), 'size': [hi - lo for lo, hi in board.bounds()],
                    'clip_x': PCB_CENTER[0] + CLIP_MOUNT_X, 'clip_y': CLIP_MOUNT_Y,
                    'clip_top': CLIP_CRADLE_TOP + CLIP_THICKNESS, 'frame_bottom': FRAME_BOTTOM,
                }
                if with_controller_harness:
                    request['encoder_carrier']['controller_guide'] = CONTROLLER_GUIDE_XY
                request['harness_fixture'].update({p.name: pack_mesh(p) for p in adapter_solder})
                lift = ENCODER_INSERTION_TRAVEL_MM
                move = ENCODER_LATERAL_TRAVEL_MM
                request['encoder_board_service'] = {}
                for part in (*adapter, *adapter_solder):
                    # This service fixture uses the straight path of the original, unextended PCB4.
                    if part.name == 'PCB4 marking tab':
                        continue
                    dx, dy, dz = (hi - lo for lo, hi in part.bounds())
                    for stage, offset, size in (
                        ('initial lift', Vec(0, 0, lift / 2), (dx, dy, dz + lift)),
                        ('sideways removal', Vec(0, move / 2, lift), (dx, dy + move, dz)),
                        ('final lift', Vec(0, move, lift + 25), (dx, dy, dz + 50)),
                    ):
                        volume = box(f'{part.name} {stage}', 'Inner harness', 'spacer', part.mass_center + offset, size)
                        request['encoder_board_service'][volume.name] = pack_mesh(volume)
            for ref in ('J1', 'J101', 'J102', 'J103', 'J104', 'J105'):
                name = f'PCB1 {ref}'
                connector = pcb1[f'{name} connector body']
                sx, sy, _ = (hi - lo for lo, hi in connector.bounds())
                x, y, _ = connector.mass_center
                service = box(f'{name} wiring and withdrawal', 'Inner chassis', 'spacer',
                              Vec(x, y, PCB_TOP + 10), (sx + 0.8, sy + 0.8, 20))
                request.setdefault('harness_services', {})[service.name] = pack_mesh(service)
            assembly.extend([*battery_parts, *adapter])
            for lead in leads:
                try:
                    path, length = rounded_path(lead.points, lead.bend)
                except ValueError as e:
                    raise ValueError(f'{lead.name}: {e}') from e
                if with_battery_harness and lead.name in (FACTORY_LEAD, FACTORY_BALANCE):
                    factory_lead_fits(length)
                harness_lengths[lead.name] = {'length_mm': round(length, 1), 'envelope_diameter_mm': lead.radius * 2,
                                              'bend_radius_mm': lead.bend,
                                              'control_points_mm': [[round(a, 3) for a in p] for p in lead.points]}
                wire = tube(lead, path, lead.radius)
                assembly.append(wire)
                reserve = tube(lead, path, lead.radius + 1)
                request['harness'][lead.name] = {'mesh': pack_mesh(reserve), 'own_services': lead.own_services}
                if with_battery_harness and lead.name in (LOGIC_POSITIVE, LOGIC_RETURN):
                    request['harness'][lead.name]['nominal_mesh'] = pack_mesh(wire)
                if with_controller_harness and lead.name == CONTROLLER_POWER_LEAD:
                    request['harness'][lead.name]['guide_fit_mesh'] = pack_mesh(wire)
                service_gaps[lead.name] = round(spec.inside - max(v.length() for v in path) - lead.radius - 1, 3)
    if check_power_probes:
        request['power_probe_approaches'] = power_probe_approaches()
    if ties:
        check_meshes(ties)
        request['ballast_ties'] = {tie.name: pack_mesh(tie) for tie in ties}
        service_gaps.update({tie.name: round(spec.inside - max(v.length() for v in tie.vertices), 3) for tie in ties})
        assembly.extend(ties)
    if core_screen is not None:
        placeholder = next(part for part in assembly if part.name == 'RT1180 module provisional volume')
        sizes, offsets, lift, clearance, slide, final_lift, disconnected, remove_pcb4 = core_screen
        length, width, height = sizes
        dx, dy, dz = offsets
        base = placeholder.bounds()[2][0] + dz
        center = Vec(placeholder.mass_center.x + dx, placeholder.mass_center.y + dy, base + height / 2)
        padded = tuple(size + 2 * clearance for size in sizes)
        body = box('Measured core envelope', 'Core screen', 'chip', center, padded)
        volumes = [body]
        if lift > 0:
            volumes.append(box('Core lift envelope', 'Core screen', 'chip', center + Vec(0, 0, lift / 2),
                               (padded[0], padded[1], padded[2] + lift)))
        slide_x, slide_y = slide
        if slide_x or slide_y:
            volumes.append(box('Core slide envelope', 'Core screen', 'chip',
                               center + Vec(slide_x / 2, slide_y / 2, lift),
                               (padded[0] + abs(slide_x), padded[1] + abs(slide_y), padded[2])))
        if final_lift > 0:
            volumes.append(box('Core final lift envelope', 'Core screen', 'chip',
                               center + Vec(slide_x, slide_y, lift + final_lift / 2),
                               (padded[0], padded[1], padded[2] + final_lift)))
        request['core_screen'] = {part.name: pack_mesh(part) for part in volumes}
        if disconnected:
            request['core_service_disconnected'] = [CONTROLLER_POWER_LEAD, CONTROLLER_ENCODER_LEAD]
        if remove_pcb4:
            request['core_service_disconnected'].extend(part.name for part in (*adapter, *adapter_solder))
            request['core_service_disconnected'].extend(
                lead.name for lead in leads
                if any(service.startswith('Encoder adapter J50') for service in lead.own_services))
            request['core_service_disconnected'].extend(('Encoder adapter left retainer', 'Encoder adapter right retainer'))
            request['core_service_disconnected'].extend(f'Encoder M2 fastener {i}' for i in range(1, 5))
        service_gaps.update({part.name: round(spec.inside - max(vertex.length() for vertex in part.vertices), 3)
                             for part in volumes})
    result = run_solids(request, library)
    result['service_shell_gaps_mm'] = service_gaps
    result['harness'] = harness_lengths
    if motor_screen is not None:
        result['motor_shell_gaps_mm'] = {name: round(enclosure_gap([part], spec), 3)
                                        for name, part in motor_moving.items()}
    if pulley_fit is not None:
        result['pulley_fit_shell_gaps_mm'] = {name: round(enclosure_gap([part], spec), 3)
                                              for name, part in pulley_keepouts.items()}
    if rear_caster:
        gaps, reach = rear_caster_clearance(spec, rear_caster)
        result['rear_caster_shell_gaps_mm'] = {name: round(gap, 3) for name, gap in gaps.items()}
        result['rear_ball_nominal_radial_overlap_mm'] = round(reach, 3)
        result['rear_caster_fastener_fit_mm'] = {
            name: round(value, 3) for name, value in rear_caster_fastener_fit(rear_caster_shim_mm).items()
        }
    return assembly, result


def run_solids(request, library):
    work_dir = ROOT / 'tmp'
    work_dir.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=work_dir, prefix='drive-cad-') as tmp:
        source, output = (Path(tmp) / name for name in ('input.json', 'output.json'))
        source.write_text(json.dumps(request), encoding='utf-8')
        subprocess.run(['node', str(Path(__file__).with_name('drive_mount_solids.mjs')), str(source), str(output),
                        str(library.resolve())], check=True)
        return json.loads(output.read_text(encoding='utf-8'))


def part_from(name, data):
    vertices = [Vec(*vertex) for vertex in data['vertices']]
    origin = vertices[0]
    moment = Vec(0, 0, 0)
    volume6 = 0.0
    for face in data['faces']:
        a = vertices[face[0]] - origin
        for j in range(1, len(face) - 1):
            b = vertices[face[j]] - origin
            c = vertices[face[j + 1]] - origin
            signed = a.dot(b.cross(c))
            volume6 += signed
            moment += (a + b + c) * signed
    if abs(volume6) < 1e-8:
        raise ValueError(f'Cannot compute centre for zero-volume part {name}')
    center = origin + moment * (1 / (4 * volume6))
    if name == 'Power board PCB3':
        return Part(name, 'Power board', 'board', vertices, data['faces'], 14, center)
    if name.startswith(('Encoder M2 ', 'Encoder upper M3 ', 'Encoder lower M3 ')):
        return Part(name, 'Encoder adapter mount', 'metal', vertices, data['faces'], data['volume'] * .00785, center)
    if name.startswith('Encoder M3 spacer'):
        return Part(name, 'Encoder adapter mount', 'metal', vertices, data['faces'], data['volume'] * .0027, center)
    if name.startswith('Encoder adapter '):
        return Part(name, 'Encoder adapter mount', 'drive', vertices, data['faces'], data['volume'] * .00127, center)
    material = 'metal' if 'side plate' in name else 'drive'
    mass = data['volume'] * (0.0027 if material == 'metal' else 0.00127)
    return Part(name, 'Drive mounts', material, vertices, data['faces'], mass, center)


def export_plate_dxf(contours, path):
    records = ['0', 'SECTION', '2', 'HEADER', '9', '$ACADVER', '1', 'AC1015',
               '9', '$INSUNITS', '70', '4', '0', 'ENDSEC', '0', 'SECTION', '2', 'ENTITIES']
    for contour in contours:
        records.extend(('0', 'LWPOLYLINE', '100', 'AcDbEntity', '8', '0', '100', 'AcDbPolyline',
                        '90', str(len(contour)), '70', '1'))
        for x, y in contour:
            records.extend(('10', f'{x:.6f}', '20', f'{y:.6f}'))
    records.extend(('0', 'ENDSEC', '0', 'EOF'))
    path.write_text('\n'.join(records) + '\n', encoding='ascii')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--diameter-mm', type=float, choices=NOMINAL_SHELL_DIAMETERS_MM, default=Spec.diameter)
    parser.add_argument('--wall-mm', type=float, choices=(2., 3.), default=3.)
    parser.add_argument('--motor-envelope-mm', type=float, nargs=3, metavar=('BODY', 'WIRE', 'DIAMETER'),
                        help='Screen a candidate motor and straight rear lead allowance in the full assembly')
    parser.add_argument('--wheel-preload-mm', type=float, default=Spec.tire_preload,
                        help='Nominal compression used to position both non-adjustable side-belt mounts')
    parser.add_argument('--pulley-fit', type=Path, help='Measured pulley fit JSON including both maximum diameters')
    parser.add_argument('--pulley-fit-error-mm', type=float, help='One-sided error used for the pulley fit measurements')
    parser.add_argument('--library', type=Path, default=LIBRARY, help='Path to manifold-3d 3.5.5')
    parser.add_argument('--print-fit-coupons', action='store_true', help='Export the two printer-fit coupons only')
    parser.add_argument('--bearing-seat-mm', type=float, default=GEOMETRY['seatDiameter'],
                        help='Printer-calibrated diameter of the 624 bearing seat')
    parser.add_argument('--yoke-insert-hole-mm', type=float, default=GEOMETRY['insertDiameter'],
                        help='Printer-calibrated hole diameter for the yoke inserts')
    parser.add_argument('--with-power-board', action='store_true', help='Also fit the measured PCB3 and its vertical carrier')
    parser.add_argument('--with-harness', action='store_true', help='Also check wire paths and export an installation model')
    parser.add_argument('--with-encoder-adapter', action='store_true', help='Fit the encoder PCB and check its connector access')
    parser.add_argument('--with-encoder-carrier', action='store_true', help='Fit and export the retaining frame and two edge clamps')
    parser.add_argument('--with-controller-harness', action='store_true', help='Check the J402 and J503 leads to the core volume')
    parser.add_argument('--with-battery-harness', action='store_true', help='Fit XT30 battery disconnect and two inline fuse holders')
    parser.add_argument('--marking-tabs', action='store_true',
                        help='Check the current PCB3/PCB4 QR tabs with the complete harness installed')
    parser.add_argument('--short-balance-lead', action='store_true', help='Park the balance plug closer to the factory wire exit')
    parser.add_argument('--rear-caster-shim-mm', type=float, choices=SHIM_STACKS_MM,
                        help='Fit the printable rear caster with this shim stack')
    parser.add_argument('--check-power-probes', action='store_true',
                        help='Report PCB1 scope probe access with the sphere open and full battery harness fitted')
    parser.add_argument('--ballast-position', choices=tuple(PACK_X), default='center')
    parser.add_argument('--check-ballast-ties', action='store_true',
                        help='Check both ballast ties with the full battery and control harness')
    parser.add_argument('--output', type=Path, help='Write the installation GLB and millimetre STL files')
    parser.add_argument('--core-envelope-mm', type=float, nargs=3, metavar=('LENGTH', 'WIDTH', 'HEIGHT'),
                        help='Screen a measured core module or service envelope against the loaded assembly')
    parser.add_argument('--core-offset-mm', type=float, nargs=3, default=(0, 0, 0), metavar=('X', 'Y', 'Z'))
    parser.add_argument('--core-lift-mm', type=float, default=0.0, help='Required straight upward service travel')
    parser.add_argument('--core-clearance-mm', type=float, default=0.25, help='Allowance on each envelope face')
    parser.add_argument('--core-slide-mm', type=float, nargs=2, default=(0, 0), metavar=('X', 'Y'),
                        help='Horizontal travel after the first lift, along one axis')
    parser.add_argument('--core-final-lift-mm', type=float, default=0.0, help='Further upward travel after the slide')
    parser.add_argument('--core-disconnect-leads', action='store_true',
                        help='Screen service after parking the unplugged J402 and J503 core leads clear')
    parser.add_argument('--core-remove-pcb4', action='store_true',
                        help='Screen service after lifting PCB4 out of its carrier and parking its cables')
    args = parser.parse_args()
    if args.print_fit_coupons:
        if args.output is None or args.output.exists() or not args.library.is_dir():
            parser.error('Use --output with a new directory and install manifold-3d for coupon export')
        coupons = run_solids({'print_fit_coupons': True}, args.library)
        args.output.mkdir(parents=True)
        export_stl(part_from('624 bearing fit coupon', coupons['624 bearing fit coupon']),
                   args.output / '624轴承座配合试片.stl')
        export_stl(part_from('M3 insert fit coupon', coupons['M3 insert fit coupon']),
                   args.output / 'M3热熔螺母配合试片.stl')
        return 0
    if not (13.05 <= args.bearing_seat_mm <= 13.2 and 3.8 <= args.yoke_insert_hole_mm <= 4.2):
        parser.error('Use a bearing seat between 13.05 and 13.20 mm and an insert hole between 3.80 and 4.20 mm')
    if (args.pulley_fit is None) != (args.pulley_fit_error_mm is None):
        parser.error('Supply both --pulley-fit and --pulley-fit-error-mm')
    pulley_fit = None
    if args.pulley_fit is not None:
        try:
            pulley_fit = assembly_pulley_fit(args.pulley_fit, args.pulley_fit_error_mm)
        except (KeyError, OSError, TypeError, ValueError) as error:
            parser.error(f'Cannot use pulley fit: {error}')
    motor_screen = None
    if args.motor_envelope_mm is not None:
        body, tail, diameter = args.motor_envelope_mm
        if not (0 < body <= 120 and 0 < tail <= 40 and 0 < diameter <= 60):
            parser.error('Use positive finite motor dimensions in millimetres, within the assembly envelope')
        motor_screen = MotorEnvelope(body, tail, diameter)
    core_screen = None
    if args.core_envelope_mm is not None:
        values = (*args.core_envelope_mm, *args.core_offset_mm, args.core_lift_mm, args.core_clearance_mm,
                  *args.core_slide_mm, args.core_final_lift_mm)
        if not all(isfinite(value) for value in values) or not (
                all(0 < value <= 240 for value in args.core_envelope_mm) and
                all(abs(value) <= 120 for value in args.core_offset_mm) and
                0 <= args.core_lift_mm <= 120 and 0 <= args.core_clearance_mm <= 5 and
                all(abs(value) <= 120 for value in args.core_slide_mm) and
                not all(args.core_slide_mm) and 0 <= args.core_final_lift_mm <= 120):
            parser.error('Check core dimensions, offsets, lifts and clearance, and slide on only one axis')
        if args.core_remove_pcb4 and not args.core_disconnect_leads:
            parser.error('--core-remove-pcb4 requires --core-disconnect-leads')
        core_screen = (args.core_envelope_mm, args.core_offset_mm, args.core_lift_mm, args.core_clearance_mm,
                       args.core_slide_mm, args.core_final_lift_mm, args.core_disconnect_leads, args.core_remove_pcb4)
    elif any((*args.core_slide_mm, args.core_final_lift_mm, args.core_disconnect_leads, args.core_remove_pcb4)):
        parser.error('Core service options require --core-envelope-mm')
    if not args.library.is_dir():
        parser.error('Install manifold-3d 3.5.5 or pass its directory in --library')
    if not 0 <= args.wheel_preload_mm <= 1.5:
        parser.error('--wheel-preload-mm must be between 0 and 1.5 mm')
    spec = Spec(diameter=args.diameter_mm, wall=args.wall_mm, tire_preload=args.wheel_preload_mm)
    custom_yoke_geometry = (spec.diameter != Spec.diameter or spec.tire_preload != Spec.tire_preload or
                            args.yoke_insert_hole_mm != GEOMETRY['insertDiameter'])
    export_yokes = custom_yoke_geometry or spec.wall != 2.0
    export_holder = args.bearing_seat_mm != GEOMETRY['seatDiameter']
    with_battery_harness = (args.with_battery_harness or args.marking_tabs or args.short_balance_lead or args.check_power_probes or args.check_ballast_ties or
                            core_screen is not None or motor_screen is not None or pulley_fit is not None)
    with_controller_harness = args.with_controller_harness or with_battery_harness
    with_encoder_carrier = args.with_encoder_carrier or with_controller_harness
    with_encoder_adapter = args.with_encoder_adapter or with_encoder_carrier
    with_harness = args.with_harness or with_encoder_adapter
    with_power_board = args.with_power_board or with_harness
    marking_tabs = args.marking_tabs or core_screen is not None
    if args.output and (custom_yoke_geometry or export_holder or (with_power_board and export_yokes) or
                        args.rear_caster_shim_mm is not None or motor_screen or pulley_fit is not None or
                        args.short_balance_lead or marking_tabs) and args.output.exists():
        parser.error('Use a new output directory for a changed assembly or PCB marking tabs')
    assembly, result = generate(spec, args.library, with_power_board, with_harness, with_encoder_adapter,
                                with_encoder_carrier, with_controller_harness, with_battery_harness,
                                ballast_position=args.ballast_position, check_power_probes=args.check_power_probes,
                                check_ballast_ties=args.check_ballast_ties, core_screen=core_screen,
                                rear_caster_shim_mm=args.rear_caster_shim_mm, motor_screen=motor_screen,
                                short_balance_lead=args.short_balance_lead, seat_diameter_mm=args.bearing_seat_mm,
                                insert_diameter_mm=args.yoke_insert_hole_mm, pulley_fit=pulley_fit, marking_tabs=marking_tabs)
    world = [part_from(name, data) for name, data in result['world'].items()]
    bench = [part_from(name, data) for name, data in result['bench'].items()]
    gaps = {part.name: round(spec.inside - max(vertex.length() for vertex in part.vertices), 3) for part in world}
    print(json.dumps({'nominal_shell_diameter_mm': spec.diameter, 'wall_mm': spec.wall,
                      'pcb_marking_tabs_included': marking_tabs,
                      'wheel_preload_mm': spec.tire_preload,
                      'bearing_seat_mm': args.bearing_seat_mm, 'yoke_insert_hole_mm': args.yoke_insert_hole_mm,
                      'ballast_position': args.ballast_position,
                      'shell_gaps_mm': gaps, 'overlap_mm3': result['overlaps'],
                      'service_shell_gaps_mm': result['service_shell_gaps_mm'],
                      **({'pulley_plane_from_motor_face_mm': pulley_fit[0], 'pulley_fit_overlaps_mm3': result['pulley_fit_overlaps'],
                          'pulley_fit_shell_gaps_mm': result['pulley_fit_shell_gaps_mm']} if pulley_fit is not None else {}),
                      **({'motor_envelope_mm': vars(motor_screen), 'motor_shell_gaps_mm': result['motor_shell_gaps_mm'],
                          'motor_overlaps_mm3': result['motor_overlaps']}
                         if motor_screen is not None else {}),
                      **({'rear_caster_shim_mm': args.rear_caster_shim_mm,
                          'rear_ball_nominal_radial_overlap_mm': result['rear_ball_nominal_radial_overlap_mm'],
                          'rear_caster_fastener_fit_mm': result['rear_caster_fastener_fit_mm'],
                          'rear_caster_shell_gaps_mm': result['rear_caster_shell_gaps_mm']}
                         if args.rear_caster_shim_mm is not None else {}),
                      **({'harness_lengths_mm': {name: wire['length_mm'] for name, wire in result['harness'].items()},
                          'harness_overlaps_mm3': result['harness_overlaps']} if with_harness else {}),
                      **({'power_probe_access': result['power_probe_access']} if args.check_power_probes else {}),
                      **({'ballast_tie_overlaps_mm3': result['ballast_tie_overlaps']} if args.check_ballast_ties else {}),
                      **({'core_screen_overlaps_mm3': result['core_screen_overlaps'],
                          'core_service_disconnected': args.core_disconnect_leads,
                          'core_service_pcb4_removed': args.core_remove_pcb4} if core_screen is not None else {}),
                      'print_and_plate_mass_g': {part.name: round(part.mass_g, 2) for part in bench}}, indent=2))
    if (result['overlaps'] or result.get('harness_overlaps') or result.get('motor_overlaps') or result.get('ballast_tie_overlaps') or
            result.get('pulley_fit_overlaps') or
            result['core_screen_overlaps'] or
            min(*gaps.values(), *result['service_shell_gaps_mm'].values(),
                *result.get('rear_caster_shell_gaps_mm', {}).values(), *result.get('motor_shell_gaps_mm', {}).values(),
                *result.get('pulley_fit_shell_gaps_mm', {}).values()) < 0.5):
        return 1
    check_meshes(world + bench)
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
        if args.rear_caster_shim_mm is not None:
            bracket = rear_caster_parts(spec, NOMINAL_SHIM_MM)[0]
            export_stl(replace(bracket, vertices=[Vec(v.x, -v.y, -v.z) for v in bracket.vertices],
                               mass_center=Vec(bracket.mass_center.x, -bracket.mass_center.y, -bracket.mass_center.z)),
                       args.output / '后滚珠调节支架.stl')
            for thickness in SHIM_HEIGHTS_MM:
                export_stl(rear_caster_shim(thickness), args.output / f'后滚珠垫片_{thickness:g}mm.stl')
            if with_power_board and not with_battery_harness:
                tray = next(part for part in bench if part.name == TRAY_NAME)
                export_stl(tray, args.output / '电池托架-带后滚珠第二孔.stl')
        manufactured = [part for part in bench if part.name == 'Power board carrier'] if with_power_board else bench
        if with_power_board and export_holder:
            holder = next(part for part in bench if part.name == 'Bearing holder')
            export_stl(holder, args.output / (EXPORTS[holder.name] + '.stl'))
        if with_harness:
            check_meshes([part for part in assembly if part.group == 'Inner harness'])
            model = '珠走玉盘-编码器转接装配.glb' if with_encoder_adapter else '珠走玉盘-壳内线束试装.glb'
            if with_encoder_carrier:
                model = '珠走玉盘-PCB4托架试装.glb'
            if with_controller_harness:
                model = '珠走玉盘-壳内控制线束试装.glb'
            if with_battery_harness:
                model = '珠走玉盘-电池分支装配.glb'
                tray = next(part for part in bench if part.name == TRAY_NAME)
                export_stl(tray, args.output / '电池托架-带分支保险座.stl')
            elif with_encoder_carrier:
                for part in bench:
                    if part.group == 'Encoder adapter mount':
                        title = EXPORTS[part.name]
                        if with_controller_harness and part.name == 'Encoder adapter carrier':
                            title = 'PCB4托架-带J402线槽'
                        export_stl(part, args.output / (title + '.stl'))
            if export_yokes:
                for part in bench:
                    if part.name in ('Left drive yoke', 'Right drive yoke'):
                        export_stl(part, args.output / (EXPORTS[part.name] + '.stl'))
            export_glb(assembly + world, args.output / model)
            data = {'nominal_shell_diameter_mm': spec.diameter, 'shell_wall_mm': spec.wall,
                    'wheel_preload_mm': spec.tire_preload, 'extra_radius_mm': 1,
                    'pcb_marking_tabs_included': marking_tabs,
                    **({'pulley_plane_from_motor_face_mm': pulley_fit[0]} if pulley_fit is not None else {}),
                    'ballast_position': args.ballast_position,
                    **({'short_balance_lead': True} if args.short_balance_lead else {}),
                    **({'motor_envelope_mm': vars(motor_screen)} if motor_screen is not None else {}),
                    **({'encoder_board_initial_lift_mm': ENCODER_INSERTION_TRAVEL_MM,
                        'encoder_board_lateral_removal_mm': ENCODER_LATERAL_TRAVEL_MM}
                       if with_encoder_carrier and not marking_tabs else {}),
                    'routes': {name: {**lead, 'shell_clearance_with_extra_radius_mm': result['service_shell_gaps_mm'][name]}
                               for name, lead in result['harness'].items()}}
            (args.output / '线束路径.json').write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
            return 0
        for part in manufactured:
            export_stl(part, args.output / (EXPORTS[part.name] + '.stl'))
        if with_power_board and export_yokes:
            for part in bench:
                if part.name in ('Left drive yoke', 'Right drive yoke'):
                    export_stl(part, args.output / (EXPORTS[part.name] + '.stl'))
        if not with_power_board:
            export_plate_dxf(result['plate_contours'], args.output / '皮带侧板加工轮廓.dxf')
        model = '珠走玉盘-功率板竖装试样.glb' if with_power_board else '珠走玉盘-侧置传动支架试装.glb'
        export_glb(assembly + world, args.output / model)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
