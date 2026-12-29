"""Battery disconnect, independently fused branches, and their in-sphere datums."""

from body_harness_data import Lead
from build_mechanical_model import PACK_MAXIMUM, PACK_NOMINAL, PCB_CENTER, PCB_TOP, Vec, box, body_interface


GROUP = 'Battery harness'
FUSE_X = -71.
FUSE_Y = 13.
FUSE_BOTTOM = -22.
FUSE_TOP = FUSE_BOTTOM + 48.
DISCONNECT_CENTER = Vec(-74, -24, -53)
DISCONNECT = 'Battery XT30 mated pair'
BALANCE_PLUG = 'Battery XH4 balance plug parked'
SPLICE = 'Insulated battery branch junction'
MOTOR_FUSE = 'Motor branch inline fuse holder'
LOGIC_FUSE = 'Logic branch inline fuse holder'
LOGIC_POSITIVE = 'Logic fuse to PCB1 J1 positive'
LOGIC_RETURN = 'Battery junction to PCB1 J1 return'
FACTORY_LEAD = 'Battery factory pigtail to XT30'
FACTORY_BALANCE = 'Battery factory balance lead to parking point'
FACTORY_LEAD_MM = 45.0
FUSE_MOUNT_TOP = -9.
BALANCE_CENTER = Vec(-56.5, 10, -32)
SHORT_BALANCE_CENTER = Vec(-56.5, 7.5, -34)
BALANCE_PLUG_MM = (11, 8, 6)


def battery_fuse_mount(short_balance_lead=False):
    mount = {'x': FUSE_X, 'y': FUSE_Y, 'top': FUSE_MOUNT_TOP, 'disconnect': tuple(DISCONNECT_CENTER)}
    if short_balance_lead:
        p = SHORT_BALANCE_CENTER
        mount['balance_ledge'] = (p.x - BALANCE_PLUG_MM[0] / 2, p.y, p.z - BALANCE_PLUG_MM[2] / 2)
    return mount


def factory_lead_required_mm(length, pack_length_mm):
    # The pack is centred along X; its factory wires leave the rear end.
    return length + (PACK_MAXIMUM[0] - pack_length_mm) / 2


def factory_lead_fits(length):
    if factory_lead_required_mm(length, PACK_NOMINAL[0]) >= FACTORY_LEAD_MM:
        raise ValueError('The nominal installed route exceeds the untouched factory battery lead length.')


def battery_harness_geometry(pcb3, pcb3_front, short_balance_lead=False, *, j1_pads=None):
    center = pcb3['PCB3 J401 body'].mass_center
    plug = Vec(pcb3_front + 21, center.y, center.z)
    if j1_pads is None:
        j1_pads = {pin: (x, y) for ref, pin, x, y, *_ in body_interface()['pads'] if ref == 'J1'}
    j1 = {pin: Vec(x + PCB_CENTER[0], y, PCB_TOP + 9.8) for pin, (x, y) in j1_pads.items()}
    if set(j1) != {'1', '2'} or abs((j1['1'] - j1['2']).length() - 2.5) > 0.05:
        raise ValueError('PCB1 J1 geometry changed; check the logic branch terminals.')
    balance = SHORT_BALANCE_CENTER if short_balance_lead else BALANCE_CENTER
    balance_entry = (balance.x, balance.y, balance.z - BALANCE_PLUG_MM[2] / 2)
    balance_points = ((-51.5, -1, -44), (balance.x, -1, -44), (balance.x, balance.y, -44), balance_entry)
    parts = [
        box(DISCONNECT, GROUP, 'battery', DISCONNECT_CENTER, (21, 10.5, 5.5)),
        box(SPLICE, GROUP, 'chip', Vec(-73, 17.5, -39.5), (14, 13, 7)),
        box(BALANCE_PLUG, GROUP, 'spacer', balance, BALANCE_PLUG_MM),
    ]
    disconnect_service = 'Battery XT30 plug release'
    service = {disconnect_service: (
        box(disconnect_service, GROUP, 'spacer', Vec(-62, -24, -53), (24, 14, 9)), DISCONNECT,
    )}
    for name, side in ((MOTOR_FUSE, -1), (LOGIC_FUSE, 1)):
        parts.append(box(name, GROUP, 'chip', Vec(FUSE_X, side * FUSE_Y, (FUSE_BOTTOM + FUSE_TOP) / 2), (16, 16, 48)))
        access = name + ' cap access'
        service[access] = (box(access, GROUP, 'spacer', Vec(FUSE_X, side * FUSE_Y, 25), (18, 18, 46)), name)
    leads = [
        Lead(FACTORY_LEAD, 'battery', 2.9, 5.5, (
            (-51.5, 7, -53), (-57.5, 7, -53), (-57.5, -24, -53), (-63.5, -24, -53)), (disconnect_service,)),
        Lead(FACTORY_BALANCE, 'spacer', 1.8, 4., balance_points),
        Lead('Battery XT30 to branch junction', 'battery', 2.9, 7., (
            (-84.5, -24, -53), (-94, -24, -53), (-94, 17.5, -44), (-80, 17.5, -40)), (SPLICE,)),
        Lead('Battery junction to motor fuse', 'battery', 1.3, 6.5, (
            (-79, 13, -36), (-87, 13, -29), (-86, -13, -32), (FUSE_X, -FUSE_Y, -32), (FUSE_X, -FUSE_Y, FUSE_BOTTOM)), (SPLICE,)),
        Lead('Battery junction to logic fuse', 'pulley', .95, 6., (
            (-74, 20, -36), (-71, 13, -30), (FUSE_X, FUSE_Y, FUSE_BOTTOM)), (SPLICE,)),
        Lead('Motor fuse to PCB3 J401 positive', 'battery', 1.3, 9., (
            (FUSE_X, -FUSE_Y, FUSE_TOP), (-71, -13, 43), (-48, -2.5, 28), (70, -2.5, 28),
            (70, -2.5, plug.z), (plug.x, -2.5, plug.z)),
            (MOTOR_FUSE + ' cap access', 'PCB3 J401 wiring and withdrawal')),
        Lead('Battery junction to PCB3 J401 return', 'battery', 1.3, 9., (
            (-72, 24, -36), (-69, 26, -23), (-69, 26, -11), (-59, 26, 0), (-59, 2.5, 11), (-59, 2.5, 28),
            (70, 2.5, 28), (70, 2.5, plug.z), (plug.x, 2.5, plug.z)), (SPLICE, 'PCB3 J401 wiring and withdrawal')),
        Lead(LOGIC_POSITIVE, 'pulley', .95, 6., (
            (FUSE_X, FUSE_Y, FUSE_TOP), (-71, 13, 37), (-48, 13, 30), (j1['1'].x, j1['1'].y, 15), j1['1']),
            (LOGIC_FUSE + ' cap access', 'PCB1 J1 wiring and withdrawal')),
        Lead(LOGIC_RETURN, 'pulley', .95, 6., (
            (-67, 21, -36), (-56, 28, -27), (-56, 28, 4), (j1['2'].x, 28, 4),
            (j1['2'].x, j1['2'].y, 4), j1['2']), (SPLICE, 'PCB1 J1 wiring and withdrawal')),
    ]
    return leads, parts, service
