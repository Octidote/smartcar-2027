// Complete the local 3.3 V and I2C connections around the LDO and LSM6DSV16X.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内原理图与 PCB1 的关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(i => [i.getState_Designator(), i]));
const plane = await eda.pcb_PrimitivePour.getAll('GND', 15);
const start = await eda.pcb_Drc.check(true, false, true);
const disconnected = drc => drc.find(g => g.name === 'Connection Error');
const count = drc => disconnected(drc)?.count ?? 0;
const counts = (drc) => new Map((disconnected(drc)?.list ?? []).map(g => [g.name, g.count]));
const rail = 'P3V3_IMU';
const ground = 'GND';
const before = counts(start);
const railRatlinesBefore = await eda.pcb_Document.getRatlines({net: rail, page: 1, pageSize: 30});
if (plane.length !== 1 || before.has('P5V') || before.get('IMU_SCL') !== 2 ||
    before.get('IMU_SDA') !== 2 || start.some(g => g.name !== 'Connection Error')) {
    throw Error('壳内逻辑供电布线基线不符 '+JSON.stringify({plane:plane.length, groups:start.map(item=>item.name), nets:Object.fromEntries(before)}));
}

const moves = {
    C8: [-10.4, -11.10, 180],
    C9: [-8.30, -11.71, 90],
    C10: [-5.35, -11.38, 0],
    R6: [-8.34, -16.42, 180],
    R7: [-12.93, -11.00, 0],
};
const top = 1, signal = 16, bottom = 2;
const vias = {
    ldo: [rail, -8.95, -13.32], vddIO: [rail, -5.65, -10.68],
    cs: [rail, -7.87, -15.40], sclSupply: [rail, -10.08, -16.42], sdaSupply: [rail, -12.18, -10.16],
    gLdo: [ground, -10.77, -11.87], gVdd: [ground, -7.58, -11.20],
    gVddIO: [ground, -4.70, -12.27], gU2North: [ground, -7.12, -11.98], gU2East: [ground, -4.76, -14.44],
    sdaPullup: ['IMU_SDA', -13.68, -11.94], sdaU2: ['IMU_SDA', -5.95, -15.58],
};
const routes = [
    [rail, top, .36, 'C8.1', [-9.70, -12.03], 'U3.5'],
    [rail, top, .27, 'U3.5', 'ldo'],
    [rail, top, .27, 'U3.5', [-8.54, -12.60], 'U2.8'],
    [rail, top, .24, 'C9.1', 'U2.8'],
    [rail, top, .20, 'U2.5', [-6.33, -11.92], 'C10.1', 'vddIO'],
    [rail, top, .18, 'U2.12', [-7.33, -14.88], 'cs'],
    [rail, top, .23, 'R6.2', 'sclSupply'],
    [rail, top, .23, 'R7.2', 'sdaSupply'],
    [rail, signal, .45, 'ldo', [-8.95, -14.32], 'cs'],
    [rail, signal, .35, 'ldo', [-8.95, -12.64], [-8.36, -12.05], [-8.36, -10.58],
        [-7.72, -9.94], [-6.39, -9.94], 'vddIO'],
    [rail, signal, .35, 'ldo', [-9.58, -13.95], [-9.58, -15.80], 'sclSupply'],
    [rail, signal, .35, 'ldo', [-8.95, -12.56], [-11.35, -10.16], 'sdaSupply'],

    [ground, top, .28, 'C8.2', 'gLdo'],
    [ground, top, .25, 'C9.2', 'gVdd'],
    [ground, top, .25, 'C10.2', 'gVddIO'],
    [ground, top, .20, 'U2.6', 'U2.7', [-7.33, -12.19], 'gU2North'],
    [ground, top, .20, 'U2.3', 'U2.2', 'U2.1', 'gU2East'],

    ['IMU_SCL', top, .18, 'U2.13', [-6.83, -15.67], 'R6.1'],
    ['IMU_SDA', top, .18, 'U2.14', [-6.33, -15.20], 'sdaU2'],
    ['IMU_SDA', top, .20, 'R7.1', 'sdaPullup'],
    ['IMU_SDA', bottom, .20, 'sdaPullup', [-11.95, -11.94], [-11.23, -12.66], [-11.23, -15.14],
        [-10.72, -15.65], [-8.93, -15.65], [-8.49, -16.09], [-6.46, -16.09], 'sdaU2'],
];
const coord = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
const pads = new Map();
const savedPoses = [], tracks = [], holes = [];
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
function spot(point, net) {
    if (Array.isArray(point)) return point.map(coord);
    const via = vias[point];
    if (via?.[0] === net) return via.slice(1).map(coord);
    const pad = pads.get(point);
    if (pad?.net !== net) throw Error(`端点网络不符 ${point} ${net}`);
    return [pad.x, pad.y];
}
try {
    for (const [ref, [x, y, rotation]] of Object.entries(moves)) {
        const part = parts.get(ref);
        const id = part.getState_PrimitiveId();
        savedPoses.push([id, part.getState_X(), part.getState_Y(), part.getState_Rotation()]);
        if (!await eda.pcb_PrimitiveComponent.modify(id, {x: coord(x), y: coord(y), rotation})) throw Error(`移动失败 ${ref}`);
    }
    for (const ref of ['U2', 'U3', ...Object.keys(moves)]) {
        for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId())) {
            pads.set(`${ref}.${pad.padNumber}`, pad);
        }
    }
    for (const [name, [net, x, y]] of Object.entries(vias)) {
        const via = await eda.pcb_PrimitiveVia.create(net, coord(x), coord(y), 12, 24);
        if (via?.getState_Net() !== net) throw Error(`过孔未写入 ${name}`);
        holes.push(via);
    }
    for (const [net, layer, width, ...points] of routes) {
        const [first, ...rest] = points.map(p => spot(p, net));
        const shape = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        const track = await eda.pcb_PrimitivePolyline.create(net, layer, shape, width / .0254, false);
        if (track?.getState_Net() !== net) throw Error(`走线未写入 ${net} ${points.at(-1)}`);
        tracks.push(track);
    }
    await rebuild();
    const drc = await eda.pcb_Drc.check(true, false, true);
    const issues = drc.filter(g => g.name !== 'Connection Error').flatMap(g => g.list.flatMap(item =>
        item.list.map(i => [g.name, i.obj1?.suffix, i.obj2?.suffix, i.explanation?.param?.minDistance])));
    if (issues.length) throw Error(JSON.stringify(issues));
    const after = counts(drc);
    if (after.has('IMU_SCL') || after.has('IMU_SDA') ||
        before.get(rail) - after.get(rail) < 7 || before.get(ground) - after.get(ground) < 8) {
        throw Error(JSON.stringify({before: Object.fromEntries(before), after: Object.fromEntries(after)}));
    }
    const localRefs = new Set(['U2', 'U3', 'C8', 'C9', 'C10', 'R6', 'R7']);
    const unconnected = (disconnected(drc)?.list ?? []).flatMap(group => group.list.flatMap(issue =>
        [issue.obj1?.suffix, issue.obj2?.suffix].filter(label => /[)]: [A-Z]+[0-9]+_/.test(label ?? ''))))
        .filter(label => localRefs.has(label.match(/[)]: ([A-Z]+[0-9]+)_/)[1]) &&
            !label.startsWith('(IMU_INT1)') && !label.startsWith(`(${rail})`));
    if (unconnected.length) throw Error('IMU 本地焊盘未连通 '+JSON.stringify(unconnected));

    // A connected cluster can still have a ratline from one of its pads to an
    // external pad. The rail must lose one gap for each additional local pad.
    const localPower = [...pads.values()].filter(pad => pad.net === rail);
    const railRatlinesAfter = await eda.pcb_Document.getRatlines({net: rail, page: 1, pageSize: 30});
    if (railRatlinesBefore.total - railRatlinesAfter.total !== localPower.length - 1) {
        throw Error('IMU 板上电源网络的连通数不符');
    }
    if (!await eda.pcb_Document.save()) throw Error('IMU 走线保存失败');
    return {tracks: tracks.length, vias: holes.length, before: count(start), after: count(drc),
        railOpen: after.get(rail), remaining: Object.fromEntries(after)};
} catch (error) {
    if (tracks.length && !await eda.pcb_PrimitivePolyline.delete(tracks)) throw Error(`IMU 走线回退失败 ${error}`);
    if (holes.length && !await eda.pcb_PrimitiveVia.delete(holes)) throw Error(`IMU 过孔回退失败 ${error}`);
    for (const [id, x, y, rotation] of savedPoses) {
        if (!await eda.pcb_PrimitiveComponent.modify(id, {x, y, rotation})) throw Error(`IMU 器件位置回退失败 ${error}`);
    }
    await rebuild();
    throw error;
}
