// Route the J106 host harness into the existing LSM6DSV16X circuits on PCB1.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内原理图与 PCB1 的关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');

const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(part => [part.getState_Designator(), part]));
const connector = parts.get('J106');
if (!connector) throw Error('缺少 J106 接口');
const coord = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
const top = 1, bottom = 2;
const sda = 'IMU_SDA', scl = 'IMU_SCL', interrupt = 'IMU_INT1', ground = 'GND';
const vias = {
    ground: [ground, -15.6, -12.46, 24],
    clockHost: [scl, -16.6, -12.55, 24],
    clockImu: [scl, -7.59, -17.55, 24],
    dataHost: [sda, -17.6, -9.55, 24],
    interruptHost: [interrupt, -18.60, -8.47, 24],
    interruptImu: [interrupt, -4.98, -12.93, 20],
};
const routes = [
    [ground, top, .30, 'J106.1', 'ground'],
    [scl, top, .22, 'J106.2', 'clockHost'],
    [scl, bottom, .22, 'clockHost', [-14.80, -14.35], [-13.48, -14.35],
        [-13.48, -16.60], [-12.53, -17.55], 'clockImu'],
    [scl, top, .22, 'clockImu', 'R6.1'],
    [sda, top, .22, 'J106.3', 'dataHost'],
    [sda, bottom, .22, 'dataHost', [-16.0, -9.55], [-13.68, -11.87], [-13.68, -11.94]],
    [interrupt, top, .22, 'J106.4', 'interruptHost'],
    [interrupt, bottom, .22, 'interruptHost', [-7.53, -8.47], [-6.33, -9.67],
        [-6.33, -11.58], 'interruptImu'],
    [interrupt, top, .18, 'U2.4', 'interruptImu'],
];
const id = connector.getState_PrimitiveId();
const before = {x: connector.getState_X(), y: connector.getState_Y(), rotation: connector.getState_Rotation()};
const traces = [], holes = [];
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
const problems = (drc) => drc.flatMap(group => group.list.flatMap(item => item.list.map(issue => [
    group.name, item.name, issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance,
])));

const drcBefore = await eda.pcb_Drc.check(true, false, true);
if (!drcBefore.some(group => group.list.some(item => item.name === interrupt))) {
    if (drcBefore.length) throw Error('PCB 基线异常 ' + JSON.stringify(problems(drcBefore)));
    return {alreadyRouted: true};
}

try {
    if (!await eda.pcb_PrimitiveComponent.modify(id, {x: coord(-17.1), y: coord(-12.35), rotation: 180})) {
        throw Error('接口位置调整失败');
    }
    const pads = new Map();
    for (const ref of ['J106', 'U2', 'R6']) {
        for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId())) {
            pads.set(ref + '.' + pad.padNumber, pad);
        }
    }
    function endpoint(point, net) {
        if (Array.isArray(point)) return point.map(coord);
        if (vias[point]?.[0] === net) return vias[point].slice(1, 3).map(coord);
        const pad = pads.get(point);
        if (pad?.net !== net) throw Error('端点网络不符 ' + point);
        return [pad.x, pad.y];
    }
    for (const [name, [net, x, y, diameter]] of Object.entries(vias)) {
        const via = await eda.pcb_PrimitiveVia.create(net, coord(x), coord(y), 12, diameter);
        if (via?.getState_Net() !== net) throw Error('未放置过孔 ' + name);
        holes.push(via);
    }
    for (const [net, layer, width, ...points] of routes) {
        const [first, ...rest] = points.map(point => endpoint(point, net));
        const shape = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        const trace = await eda.pcb_PrimitivePolyline.create(net, layer, shape, width / .0254, false);
        if (trace?.getState_Net() !== net) throw Error('未布通 ' + net);
        traces.push(trace);
    }
    await rebuild();
    const drc = await eda.pcb_Drc.check(true, false, true);
    if (drc.length) throw Error(JSON.stringify(problems(drc)));
    if (!await eda.pcb_Document.save()) throw Error('壳内 PCB 未保存');
    return {locationMm: [-17.1, -12.35], tracks: traces.length, vias: holes.length, drc: 0};
} catch (error) {
    if (traces.length) await eda.pcb_PrimitivePolyline.delete(traces);
    if (holes.length) await eda.pcb_PrimitiveVia.delete(holes);
    await eda.pcb_PrimitiveComponent.modify(id, before);
    await rebuild();
    throw error;
}
