// Route the TPS54202, 5 V regulator feed and local returns on PCB1.
// Coordinates use the same board origin and units as place_body_pcb.js.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('PCB1 与壳内原理图的关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');

const origin = 4000;
const mil = mm => mm / 0.0254;
const coord = mm => origin + Math.round(mil(mm) * 100) / 100;
const near = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) < 0.1;
const parts = new Map((await eda.pcb_PrimitiveComponent.getAll())
    .map(item => [item.getState_Designator(), item]));
const pads = new Map();
async function loadPads() {
    pads.clear();
    for (const [ref, part] of parts) {
        const list = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId());
        for (const pad of list) pads.set(`${ref}.${pad.padNumber}`, pad);
    }
}
await loadPads();
const pinLocation = (name, net) => {
    const pin = pads.get(name);
    if (pin?.net !== net) throw Error(`焊盘与走线的网络不符 ${name} ${net}`);
    return [pin.x, pin.y];
};

const polylines = await eda.pcb_PrimitivePolyline.getAll();
const outline = polylines.find(item => item.getState_Layer() === 11)?.getState_Polygon().getSource();
const oldSwitch = polylines.find(item => item.getState_Net() === 'BUCK_SW');
const oldPath = oldSwitch?.getState_Polygon().getSource();
const oldWidth = oldSwitch?.getState_LineWidth();
const oldEnableFeed = polylines.find(item => item.getState_Net() === 'VBAT_PROT' &&
    near(item.getState_Polygon().getSource().slice(-2), pinLocation('R4.1', 'VBAT_PROT')));
if (polylines.filter(item => item.getState_Net()).length !== 6 ||
    !outline || !oldPath || !oldEnableFeed || !near(oldPath.slice(0, 2), pinLocation('U1.2', 'BUCK_SW')) ||
    !near(oldPath.slice(-2), pinLocation('L1.2', 'BUCK_SW')) || (await eda.pcb_PrimitivePour.getAll()).length) {
    throw Error('现有壳内 PCB 已不属于初始电源布线基线');
}
const activeCopper = async () => (await eda.pcb_Layer.getAllLayers())
    .filter(layer => layer.type === 'SIGNAL' && layer.layerStatus !== 0).map(layer => layer.id).sort((a, b) => a - b);
if (JSON.stringify(await activeCopper()) !== '[1,2]') throw Error('设置内层前的板层状态已变化');
const baseline = await eda.pcb_Drc.check(true, false, true);
const pending = drc => drc.find(group => group.name === 'Connection Error')?.count ?? 0;
if (baseline.some(group => group.name !== 'Connection Error')) throw Error('布线前已有间距或其他错误');

const moves = {
    L1: [-25.01, -8.71, 270],
    C3: [-26.95, -1.7, 270],
    C4: [-25.4, -14.77, 270],
    C5: [-28.52, -14.77, 270],
    C6: [-21.38, 1.69, 180],
    C11: [-20.97, -9.3, 270],
    R1: [-20.81, -5.4, 90],
    R2: [-24.01, 2.43, 180],
    R4: [-27.45, 1.93, 180],
};

// Entries in these groups are through vias beside the solderable pads.
const vias = {
    vinF: ['VBAT_PROT', -26.52, 2.45], vinE: ['VBAT_PROT', -25.78, 2.45],
    vinA: ['VBAT_PROT', -21.58, -1.02], vinB: ['VBAT_PROT', -20.83, -1.02],
    swG1: ['GND', -25.86, -2.98], swG2: ['GND', -25.86, -3.70],
    vinG1: ['GND', -23.02, -3.37], vinG2: ['GND', -22.30, -3.37],
    bulkG1: ['GND', -21.45, -3.74], bulkG2: ['GND', -20.73, -3.74],
    bulk2G1: ['GND', -21.20, -12.00], bulk2G2: ['GND', -20.48, -12.00],
    bootG: ['GND', -25.86, -1.13], fbG: ['GND', -25.60, 1.56],
    diodeG1: ['GND', -30.22, -0.70], diodeG2: ['GND', -30.22, 0.02],
    tvsG1: ['GND', -19.20, 6.75], tvsG2: ['GND', -19.20, 6.01],
    enA: ['BUCK_EN', -24.91, -0.70], enB: ['BUCK_EN', -28.35, 0.99],
    enC: ['BUCK_EN', -29.75, -3.28], enG: ['GND', -28.25, -3.28],
    fbA: ['FB_TOP', -19.56, 1.69], fbB: ['FB_TOP', -19.75, -4.65],
    sense: ['P5V', -22.01, -6.15],
    outA: ['P5V', -23.39, -12.77], outB: ['P5V', -23.39, -13.50],
    outG1: ['GND', -25.38, -17.38], outG2: ['GND', -26.10, -17.38],
    outG3: ['GND', -28.50, -17.38], outG4: ['GND', -29.22, -17.38],
    ldo1: ['P5V', -13.10, -12.60], ldo2: ['P5V', -12.17, -16.56],
    ldoG: ['GND', -10.47, -13.55], ldoCapG: ['GND', -12.82, -14.18],
};

// Numeric pairs are turns, lettered points identify vias, and designator.pin
// references resolve to actual pad centers after moving the nearby components.
const top = 1, signal = 16;
const routes = [
    ['BUCK_SW', top, .50, 'U1.2', [-24.91, -3.12], [-25.01, -3.22], 'L1.2'],
    ['BUCK_SW', top, .26, 'C3.2', [-26.95, -3.55], [-26.45, -4.05], [-26.45, -4.65], 'L1.2'],
    ['BUCK_BOOT', top, .24, 'U1.6', [-26.22, .11], [-26.95, -.62], 'C3.1'],
    ['VBAT_PROT', top, .50, 'U1.3', [-23.96, -1.94], [-23.34, -1.32], 'C2.1'],
    ['VBAT_PROT', top, .55, 'C2.1', [-22.24, -1.079], 'C1.1'],
    ['VBAT_PROT', top, .60, 'C1.1', [-19.52, .167], [-18.87, -.48],
        [-18.87, -6.54], [-20.11, -7.78], 'C11.1'],
    ['VBAT_PROT', top, .50, 'C1.1', [-20.83, -.05], 'vinB', 'vinA'],
    ['VBAT_PROT', top, .54, 'D201.1', [-26.36, 2.61], 'vinF', 'vinE'],
    ['VBAT_PROT', top, .36, 'D201.1', [-26.36, 2.72], [-26.70, 2.38], 'R4.1'],
    ['VBAT_PROT', signal, .86, 'vinF', 'vinE', [-23.59, 2.45], [-21.58, .44], 'vinA', 'vinB'],

    ['GND', top, .50, 'U1.1', 'swG1', 'swG2'],
    ['GND', top, .34, 'U1.1', 'bootG'],
    ['GND', top, .52, 'C2.2', 'vinG1', 'vinG2'],
    ['GND', top, .59, 'C1.2', 'bulkG2', 'bulkG1'],
    ['GND', top, .68, 'C11.2', 'bulk2G2', 'bulk2G1'],
    ['GND', top, .27, 'R3.2', 'fbG'],
    ['GND', 2, .22, 'bootG', [-25.86, 1.30], 'fbG'],
    ['GND', top, .76, 'D203.2', 'diodeG1', 'diodeG2'],
    ['GND', top, .76, 'D202.2', 'tvsG1', 'tvsG2'],
    ['GND', top, .32, 'R5.2', 'enG'],

    ['BUCK_EN', top, .21, 'U1.5', 'enA'],
    ['BUCK_EN', top, .25, 'R4.2', 'enB'],
    ['BUCK_EN', top, .25, 'R5.1', 'enC'],
    ['BUCK_EN', signal, .22, 'enB', [-26.79, .99], [-25.10, -.70], 'enA'],
    ['BUCK_EN', signal, .25, 'enB', [-29.10, .24], [-29.10, -2.63], 'enC'],
    ['BUCK_FB', top, .20, 'U1.4', [-23.96, .91], 'R3.1', [-23.24, 1.63], [-22.17, 1.63], 'C6.2'],
    ['BUCK_FB', top, .20, 'R2.2', [-24.30, 2.43], [-24.30, 1.83], [-24.04, 1.57], 'R3.1'],
    ['FB_TOP', top, .20, 'R2.1', [-23.18, 2.44], [-21.43, 2.44], 'C6.1', 'fbA'],
    ['FB_TOP', signal, .22, 'fbA', [-19.56, -4.46], 'fbB'],
    ['FB_TOP', top, .22, 'fbB', 'R1.2'],
    ['P5V', top, .23, 'R1.1', 'sense'],
    ['P5V', signal, .24, 'sense', [-22.01, -11.39], 'outA'],

    ['P5V', top, .84, 'L1.1', [-25.40, -12.43], 'C4.1', 'C5.1'],
    ['P5V', top, .80, 'C4.1', [-23.84, -13.25], 'outA', 'outB'],
    ['P5V', signal, .82, 'outA', 'outB', [-14.90, -13.50], [-13.42, -14.98], [-13.42, -15.92],
        [-12.78, -16.56], 'ldo2'],
    ['P5V', signal, .52, [-14.90, -13.50], [-14.00, -13.50], 'ldo1'],
    ['P5V', top, .45, 'ldo1', 'U3.1'],
    ['P5V', top, .56, 'C7.1', 'ldo2', [-11.73, -16.12], 'U3.3'],
    ['GND', top, .74, 'C4.2', 'C5.2'],
    ['GND', top, .60, 'C4.2', 'outG1', 'outG2'],
    ['GND', top, .60, 'C5.2', 'outG3', 'outG4'],
    ['GND', top, .43, 'U3.2', 'ldoG'],
    ['GND', top, .42, 'C7.2', 'ldoCapG'],
];

const oldPoses = [], newVias = [], newPaths = [], removed = [];
let newPour, newStack = false;
const source = (points) => {
    const [first, ...rest] = points;
    return [first[0], first[1], 'L', ...rest.flat()];
};
const createPath = async (net, layer, width, path) => {
    const shape = eda.pcb_MathPolygon.createPolygon(path);
    return await eda.pcb_PrimitivePolyline.create(net, layer, shape, width, false);
};
const node = (item, net) => {
    if (Array.isArray(item)) return item.map(coord);
    if (!vias[item]) return pinLocation(item, net);
    const [owner, x, y] = vias[item];
    if (owner !== net) throw Error(`过孔网名不符 ${item} ${net}`);
    return [coord(x), coord(y)];
};
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
try {
    if (!await eda.pcb_Layer.setTheNumberOfCopperLayers(4)) throw Error('四层配置失败');
    newStack = true;
    if (JSON.stringify(await activeCopper()) !== '[1,2,15,16]') throw Error('内层编号不符');
    for (const [track, net, width, path] of [
        [oldSwitch, 'BUCK_SW', oldWidth, oldPath],
        [oldEnableFeed, 'VBAT_PROT', oldEnableFeed.getState_LineWidth(), oldEnableFeed.getState_Polygon().getSource()],
    ]) {
        if (!await eda.pcb_PrimitivePolyline.delete([track])) throw Error(`旧走线未移除 ${net}`);
        removed.push([net, width, path]);
    }
    for (const [ref, [x, y, rotation]] of Object.entries(moves)) {
        const part = parts.get(ref);
        const id = part.getState_PrimitiveId();
        oldPoses.push([id, part.getState_X(), part.getState_Y(), part.getState_Rotation()]);
        if (!await eda.pcb_PrimitiveComponent.modify(id, {x: coord(x), y: coord(y), rotation})) {
            throw Error(`无法调整 ${ref}`);
        }
    }
    await loadPads();
    for (const [name, [net, x, y]] of Object.entries(vias)) {
        const via = await eda.pcb_PrimitiveVia.create(net, coord(x), coord(y), 12, 24);
        if (via?.getState_Net() !== net) throw Error(`过孔未写入 ${name}`);
        newVias.push(via);
    }
    for (const [net, layer, width, ...points] of routes) {
        const track = await createPath(net, layer, mil(width), source(points.map(p => node(p, net))));
        if (track?.getState_Net() !== net) throw Error(`走线未写入 ${net} ${points.at(-1)}`);
        newPaths.push(track);
    }
    const gndBoundary = [
        [-30.55, -17.55], [-23.45, -17.55], [-23.45, -15.62], [-22.39, -14.55],
        [-14.81, -14.55], [-13.75, -15.62], [-13.75, -17.55], [30.55, -17.55],
        [30.55, 17.55], [-13.75, 17.55], [-13.75, 15.62], [-14.81, 14.55],
        [-22.39, 14.55], [-23.45, 15.62], [-23.45, 17.55], [-30.55, 17.55], [-30.55, -17.55],
    ];
    const shape = eda.pcb_MathPolygon.createPolygon(source(gndBoundary.map(p => p.map(coord))));
    newPour = await eda.pcb_PrimitivePour.create('GND', 15, shape, 'solid', false, 'GND_INNER', 1, 8, false);
    if (!newPour) throw Error('内层地铜未建立');
    await rebuild();
    const drc = await eda.pcb_Drc.check(true, false, true);
    const issues = drc.filter(group => group.name !== 'Connection Error').flatMap(group => group.list.flatMap(item =>
        item.list.map(issue => [group.name, issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param])));
    if (issues.length) throw Error(JSON.stringify(issues.slice(0, 35)));
    const mustClose = ['VBAT_IN', 'VBAT_FUSED', 'VBAT_PROT', 'BUCK_EN', 'BUCK_SW', 'BUCK_BOOT', 'BUCK_FB', 'FB_TOP', 'P5V'];
    const open = (drc.find(group => group.name === 'Connection Error')?.list ?? [])
        .filter(item => mustClose.includes(item.name));
    if (open.length) throw Error('电源网络仍开路 '+JSON.stringify(open.map(item =>
        [item.name, item.count, item.list.map(issue => issue.obj1?.suffix)])));
    const regions = (await eda.pcb_PrimitivePoured.getAll()).filter(item => item.getState_Layer() === 15);
    if (!regions.length) throw Error('内层地铜没有生成');
    if (!await eda.pcb_Document.save()) throw Error('壳内供电布线保存失败');
    return {pcbId, before: pending(baseline), remaining: pending(drc), paths: routes.length,
        vias: newVias.length, innerGroundRegions: regions.length, verifiedPowerNets: mustClose};
} catch (error) {
    if (newPour && !await eda.pcb_PrimitivePour.delete(newPour.getState_PrimitiveId())) throw Error(`地铜回退失败 ${error}`);
    if (newPaths.length && !await eda.pcb_PrimitivePolyline.delete(newPaths)) throw Error(`走线回退失败 ${error}`);
    if (newVias.length && !await eda.pcb_PrimitiveVia.delete(newVias)) throw Error(`过孔回退失败 ${error}`);
    for (const [id, x, y, rotation] of oldPoses) {
        if (!await eda.pcb_PrimitiveComponent.modify(id, {x, y, rotation})) throw Error(`器件位置回退失败 ${error}`);
    }
    for (const [net, width, path] of removed) {
        if (!await createPath(net, top, width, path)) throw Error(`旧走线回退失败 ${net} ${error}`);
    }
    if (newStack && !await eda.pcb_Layer.setTheNumberOfCopperLayers(2)) throw Error(`叠层回退失败 ${error}`);
    await rebuild();
    throw error;
}
