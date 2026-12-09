// Move the TPS3431 timing capacitor next to CWD and connect its local return.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内原理图与 PCB1 关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const part = parts.get('C106');
const id = part.getState_PrimitiveId();
const pad = async (ref, number, net) => {
    const pin = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId()))
        .find(item => item.padNumber === number);
    if (pin?.net !== net) throw Error(`焊盘网络不符 ${ref}.${number}`);
    return [pin.x, pin.y];
};
const near = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) < 0.12;
const allLines = (await eda.pcb_PrimitivePolyline.getAll()).filter(p => p.getState_Net() === 'GND' && p.getState_Layer() === 1);
const allVias = (await eda.pcb_PrimitiveVia.getAll()).filter(v => v.getState_Net() === 'GND');
const oldGround = [];
for (const ref of ['C106', 'R102']) {
    const gndPad = await pad(ref, '2', 'GND');
    const line = allLines.find(p => near(p.getState_Polygon().getSource().slice(0, 2), gndPad));
    if (!line) throw Error(`找不到接地短线 ${ref}`);
    const shape = line.getState_Polygon().getSource();
    const end = shape.slice(-2);
    const via = allVias.find(v => near([v.getState_X(), v.getState_Y()], end));
    if (!via || allLines.some(p => p !== line && near(p.getState_Polygon().getSource().slice(-2), end))) {
        throw Error(`原接地过孔缺失或已共用 ${ref}`);
    }
    oldGround.push({line, shape, end, via, width:line.getState_LineWidth()});
}
const oldPosition = {x: part.getState_X(), y: part.getState_Y(), rotation: part.getState_Rotation()};
const coord = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
const add = async (net, width, points) => {
    const shape = eda.pcb_MathPolygon.createPolygon(points);
    const line = await eda.pcb_PrimitivePolyline.create(net, 1, shape, width, false);
    if (line?.getState_Net() !== net) throw Error(`走线未写入 ${net}`);
    return line;
};
const check = async () => {
    const drc = await eda.pcb_Drc.check(true, false, true);
    const errors = drc.filter(g => g.name !== 'Connection Error').flatMap(g => g.list.flatMap(item =>
        item.list.map(issue => [g.name, issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param])));
    if (errors.length) throw Error(JSON.stringify(errors));
    return new Map((drc.find(g => g.name === 'Connection Error')?.list ?? []).map(g => [g.name, g.count]));
};
const before = await check();
if (before.has('GND') || before.has('P3V3_IMU') || before.get('WDT_CWD') !== 2) throw Error('看门狗布线基线不符');
const added = [], replacementVias = [];
let moved = false;
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
try {
    for (const former of oldGround) {
        former.lineRemoved = await eda.pcb_PrimitivePolyline.delete([former.line]);
        former.viaRemoved = await eda.pcb_PrimitiveVia.delete([former.via]);
        if (!former.lineRemoved || !former.viaRemoved) throw Error('原接地未移除');
    }
    moved = Boolean(await eda.pcb_PrimitiveComponent.modify(id, {x: coord(21.35), y: coord(-1.65), rotation: 270}));
    if (!moved) throw Error('无法调整定时电容');
    const timing = await pad('C106', '1', 'WDT_CWD');
    const watchdog = await pad('U102', '2', 'WDT_CWD');
    const ground = await pad('C106', '2', 'GND');
    const pulldown = await pad('R102', '2', 'GND');
    for (const path of [
        [ground, [coord(22.46), ground[1]]],
        [pulldown, [coord(19.95), pulldown[1]], [coord(19.53), coord(-.52)]],
    ]) {
        const via = await eda.pcb_PrimitiveVia.create('GND', ...path.at(-1), 12, 24);
        if (via?.getState_Net() !== 'GND') throw Error('本地接地过孔未写入');
        replacementVias.push(via);
        added.push(await add('GND', 9, [...path[0], 'L', ...path.slice(1).flat()]));
    }
    const path = [watchdog, [watchdog[0], coord(-.79)], timing];
    added.push(await add('WDT_CWD', 7.4, [...watchdog, 'L', ...path.slice(1).flat()]));
    await rebuild();
    const after = await check();
    if (after.has('WDT_CWD') || [...after].some(([net, count]) => before.get(net) !== count)) {
        throw Error('定时电容或相邻网络未闭合');
    }
    if (!await eda.pcb_Document.save()) throw Error('看门狗定时布线保存失败');
    const lengthMm = .0254 * path.slice(1).reduce((sum, [x, y], i) =>
        sum + Math.hypot(x - path[i][0], y - path[i][1]), 0);
    return {timingTrackMm: +lengthMm.toFixed(2), remaining: [...after.values()].reduce((a,b) => a+b, 0)};
} catch (error) {
    if (added.length) await eda.pcb_PrimitivePolyline.delete(added);
    if (replacementVias.length) await eda.pcb_PrimitiveVia.delete(replacementVias);
    if (moved) await eda.pcb_PrimitiveComponent.modify(id, oldPosition);
    for (const former of oldGround) {
        if (former.viaRemoved) await eda.pcb_PrimitiveVia.create('GND', ...former.end, 12, 24);
        if (former.lineRemoved) await add('GND', former.width, former.shape);
    }
    await rebuild();
    throw error;
}
