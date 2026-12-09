// Give the remaining inputs direct escape vias by moving three adjacent
// routes and the local watchdog supply branch.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内 PCB 关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
const existing = await eda.pcb_PrimitivePolyline.getAll();
const vias = await eda.pcb_PrimitiveVia.getAll();
const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(p => [p.getState_Designator(), p]));
const coord = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
const near = (a, b, tolerance = .13) => Math.hypot(a[0] - b[0], a[1] - b[1]) < tolerance;
const pad = async (ref, number, net) => {
    const pin = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId()))
        .find(p => p.padNumber === number && p.net === net);
    if (!pin) throw Error(`网络端点不符 ${ref}.${number}`);
    return [pin.x, pin.y];
};
const source = (item) => item.getState_Polygon().getSource();
const startOf = wire => source(wire).slice(0, 2);
const endOf = wire => source(wire).slice(-2);
const power = 'P3V3_IMU', gnd = 'GND', armed = 'ARMED_Q';
const gndPad = await pad('U104', '4', gnd);
const startArmed = [4048, 3472];
const endArmed = [3972, 3412];
const originSupply = [4864, 4200];
const oldGnd = [4048, 3400];
const groundWire = existing.find(p => p.getState_Net() === gnd && p.getState_Layer() === 1 &&
    near(startOf(p), gndPad) && near(endOf(p), oldGnd));
const armedWire = existing.find(p => p.getState_Net() === armed && p.getState_Layer() === 2 &&
    near(startOf(p), startArmed) && near(endOf(p), endArmed));
const powerWires = existing.filter(p => p.getState_Net() === power &&
    (near(startOf(p), originSupply) || near(endOf(p), originSupply)));
if (!groundWire || !armedWire || powerWires.length !== 5) throw Error('原有走线与局部调整基线不符');
const oldVias = [[gnd, oldGnd], [power, originSupply]].map(([net, point]) => {
    const item = vias.find(v => v.getState_Net() === net && near([v.getState_X(), v.getState_Y()], point));
    if (!item) throw Error(`缺少原支路过孔 ${net}`);
    return {item, net, point, drill: item.getState_HoleDiameter(), diameter: item.getState_Diameter()};
});
const oldWires = [groundWire, armedWire, ...powerWires].map(item => ({
    item, net: item.getState_Net(), layer: item.getState_Layer(), width: item.getState_LineWidth(), path: source(item),
}));
const mm = (x, y) => [coord(x), coord(y)];
const newGnd = mm(1.13, -15.53);
const newSupply = mm(23.27, 4.55);
const faultVia = mm(1.08, -14.765);
const commandVia = mm(.50, -13.079);
const heartbeatPin = await pad('U102', '6', 'CTRL_HEARTBEAT');
const heartbeatVia = [heartbeatPin[0], coord(5.35)];
const watchSupply = await pad('U102', '5', power);
const supervisorSense = await pad('U101', '5', power);
const faultPullup = await pad('R101', '1', power);
const internal = powerWires.filter(wire => wire.getState_Layer() === 16)
    .map(wire => near(startOf(wire), originSupply) ? endOf(wire) : startOf(wire)).sort((a, b) => a[0] - b[0]);
if (internal.length !== 2) throw Error('原 3.3 V 内层支路不符');
const newWires = [
    [gnd, 1, 8, gndPad, newGnd],
    [armed, 2, 8, startArmed, mm(2.04, -14.232), mm(2.04, -15.7), mm(1.47, -16.27),
        mm(-.52, -16.27), mm(-.711, -16.079), endArmed],
    [power, 1, 7.6, watchSupply, mm(22.494, 4.36), mm(22.684, 4.55), newSupply],
    [power, 1, 7.6, faultPullup, mm(23.27, 4.896), newSupply],
    [power, 1, 7.6, supervisorSense, mm(22.309, 5.868), faultPullup],
    [power, 16, 15, internal[0], mm(19.914, 1.016), mm(19.914, 3.00), mm(20.60, 3.686),
        mm(22.40, 3.686), newSupply],
    [power, 16, 15, newSupply, mm(23.30, 4.58), mm(23.30, 5.621), internal[1]],
    ['FAULT_N', 1, 7, await pad('U103', '2', 'FAULT_N'), mm(1.225, -14.91), faultVia],
    ['RUN_REQ', 1, 7, await pad('U103', '5', 'RUN_REQ'), mm(1.61, -12.959),
        mm(1.47, -12.819), mm(.81, -12.819), commandVia],
    ['CTRL_HEARTBEAT', 1, 7, heartbeatPin, heartbeatVia],
];
const newVias = [[gnd, newGnd, 12, 24], [power, newSupply, 12, 24],
    ['FAULT_N', faultVia, 12, 23], ['RUN_REQ', commandVia, 12, 24], ['CTRL_HEARTBEAT', heartbeatVia, 12, 24]];
const add = async (net, layer, width, path) => await eda.pcb_PrimitivePolyline.create(net, layer,
    eda.pcb_MathPolygon.createPolygon(path), width, false);
const refresh = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
const verify = async () => {
    const result = await eda.pcb_Drc.check(true, false, true);
    const issues = result.filter(g => g.name !== 'Connection Error').flatMap(g => g.list.flatMap(item => item.list
        .map(i => [g.name, i.obj1?.suffix, i.obj2?.suffix, i.explanation?.param])));
    if (issues.length) throw Error(JSON.stringify(issues.slice(0, 25)));
    return result.find(g => g.name === 'Connection Error')?.list.map(i => [i.name, i.count]).sort() ?? [];
};
const before = await verify();
if (JSON.stringify(before) !== JSON.stringify([['CTRL_HEARTBEAT',3],['FAULT_N',7],['RUN_REQ',4]])) {
    throw Error('末段联锁布线基线已变更');
}
const removedTracks = [], removedVias = [], addedWires = [], addedVias = [];
try {
    for (const old of oldWires) {
        if (!await eda.pcb_PrimitivePolyline.delete([old.item])) throw Error('原布线未移除');
        removedTracks.push(old);
    }
    for (const old of oldVias) {
        if (!await eda.pcb_PrimitiveVia.delete([old.item])) throw Error('原过孔未移除');
        removedVias.push(old);
    }
    for (const [net, point, drill, diameter] of newVias) {
        const via = await eda.pcb_PrimitiveVia.create(net, ...point, drill, diameter);
        if (!via) throw Error(`过孔未能写入 ${net}`);
        addedVias.push(via);
    }
    for (const [net, layer, width, start, ...rest] of newWires) {
        const track = await add(net, layer, width, [...start, 'L', ...rest.flat()]);
        if (!track) throw Error(`布线未能写入 ${net}`);
        addedWires.push(track);
    }
    await refresh();
    const after = await verify();
    if (after.some(([net]) => !before.some(([known]) => net === known))) throw Error('已完成的电源或联锁网络出现断点');
    if (!await eda.pcb_Document.save()) throw Error('局部布线未保存');
    return {escapeVias: 3, remaining: after};
} catch (error) {
    if (addedWires.length) await eda.pcb_PrimitivePolyline.delete(addedWires);
    if (addedVias.length) await eda.pcb_PrimitiveVia.delete(addedVias);
    for (const v of removedVias) await eda.pcb_PrimitiveVia.create(v.net, ...v.point, v.drill, v.diameter);
    for (const t of removedTracks) await add(t.net, t.layer, t.width, t.path);
    await refresh();
    throw error;
}
