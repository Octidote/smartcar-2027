// Clear the fan-out corridor along the lower edge of the latch without
// splitting the Inner1 return plane.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内 PCB 与原理图关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
const rail = 'P3V3_IMU', layer = 16;
const point = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
const match = (node, x, y) => Math.hypot(node[0] - point(x), node[1] - point(y)) < .25;
const branch = (await eda.pcb_PrimitivePolyline.getAll()).find(item => {
    if (item.getState_Net() !== rail || item.getState_Layer() !== layer) return false;
    const wire = item.getState_Polygon().getSource();
    return match(wire.slice(0, 2), -.6096, -16.6624) && match(wire.slice(-2), 3.2512, -16.3576);
});
if (!branch) throw Error('没有找到 3.3 V 下边缘支路');
const oldShape = branch.getState_Polygon().getSource();
const width = branch.getState_LineWidth();
const baseline = await eda.pcb_Drc.check(true, false, true);
const pending = drc => drc.find(g => g.name === 'Connection Error')?.list ?? [];
const signature = drc => JSON.stringify(pending(drc).map(g => [g.name, g.count]).sort());
if (baseline.some(g => g.name !== 'Connection Error') || pending(baseline).some(g => g.name === rail)) {
    throw Error('电源支路调整前的基线不符');
}
let removed = false, updated;
const add = async path => await eda.pcb_PrimitivePolyline.create(rail, layer,
    eda.pcb_MathPolygon.createPolygon(path), width, false);
const refresh = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
try {
    removed = await eda.pcb_PrimitivePolyline.delete([branch]);
    if (!removed) throw Error('旧 3.3 V 支路未移除');
    const corners = [[-.16, -16.21], [2.85, -16.21], [3.10, -16.21]].map(p => p.map(point)).flat();
    updated = await add([...oldShape.slice(0, 2), 'L', ...corners, ...oldShape.slice(-2)]);
    if (!updated) throw Error('新 3.3 V 支路未写入');
    await refresh();
    const drc = await eda.pcb_Drc.check(true, false, true);
    if (drc.some(g => g.name !== 'Connection Error') || signature(drc) !== signature(baseline)) {
        throw Error(JSON.stringify(drc.filter(g => g.name !== 'Connection Error').flatMap(g => g.list
            .flatMap(i => i.list.map(e => [e.obj1?.suffix, e.obj2?.suffix, e.explanation?.param])))));
    }
    if (!await eda.pcb_Document.save()) throw Error('电源支路调整未保存');
    return {rail, layer, remaining: pending(drc).reduce((sum, item) => sum + item.count, 0)};
} catch (error) {
    if (updated && !await eda.pcb_PrimitivePolyline.delete([updated])) throw Error(`新走线回退失败 ${error}`);
    if (removed && !await add(oldShape)) throw Error(`原走线恢复失败 ${error}`);
    await refresh();
    throw error;
}
