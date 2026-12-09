// Apply a candidate power or signal plan to PCB1. Save only after native DRC
// proves the previously routed networks stayed closed and the new nets close.
const plan = typeof bodyInterlockPlan === 'undefined' ? __CLI__.args : bodyInterlockPlan;
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内原理图与 PCB1 关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
if (!['power', 'signals'].includes(plan?.phase) || !plan.tracks?.length || !plan.nets?.length) {
    throw Error('缺少联锁布线方案');
}
const signalLayers = (await eda.pcb_Layer.getAllLayers())
    .filter(layer => layer.type === 'SIGNAL' && layer.layerStatus !== 0).map(l => l.id).sort((a, b) => a - b);
const ground = await eda.pcb_PrimitivePour.getAll('GND', 15);
const existingPolylines = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => item.getState_Net()).length;
if (JSON.stringify(signalLayers) !== '[1,2,15,16]' || ground.length !== 1 ||
    existingPolylines + (await eda.pcb_PrimitiveLine.getAll()).length !== plan.keptTracks ||
    (await eda.pcb_PrimitiveVia.getAll()).length !== plan.keptVias) throw Error('布线快照已变化');

const anchors = new Map(plan.anchors.map(([pin, net, x, y]) => [pin, [net, x, y]]));
for (const part of await eda.pcb_PrimitiveComponent.getAll()) {
    const ref = part.getState_Designator();
    for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId())) {
        const key = `${ref}.${pad.padNumber}`;
        const anchor = anchors.get(key);
        if (!anchor) continue;
        const [net, x, y] = anchor;
        if (pad.net !== net || Math.hypot(pad.x - x, pad.y - y) > 0.08) throw Error(`布线端点变化 ${key}`);
        anchors.delete(key);
    }
}
if (anchors.size) throw Error('布线端点不全');

const count = group => group.find(g => g.name === 'Connection Error')?.count ?? 0;
const nets = group => new Map((group.find(g => g.name === 'Connection Error')?.list ?? [])
    .map(item => [item.name, item.count]));
const baseline = await eda.pcb_Drc.check(true, false, true);
const before = nets(baseline);
if (baseline.some(g => g.name !== 'Connection Error') || plan.nets.some(net => !before.has(net))) {
    throw Error('联锁未布线网与基线不匹配');
}
const madeTracks = [], madeVias = [];
const refresh = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
try {
    for (const [net, x, y, drill, diameter] of plan.viaSpecs) {
        const via = await eda.pcb_PrimitiveVia.create(net, x, y, drill, diameter);
        if (via?.getState_Net() !== net) throw Error(`过孔未写入 ${net}`);
        madeVias.push(via);
    }
    for (const [net, layer, width, [start, ...rest]] of plan.tracks) {
        if (![1, 2, 16].includes(layer) || !plan.nets.includes(net)) throw Error(`走线或板层不符 ${net}`);
        const shape = eda.pcb_MathPolygon.createPolygon([...start, 'L', ...rest.flat()]);
        const copper = await eda.pcb_PrimitivePolyline.create(net, layer, shape, width, false);
        if (copper?.getState_Net() !== net) throw Error(`走线未写入 ${net}`);
        madeTracks.push(copper);
    }
    await refresh();
    const drc = await eda.pcb_Drc.check(true, false, true);
    const faults = drc.filter(group => group.name !== 'Connection Error').flatMap(group => group.list
        .flatMap(item => item.list.map(error => [group.name, error.obj1?.suffix, error.obj2?.suffix,
            error.explanation?.param?.minDistance, error.explanation?.param?.shouldBe])));
    if (faults.length) throw Error(JSON.stringify(faults.slice(0, 25)));
    const after = nets(drc);
    const open = plan.nets.filter(net => after.has(net));
    if (open.length) {
        const left = (drc.find(g => g.name === 'Connection Error')?.list ?? []).filter(g => open.includes(g.name));
        throw Error('仍有未连接焊盘 '+JSON.stringify(left.map(item => [item.name, item.count,
            item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix])])));
    }
    if ([...after].some(([net]) => !before.has(net))) throw Error('此前已布通的网络出现断点');
    if (!await eda.pcb_Document.save()) throw Error('壳内联锁 PCB 保存失败');
    return {phase:plan.phase, routes:madeTracks.length, vias:madeVias.length, before:count(baseline),
        after:count(drc), verifiedNets:plan.nets};
} catch (error) {
    if (madeTracks.length && !await eda.pcb_PrimitivePolyline.delete(madeTracks)) throw Error(`联锁走线回退失败 ${error}`);
    if (madeVias.length && !await eda.pcb_PrimitiveVia.delete(madeVias)) throw Error(`联锁过孔回退失败 ${error}`);
    await refresh();
    throw error;
}
