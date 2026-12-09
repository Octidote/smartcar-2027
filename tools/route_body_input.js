// Route the logic branch input protection and the buck switch-to-inductor path.
const pcbId = 'df6d071872b34b46';
const schematicId = 'fa1a79aa3d493b6b';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== schematicId) throw Error('找不到关联的壳内 PCB');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');

const tracks = [
    ['VBAT_IN', 'J1.1', 'F201.1', 0.75, [[-25.76, 13.21], [-21.79, 9.24]]],
    ['VBAT_FUSED', 'F201.2', 'D202.1', 0.75, [[-26.45, 6.94]]],
    ['VBAT_FUSED', 'D202.1', 'D201.2', 0.75, [[-24.77, 5.26], [-22.98, 5.26]]],
    ['VBAT_PROT', 'D201.1', 'D203.1', 0.75, [[-28.63, 3.92]]],
    ['VBAT_PROT', 'D201.1', 'R4.1', 0.36, [[-26.36, 1.63]]],
    ['BUCK_SW', 'U1.2', 'L1.2', 0.50, [[-24.91, -3.12], [-25.01, -3.22]]],
];
const lines = await eda.pcb_PrimitiveLine.getAll();
const polylines = await eda.pcb_PrimitivePolyline.getAll();
if (lines.length || polylines.filter(item => item.getState_Layer() === 11).length !== 1 ||
    polylines.some(item => item.getState_Net())) throw Error('当前 PCB 已布线或板框缺失');

const pins = new Map();
const needed = new Set(tracks.flatMap(([, start, end]) => [start, end]));
for (const part of await eda.pcb_PrimitiveComponent.getAll()) {
    const ref = part.getState_Designator();
    if (![...needed].some(pin => pin.startsWith(ref + '.'))) continue;
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId());
    for (const pad of pads) pins.set(`${ref}.${pad.padNumber}`, pad);
}
const coordinate = mm => 4000 + Math.round(mm / 0.0254 * 100) / 100;
const endpoint = (pin, net) => {
    const pad = pins.get(pin);
    if (pad?.net !== net) throw Error(`焊盘网络不符 ${pin}`);
    return [pad.x, pad.y];
};
const drcBefore = await eda.pcb_Drc.check(true, false, true);
const pending = drc => drc.find(group => group.name === 'Connection Error')?.count ?? 0;
if (drcBefore.some(group => group.name !== 'Connection Error')) throw Error('布线前已有间距或其他错误');

const added = [];
try {
    for (const [net, a, b, width, nodes] of tracks) {
        const start = endpoint(a, net);
        const end = endpoint(b, net);
        const geometry = eda.pcb_MathPolygon.createPolygon([...start, 'L',
            ...nodes.map(point => point.map(coordinate)).flat(), ...end]);
        const path = await eda.pcb_PrimitivePolyline.create(net, 1, geometry, width / 0.0254, false);
        if (!path) throw Error(`无法创建走线 ${a} → ${b}`);
        added.push(path.getState_PrimitiveId());
    }
    const drc = await eda.pcb_Drc.check(true, false, true);
    const errors = drc.filter(group => group.name !== 'Connection Error');
    if (errors.length) throw Error(JSON.stringify(errors.map(group => [group.name, group.count,
        group.list?.flatMap(kind => kind.list || []).slice(0, 12)
            .map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param])])));
    if (pending(drcBefore) - pending(drc) < tracks.length) {
        throw Error(`原生 DRC 连通数与新增连接数不匹配 ${pending(drcBefore)} → ${pending(drc)}`);
    }
    if (!await eda.pcb_Document.save()) throw Error('壳内 PCB 走线保存失败');
    return {pcbId, verifiedRoutes: tracks.length, before: pending(drcBefore), after: pending(drc)};
} catch (error) {
    if (added.length && !await eda.pcb_PrimitivePolyline.delete(added)) throw Error(`走线回退失败 ${error}`);
    throw error;
}
