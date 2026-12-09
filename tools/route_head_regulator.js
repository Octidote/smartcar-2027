// Route the two switch nodes and the direct feedback sense of the head regulator.
const pcbId = '2c80224f17b3390c';
const head = (await eda.dmt_Board.getAllBoardsInfo()).find(board => board.pcb?.uuid === pcbId);
if (head?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前工程未关联头部 PCB');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const parts = new Map((await eda.pcb_PrimitiveComponent.getAll())
    .map(component => [component.getState_Designator(), component]));
const pads = {};
for (const ref of ['U301', 'L301', 'C304', 'R301']) {
    const item = parts.get(ref);
    const found = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId());
    for (const pad of found) pads[`${ref}.${pad.padNumber}`] = pad;
}

function point(ref, net, x, y) {
    const pad = pads[ref];
    if (pad?.net !== net || Math.hypot(pad.x - x, pad.y - y) > 0.3) {
        throw Error(`焊盘已移动或换网，请复核 ${ref}`);
    }
    return [pad.x, pad.y];
}

const sw1 = 'HEAD_SW1';
const sw2 = 'HEAD_SW2';
const regulated = 'HEAD_REG_3V3';
const chipL1 = point('U301.4', sw1, 4426.9, 3311);
const chipL2 = point('U301.2', sw2, 4426.9, 3350.4);
const inductorL1 = point('L301.1', sw1, 4275.6, 3270.5);
const inductorL2 = point('L301.2', sw2, 4275.6, 3430.2);
const output = point('U301.1', regulated, 4426.9, 3370.1);
const feedback = point('U301.10', regulated, 4518, 3370.1);
const firstOutputCap = point('C304.1', regulated, 4496.1, 3464.6);
const bridge = point('R301.1', regulated, 4623.9, 3519.7);
const routes = [
    [sw1, 10, [chipL1, [4384, chipL1[1]]]],
    [sw1, 20, [[4384, chipL1[1]], [4343.5, inductorL1[1]], inductorL1]],
    [sw2, 10, [chipL2, [4384, chipL2[1]]]],
    [sw2, 20, [[4384, chipL2[1]], [4304.2, inductorL2[1]], inductorL2]],
    [regulated, 10, [output, [output[0], 3422], [feedback[0], 3422], feedback]],
    [regulated, 16, [[firstOutputCap[0], 3422], firstOutputCap]],
    [regulated, 16, [firstOutputCap, [4551.2, bridge[1]], bridge]],
];

const protectedNets = new Set(routes.map(([net]) => net));
const existing = [
    ...await eda.pcb_PrimitiveLine.getAll(), ...await eda.pcb_PrimitivePolyline.getAll(),
];
if (existing.some(trace => protectedNets.has(trace.getState_Net()))) throw Error('稳压局部已布线');

const added = [];
try {
    for (const [net, width, nodes] of routes) {
        const [first, ...rest] = nodes;
        const polygon = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        const trace = await eda.pcb_PrimitivePolyline.create(net, 1, polygon, width, false);
        if (trace?.getState_Net() !== net) throw Error(`未能布线 ${net}`);
        added.push(trace.getState_PrimitiveId());
    }
    const drc = await eda.pcb_Drc.check(true, false, true);
    const clearance = drc.find(group => group.name === 'Clearance Error');
    if (clearance) throw Error(JSON.stringify(clearance.list.flatMap(kind => kind.list.map(issue =>
        [issue.obj1.suffix, issue.obj2.suffix, issue.explanation.param.minDistance]))));
    const connections = drc.find(group => group.name === 'Connection Error');
    if (connections?.list.some(net => [sw1, sw2].includes(net.name))) throw Error('开关节点仍有未接焊盘');
    if (!await eda.pcb_Document.save()) throw Error('稳压走线保存失败');
    return {traces: added.length, clearance: 0, unrouted: connections?.count ?? 0};
} catch (error) {
    if (added.length) await eda.pcb_PrimitivePolyline.delete(added);
    throw error;
}
