// Export current geometry and connectivity using the installed EasyEDA CLI.
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前工程没有头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const devices = await eda.pcb_PrimitiveComponent.getAll();
const pads = await Promise.all(devices.map(async item => ({
    ref: item.getState_Designator(), x: item.getState_X(), y: item.getState_Y(), angle: item.getState_Rotation(),
    pads: (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId())).map(pad =>
        [pad.padNumber, pad.x, pad.y, pad.net, pad.rotation, pad.pad, pad.hole, pad.layer]),
})));
const traces = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => item.getState_Net()).map(item =>
    [item.getState_Net(), item.getState_LineWidth(), item.getState_Layer(), item.getState_Polygon().getSource()]);
for (const line of await eda.pcb_PrimitiveLine.getAll()) {
    if (line.getState_Net()) traces.push([line.getState_Net(), line.getState_LineWidth(), line.getState_Layer(),
        [line.getState_StartX(), line.getState_StartY(), 'L', line.getState_EndX(), line.getState_EndY()]]);
}
const vias = (await eda.pcb_PrimitiveVia.getAll()).map(item =>
    [item.getState_X(), item.getState_Y(), item.getState_Net(), item.getState_Diameter()]);
const zones = (await eda.pcb_PrimitivePour.getAll()).map(item => [item.getState_Net(), item.getState_Layer()]);
const drc = await eda.pcb_Drc.check(true, false, true);
const ratsnest = drc.find(group => group.name === 'Connection Error');
const powerRatlines = {};
const powerConnections = {};
for (const net of new Set(['GND', 'V3V3_A', 'V3V3_D', ...(ratsnest?.list.map(net => net.name) ?? [])])) {
    const rats = await eda.pcb_Document.getRatlines({net, page: 1, pageSize: 50});
    powerRatlines[net] = rats.total;
    powerConnections[net] = rats.items;
}
return {pads, traces, vias, zones, baseline: drc.map(group => [group.name, group.count]),
    nets: ratsnest?.list.map(net => [net.name, net.count, net.list.map(issue => issue.obj1?.suffix)]) ?? [],
    problems: drc.filter(group => group.name !== 'Connection Error').flatMap(group =>
        group.list.flatMap(item => item.list.map(issue =>
            [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance]))),
    powerRatlines, powerConnections};
