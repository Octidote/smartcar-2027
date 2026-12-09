// Apply the checked local DRV8874 copper plan to the native motor board.
const plan = typeof motorPowerPlan === 'undefined' ? __CLI__.args : motorPowerPlan;
const pcb = 'e9be92e510ca103f';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcb);
if (board?.schematic?.uuid !== '0f8686094d4426c7') throw Error('双路电机功率板与原理图关联不符');
const tab = await eda.dmt_EditorControl.openDocument(pcb);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb) throw Error('双路电机功率板未打开');

async function drc() {
    const groups = await eda.pcb_Drc.check(true, false, true);
    return {
        connections: groups.find(group => group.name === 'Connection Error')?.list.map(net => [net.name, net.count]) ?? [],
        problems: groups.filter(group => group.name !== 'Connection Error').flatMap(group =>
            group.list.flatMap(kind => kind.list.map(issue => [group.name, kind.name,
                issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance]))),
    };
}

const before = await drc();
const pieces = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const oldVias = await eda.pcb_PrimitiveVia.getAll();
if (pieces.size !== 43 || before.problems.length || before.connections.reduce((sum, [,count]) => sum + count, 0) !== 154 ||
    oldVias.length !== 8 || oldVias.some(via => via.getState_Net() !== 'PGND' || via.getState_Diameter() !== 24) ||
    (await eda.pcb_PrimitivePolyline.getAll()).some(line => line.getState_Net()) ||
    (await eda.pcb_PrimitiveLine.getAll()).some(line => line.getState_Net())) throw Error('功率板初始状态已改变');

for (const [ref, x, y, rotation] of plan.placement) {
    if (!await eda.pcb_PrimitiveComponent.modify(pieces.get(ref).getState_PrimitiveId(), {x, y, rotation})) {
        throw Error('电容布置未写入 ' + ref);
    }
}
const pads = new Map();
for (const [ref, piece] of pieces) {
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(piece.getState_PrimitiveId());
    for (const pin of pins) pads.set(`${ref}.${pin.padNumber}`, pin);
}
for (const [ref, net, x, y] of plan.anchors) {
    const pin = pads.get(ref);
    if (pin?.net !== net || Math.hypot(pin.x - x, pin.y - y) > .08) throw Error('焊盘或网络已改变 ' + ref);
}
if (!await eda.pcb_Layer.setTheNumberOfCopperLayers(4)) throw Error('功率板四层铜设置失败');

for (const [net, x, y, drill, diameter] of plan.vias) {
    if (!(await eda.pcb_PrimitiveVia.create(net, x, y, drill, diameter))?.getState_PrimitiveId()) {
        throw Error(`功率板过孔写入失败 ${net} ${x}, ${y}`);
    }
}
for (const [net, layer, width, points] of plan.tracks) {
    const source = [...points[0], 'L', ...points.slice(1).flat()];
    const path = eda.pcb_MathPolygon.createPolygon(source);
    if (!(await eda.pcb_PrimitivePolyline.create(net, layer, path, width, false))?.getState_PrimitiveId()) {
        throw Error('功率板走线写入失败 ' + net);
    }
}

const mil = mm => Math.round((4000 + mm / .0254) * 100) / 100;
function rectangle(x1, y1, x2, y2) {
    return eda.pcb_MathPolygon.createPolygon([
        mil(x1), mil(y1), 'L', mil(x2), mil(y1), mil(x2), mil(y2), mil(x1), mil(y2), mil(x1), mil(y1),
    ]);
}
for (const [name, layer, polygon] of [
    ['PGND_INNER', 15, rectangle(-25.5, -19.5, 25.5, 19.5)],
    ['PGND_DRIVER_L', 1, rectangle(-21, 4.2, -10.5, 8.1)],
    ['PGND_DRIVER_R', 1, rectangle(10.5, 4.2, 21, 8.1)],
]) {
    if (!await eda.pcb_PrimitivePour.create('PGND', layer, polygon, 'solid', false, name, 1, 8, false)) {
        throw Error('散热铺铜写入失败 ' + name);
    }
}
await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
await eda.pcb_Document.startCalculatingRatline();
const after = await drc();
const copper = (await eda.pcb_Layer.getAllLayers()).filter(layer => layer.type === 'SIGNAL' && layer.layerStatus !== 0)
    .map(layer => layer.id).sort((a, b) => a - b);
const regions = (await eda.pcb_PrimitivePoured.getAll()).map(item => item.getState_Layer());
if (JSON.stringify(copper) !== '[1,2,15,16]' || !regions.includes(15) || !regions.includes(1)) {
    throw Error('四层铜或接地铜回读不符 ' + JSON.stringify({copper, regions}));
}
const remaining = new Map(after.connections);
if (after.problems.length || ['PGND', 'DRV_PACK', 'REV_GATE', 'CPH_L', 'CPL_L', 'VCP_L',
    'CPH_R', 'CPL_R', 'VCP_R'].some(net => remaining.has(net))) throw Error(JSON.stringify(after));
if (!await eda.pcb_Document.save()) throw Error('双路电机功率板保存失败');
return {before, after, copper, regions, vias:plan.vias.length, tracks:plan.tracks.length};
