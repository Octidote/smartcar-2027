// Lay out the head board's solid bottom return plane and validated top ground stubs.
const plan = typeof headGroundPlan === 'undefined' ? __CLI__.args : headGroundPlan;
const pcbId = '2c80224f17b3390c';
const headId = '381c5c2e8a5fc854';
const net = 'GND';
if (plan?.drill !== 12 || plan?.diameter !== 24 || plan?.width !== 8 || !plan.vias?.length) {
    throw Error('没有有效的头部回流方案');
}

const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== headId) throw Error('头部 PCB 与原理图的关联不符');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 尚未打开');

const traces = await eda.pcb_PrimitiveLine.getAll();
const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
if (traces.some(line => line.getState_Net() === net) ||
    (await eda.pcb_PrimitiveVia.getAll()).some(via => via.getState_Net() === net) ||
    (await eda.pcb_PrimitivePour.getAll(net, 2)).length) throw Error('PCB 已含地线或底层铺铜');
if ((await eda.pcb_PrimitivePolyline.getAll()).some(line => line.getState_Net() === net)) {
    throw Error('PCB 已含地线');
}
const outline = (await eda.pcb_PrimitivePolyline.getAll()).find(item => item.getState_Layer() === 11)
    ?.getState_Polygon().getSource();
if (outline?.[0] !== 'CIRCLE' || outline[1] !== 4000 || outline[2] !== 4000 ||
    Math.abs(outline[3] - 1496.063) > 0.1) throw Error('圆形板框已变化');

const livePads = new Map();
for (const [ref, number, x, y] of plan.anchors) {
    const device = parts.get(ref);
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(device.getState_PrimitiveId());
    const pin = pins.find(item => item.padNumber === number);
    if (pin?.net !== net || Math.hypot(pin.x - x, pin.y - y) > 0.08) {
        throw Error(`地焊盘的位置已变化 ${ref}.${number}`);
    }
    livePads.set(`${ref}.${number}`, [pin.x, pin.y]);
}

const before = await eda.pcb_Drc.check(true, false, true);
const prev = new Map(before.find(group => group.name === 'Connection Error')?.list.map(item => [item.name, item.count]));
if (before.some(group => group.name === 'Clearance Error') || prev.get(net) !== 71) {
    throw Error('当前头部 PCB 的间距或地网络基线已变化');
}

let pourId;
try {
    for (const [x, y] of plan.vias) {
        const via = await eda.pcb_PrimitiveVia.create(net, x, y, plan.drill, plan.diameter);
        if (via?.getState_Net() !== net) throw Error(`地过孔未写入 ${x}, ${y}`);
    }
    for (const [ref, pin, proposed] of plan.stubs) {
        const points = [livePads.get(`${ref}.${pin}`), ...proposed.slice(1)];
        for (let i = 1; i < points.length; i++) {
            if (Math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]) < 0.1) continue;
            const trace = await eda.pcb_PrimitiveLine.create(net, 1, ...points[i - 1], ...points[i], plan.width, false);
            if (trace?.getState_Net() !== net) throw Error(`接地支线未写入 ${ref}.${pin}`);
        }
    }
    const boundary = eda.pcb_MathPolygon.createPolygon(['CIRCLE', 4000, 4000, 1480]);
    const pour = await eda.pcb_PrimitivePour.create(net, 2, boundary, 'solid', false, 'GND_BOTTOM', 1, 8, false);
    if (!pour) throw Error('未能建立底层地铺铜');
    pourId = pour.getState_PrimitiveId();
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    const regions = await eda.pcb_PrimitivePoured.getAll();
    if (!regions?.length) throw Error('底层铺铜没有生成铜面');
    if (!await eda.pcb_Document.save()) throw Error('底层地铺铜未能保存');

    const drc = await eda.pcb_Drc.check(true, false, true);
    const other = drc.filter(group => group.name !== 'Connection Error');
    if (other.length) throw Error(JSON.stringify(other.map(group => ({name: group.name,
        entries: group.list.flatMap(kind => kind.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix,
            issue.explanation?.param?.minDistance]))}))));
    const connections = drc.find(group => group.name === 'Connection Error');
    const ground = connections?.list.find(item => item.name === net);
    const changed = connections?.list.filter(item => item.name !== net && prev.get(item.name) !== item.count);
    if (changed?.length || (ground?.count ?? 0) > 12) {
        throw Error(`回流网络核对失败 ${JSON.stringify({changed: changed?.map(item => item.name),
            ground: ground?.list.map(issue => issue.obj1?.suffix)})}`);
    }
    return {vias: plan.vias.length, stubs: plan.stubs.length, regionCount: regions.length, ground: ground?.count ?? 0,
        groundLeft: ground?.list.map(issue => issue.obj1?.suffix) || [], unrouted: connections?.count ?? 0};
} catch (error) {
    if (pourId) await eda.pcb_PrimitivePour.delete(pourId);
    const lines = (await eda.pcb_PrimitiveLine.getAll()).filter(line => line.getState_Net() === net);
    const vias = (await eda.pcb_PrimitiveVia.getAll()).filter(via => via.getState_Net() === net);
    if (lines.length && !await eda.pcb_PrimitiveLine.delete(lines)) throw Error(`接地支线回退失败 ${error}`);
    if (vias.length && !await eda.pcb_PrimitiveVia.delete(vias)) throw Error(`地过孔回退失败 ${error}`);
    await eda.pcb_Document.save();
    throw error;
}
