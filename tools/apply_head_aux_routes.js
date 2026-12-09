// Copy layout routes into the native board and keep only connections validated by DRC.
const plan = typeof headAuxPlan === 'undefined' ? __CLI__.args : headAuxPlan;
const pcbId = '2c80224f17b3390c';
const domain = {REFBUF: 3, REFDIV: 4, REF165: 18, BAT_SENSE: 4, BAT_1S: 2};
if (!plan?.routes?.length || !Object.keys(plan.expected || {}).every(net => Object.hasOwn(domain, net))) {
    throw Error('辅助信号布线方案不符');
}
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('未找到头部 PCB');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 尚未打开');

const devices = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const anchors = [];
for (const [ref, number, net, x, y] of plan.anchors) {
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(devices.get(ref).getState_PrimitiveId());
    const pin = pins.find(pin => pin.padNumber === number);
    if (pin?.net !== net || Math.hypot(pin.x - x, pin.y - y) > 0.08) throw Error(`焊盘位置或网络已变化 ${ref}.${number}`);
    anchors.push([net, pin.x, pin.y]);
}
function snapEndpoint(net, point) {
    const pin = anchors.find(([name, x, y]) => name === net && Math.hypot(x - point[0], y - point[1]) < 0.08);
    return pin ? pin.slice(1) : point;
}

function counts(drc) {
    return new Map(drc.find(group => group.name === 'Connection Error')?.list.map(item => [item.name, item.count]));
}

let drc = await eda.pcb_Drc.check(true, false, true);
let previous = counts(drc);
if (drc.some(group => group.name !== 'Connection Error') || previous.has('GND') ||
    Object.keys(plan.expected).some(net => previous.get(net) !== domain[net])) throw Error('辅助信号的 DRC 基线不符');

const results = [];
for (const [net, expected] of Object.entries(plan.expected)) {
    const already = new Set((await eda.pcb_PrimitivePolyline.getAll()).filter(line => line.getState_Net() === net)
        .map(line => line.getState_PrimitiveId()));
    try {
        for (const [, width, points] of plan.routes.filter(route => route[0] === net)) {
            const [first, ...rest] = points.map((point, i) => i === 0 || i === points.length - 1
                ? snapEndpoint(net, point) : point);
            const curve = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
            const trace = await eda.pcb_PrimitivePolyline.create(net, 1, curve, width, false);
            if (trace?.getState_Net() !== net) throw Error('铜线未落在预期网络');
        }
        drc = await eda.pcb_Drc.check(true, false, true);
        const clear = drc.filter(group => group.name !== 'Connection Error');
        if (clear.length) throw Error(JSON.stringify(clear.flatMap(group => group.list.flatMap(kind => kind.list.map(issue =>
            [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
        const after = counts(drc);
        if ((after.get(net) ?? 0) !== expected || [...previous].some(([name, count]) => name !== net && after.get(name) !== count)) {
            throw Error(`剩余连接数 ${after.get(net) ?? 0}，预期 ${expected}`);
        }
        previous = after;
        results.push({net, remaining: expected});
    } catch (error) {
        const added = (await eda.pcb_PrimitivePolyline.getAll()).filter(line => line.getState_Net() === net &&
            !already.has(line.getState_PrimitiveId()));
        if (added.length && !await eda.pcb_PrimitivePolyline.delete(added)) throw Error(`${net} 回退错误 ${error}`);
        results.push({net, error: String(error)});
    }
}
drc = await eda.pcb_Drc.check(true, false, true);
const finalCounts = counts(drc);
if (drc.some(group => group.name !== 'Connection Error') || finalCounts.has('GND') ||
    finalCounts.size !== previous.size || [...previous].some(([name, count]) => finalCounts.get(name) !== count)) {
    throw Error(`辅助信号最终复查不通过 ${JSON.stringify(results)}`);
}
if (!await eda.pcb_Document.save()) throw Error('辅助信号线路没有保存');
return {results, unrouted: drc.find(group => group.name === 'Connection Error')?.count ?? 0};
