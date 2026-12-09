// Complete the local battery, VIN and output paths after the ground plane is in place.
const boardId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === boardId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前 PCB 不是头部板');
const tab = await eda.dmt_EditorControl.openDocument(boardId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const rawBattery = 'HEAD_BAT_RAW';
const input = 'BAT_1S';
const output = 'HEAD_REG_3V3';
const nets = new Set([rawBattery, input, output]);
const before = await eda.pcb_Drc.check(true, false, true);
const initial = new Map(before.find(group => group.name === 'Connection Error')?.list.map(item => [item.name, item.count]));
if (before.some(group => group.name !== 'Connection Error') || initial.has('GND') ||
    initial.get(rawBattery) !== 2 || initial.get(input) !== 8 || initial.get(output) !== 2) {
    throw Error('当前电源或回流网络状态已变化');
}

const devices = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const pads = new Map();
for (const ref of ['J301', 'Q301', 'U301', 'C301', 'C302', 'C303', 'C304']) {
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(devices.get(ref).getState_PrimitiveId());
    for (const pin of pins) pads.set(`${ref}.${pin.padNumber}`, pin);
}

function pad(ref, net, x, y) {
    const pin = pads.get(ref);
    if (pin?.net !== net || Math.hypot(pin.x - x, pin.y - y) > 0.3) throw Error(`电源焊盘已移位 ${ref}`);
    return [pin.x, pin.y];
}

const battery = pad('J301.1', rawBattery, 4665.3, 3011.8);
const reverseDrain = pad('Q301.3', rawBattery, 4535.4, 3061);
const reverseSource = pad('Q301.2', input, 4498, 3151.6);
const inputCap = pad('C301.1', input, 4411.4, 3252);
const powerIn = pad('U301.5', input, 4426.9, 3291.3);
const enable = pad('U301.6', input, 4518, 3291.3);
const sync = pad('U301.7', input, 4518, 3311);
const logicIn = pad('U301.8', input, 4518, 3330.7);
const logicCap = pad('C302.1', input, 4561, 3346.5);
const secondOutput = pad('C303.1', output, 4291.3, 3503.9);
const firstOutput = pad('C304.1', output, 4496.1, 3464.6);
const routes = [
    [rawBattery, 20, [battery, [4616.1, reverseDrain[1]], reverseDrain]],
    [input, 20, [reverseSource, [reverseSource[0], 3165.4], inputCap]],
    [input, 10, [inputCap, [inputCap[0], 3275.8], powerIn]],
    [input, 10, [inputCap, [4421.4, 3242], [4495.8, 3242], [enable[0], 3264.2], enable]],
    [input, 8, [enable, [4545, enable[1]], [4545, logicIn[1]], logicIn]],
    [input, 8, [sync, [4545, sync[1]]]],
    [input, 8, [[4545, logicIn[1]], logicCap]],
    [output, 16, [secondOutput, [secondOutput[0], 3543.5], [4314.8, 3567], [4395, 3567],
        [4417, 3545], [4417, 3484.6], [4437, firstOutput[1]], firstOutput]],
];

const existing = new Set((await eda.pcb_PrimitivePolyline.getAll()).map(item => item.getState_PrimitiveId()));
try {
    for (const [net, width, nodes] of routes) {
        const [first, ...rest] = nodes;
        const geometry = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        const trace = await eda.pcb_PrimitivePolyline.create(net, 1, geometry, width, false);
        if (trace?.getState_Net() !== net) throw Error(`电源线没有保存 ${net}`);
    }
    const build = await eda.pcb_Drc.check(true, false, true);
    const issues = build.filter(group => group.name !== 'Connection Error');
    if (issues.length) throw Error(JSON.stringify(issues.flatMap(group => group.list.flatMap(item =>
        item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
    const connectionError = build.find(group => group.name === 'Connection Error');
    const counts = new Map(connectionError?.list.map(item => [item.name, item.count]));
    const changed = [...initial].filter(([net, count]) => !nets.has(net) && counts.get(net) !== count);
    if (counts.has(rawBattery) || counts.has(output) || counts.get(input) !== 2 || changed.length || counts.has('GND')) {
        throw Error(`电源连通复查失败 ${JSON.stringify(connectionError?.list.filter(item => nets.has(item.name))
            .map(item => [item.name, item.list.map(issue => issue.obj1?.suffix)]))}`);
    }
    if (!await eda.pcb_Document.save()) throw Error('电源布线未能保存');
    return {routes: routes.length, uncheckedBatteryEndpoints: counts.get(input), openConnections: connectionError?.count ?? 0};
} catch (error) {
    const added = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => !existing.has(item.getState_PrimitiveId()) &&
        nets.has(item.getState_Net()));
    if (added.length && !await eda.pcb_PrimitivePolyline.delete(added)) throw Error(`新增电源线回退失败 ${error}`);
    await eda.pcb_Document.save();
    throw error;
}
