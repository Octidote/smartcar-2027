// Close the ADC supply island without changing the digital supply or the optical front end.
const plan = {
    vias: [
        ['GND', [3605, 3656]],
        ['ADC0', [3531, 3723]],
        ['ADC0', [3610, 3730]],
        ['V3V3_A', [3604, 3698]],
        ['V3V3_A', [3469, 3548]],
    ],
    routes: [
        ['GND', 1, 8, [[3567, 3641.4], [3590.4, 3641.4], [3605, 3656]]],
        ['ADC0', 1, 8, [[3545, 3730], [3531, 3723]]],
        ['ADC0', 2, 8, [[3531, 3723], [3603, 3723], [3610, 3730]]],
        ['V3V3_A', 1, 8, [[3576.8, 3775.6], [3576.8, 3706.4], [3567, 3696.6]]],
        ['V3V3_A', 1, 8, [[3567, 3696.6], [3602.6, 3696.6], [3604, 3698]]],
        ['V3V3_A', 1, 8, [[3426.4, 3508], [3448, 3508], [3448, 3527], [3469, 3548]]],
        ['V3V3_A', 2, 12, [[3604, 3698], [3600, 3695], [3590, 3685], [3585, 3685],
            [3475, 3575], [3475, 3555], [3469, 3548]]],
        ['V3V3_A', 2, 12, [[3469, 3548], [3465, 3545], [3370, 3545], [3270, 3445],
            [3270, 3325], [3195, 3250], [3195, 3195], [3191.57, 3190.93]]],
    ],
};
const pcbId = '2c80224f17b3390c';
const analog = 'V3V3_A';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前 PCB 不是头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const same = (a, b) => distance(a, b) < 0.08;
const start = line => [line.getState_StartX(), line.getState_StartY()];
const end = line => [line.getState_EndX(), line.getState_EndY()];
const lines = await eda.pcb_PrimitiveLine.getAll();
function exactLine(net, a, b) {
    const found = lines.filter(line => line.getState_Net() === net && line.getState_Layer() === 1 &&
        ((same(start(line), a) && same(end(line), b)) || (same(start(line), b) && same(end(line), a))));
    if (found.length !== 1) throw Error(`待换接短线已变化 ${net}`);
    return found[0];
}
const replacedLines = [exactLine('ADC0', [3610, 3730], [3545, 3730]),
    exactLine('GND', [3567, 3641.4], [3606.6, 3681])];
const originalLines = replacedLines.map(line => ({
    id: line.getState_PrimitiveId(),
    args: [line.getState_Net(), 1, ...start(line), ...end(line), line.getState_LineWidth(), false],
}));
const replacedVia = (await eda.pcb_PrimitiveVia.getAll()).find(via => via.getState_Net() === 'GND' &&
    same([via.getState_X(), via.getState_Y()], [3606.6, 3681]) && via.getState_Diameter() === 24);
if (!replacedVia) throw Error('模拟去耦原有地孔位置不符');

function counts(drc) {
    return new Map(drc.find(group => group.name === 'Connection Error')?.list.map(item => [item.name, item.count]));
}
const rat = async net => (await eda.pcb_Document.getRatlines({net, page: 1, pageSize: 1})).total;
const initial = await eda.pcb_Drc.check(true, false, true);
const before = counts(initial);
const adcBefore = await rat('ADC0');
if (initial.some(group => group.name !== 'Connection Error') || before.has('GND') || before.has('V3V3_D') ||
    await rat(analog) !== 3 || adcBefore !== 2) throw Error('模拟去耦的实际连接基线不符');

const polyBefore = new Set((await eda.pcb_PrimitivePolyline.getAll()).map(item => item.getState_PrimitiveId()));
const viasBefore = new Set((await eda.pcb_PrimitiveVia.getAll()).map(item => item.getState_PrimitiveId()));
try {
    if (!await eda.pcb_PrimitiveLine.delete(replacedLines) || !await eda.pcb_PrimitiveVia.delete(replacedVia)) {
        throw Error('无法拆除指定的 ADC 跨线与地短接');
    }
    for (const [net, point] of plan.vias) {
        if (!(await eda.pcb_PrimitiveVia.create(net, ...point, 12, 24))) throw Error(`过孔未写入 ${net}`);
    }
    for (const [net, layer, width, nodes] of plan.routes) {
        const [first, ...rest] = nodes;
        const shape = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        const added = await eda.pcb_PrimitivePolyline.create(net, layer, shape, width, false);
        if (added?.getState_Net() !== net) throw Error(`走线未写入 ${net}`);
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    const final = await eda.pcb_Drc.check(true, false, true);
    const problems = final.filter(group => group.name !== 'Connection Error');
    if (problems.length) throw Error(JSON.stringify(problems.flatMap(group => group.list.flatMap(item =>
        item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
    const after = counts(final);
    const adcAfter = await rat('ADC0');
    const analogAfter = await rat(analog);
    if (after.has('GND') || after.has('V3V3_D') || analogAfter || adcAfter !== adcBefore ||
        [...before].some(([net, count]) => ![analog, 'ADC0'].includes(net) && after.get(net) !== count)) {
        throw Error(`连通性复查失败 模拟电源飞线 ${analogAfter}，ADC0 飞线 ${adcAfter}`);
    }
    if (!await eda.pcb_Document.save()) throw Error('模拟电源走线未保存');
    return {analogRatlines: analogAfter, adc0Ratlines: adcAfter,
        unrouted: final.find(group => group.name === 'Connection Error')?.count ?? 0};
} catch (error) {
    const addedPolys = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => !polyBefore.has(item.getState_PrimitiveId()));
    const addedVias = (await eda.pcb_PrimitiveVia.getAll()).filter(item => !viasBefore.has(item.getState_PrimitiveId()));
    if (addedPolys.length) await eda.pcb_PrimitivePolyline.delete(addedPolys);
    if (addedVias.length) await eda.pcb_PrimitiveVia.delete(addedVias);
    const lineIds = new Set((await eda.pcb_PrimitiveLine.getAll()).map(item => item.getState_PrimitiveId()));
    for (const {id, args} of originalLines) {
        if (!lineIds.has(id)) await eda.pcb_PrimitiveLine.create(...args);
    }
    if (!(await eda.pcb_PrimitiveVia.getAll()).some(item => item.getState_PrimitiveId() === replacedVia.getState_PrimitiveId())) {
        await eda.pcb_PrimitiveVia.create('GND', 3606.6, 3681, 12, 24);
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.save();
    throw error;
}
