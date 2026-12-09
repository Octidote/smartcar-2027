// Distribute the photodiode bias supply along the outer edge of the head PCB.
const pcbId = '2c80224f17b3390c';
const rail = 'V3V3_A';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('不是头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部采样板尚未打开');

const outline = (await eda.pcb_PrimitivePolyline.getAll()).find(item => item.getState_Layer() === 11)
    ?.getState_Polygon().getSource();
if (outline?.[0] !== 'CIRCLE' || outline[1] !== 4000 || outline[2] !== 4000 || Math.abs(outline[3] - 1496.063) > 0.1) {
    throw Error('圆形板框已变更');
}
const pours = await eda.pcb_PrimitivePour.getAll();
if (pours.some(pour => pour.getState_Layer() === 1) || !pours.some(pour => pour.getState_Net() === 'GND')) {
    throw Error('PCB 铺铜已变化');
}
const devices = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
for (let i = 1; i <= 8; i++) {
    const device = devices.get(`D${i}`);
    const cathode = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(device.getState_PrimitiveId()))
        .find(pad => pad.padNumber === '2');
    const radius = Math.hypot(cathode.x - 4000, cathode.y - 4000);
    if (cathode.net !== rail || radius < 1400 || radius > 1425) throw Error(`光电管阴极位置不符 D${i}`);
}

function counts(drc) {
    return new Map(drc.find(group => group.name === 'Connection Error')?.list.map(item => [item.name, item.count]));
}

const initial = await eda.pcb_Drc.check(true, false, true);
const before = counts(initial);
const rats = () => eda.pcb_Document.getRatlines({net: rail, page: 1, pageSize: 1});
const startRatlines = (await rats()).total;
if (initial.some(group => group.name !== 'Connection Error') || before.has('GND') || before.get(rail) !== 33) {
    throw Error('模拟供电的 DRC 基线已变化');
}

const segments = 144;
const a = Math.PI / 8;
const gap = Math.PI / 23;
const angle = i => a + gap / 2 + i * (2 * Math.PI - gap) / segments;
const point = (radius, i) => [4000 + radius * Math.cos(angle(i)), 4000 + radius * Math.sin(angle(i))];
const outer = Array.from({length: segments + 1}, (_, i) => point(1476, i));
const inner = Array.from({length: segments + 1}, (_, i) => point(1395, segments - i));
const [first, ...vertices] = [...outer, ...inner, outer[0]];
const boundary = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...vertices.flat()]);
let id;
try {
    const pour = await eda.pcb_PrimitivePour.create(rail, 1, boundary, 'solid', true, 'PD_BIAS_EDGE', 1, 8, false);
    if (!pour) throw Error('光电偏置铜面未生成');
    id = pour.getState_PrimitiveId();
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    const drc = await eda.pcb_Drc.check(true, false, true);
    const issues = drc.filter(group => group.name !== 'Connection Error');
    if (issues.length) throw Error(JSON.stringify(issues.flatMap(group => group.list.flatMap(item =>
        item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
    const after = counts(drc);
    const remaining = (await rats()).total;
    if (after.has('GND') || startRatlines - remaining !== 7 || (await eda.pcb_PrimitivePoured.getAll()).length !== 2 ||
        [...before].some(([net, count]) => net !== rail && after.get(net) !== count)) {
        throw Error(`光电偏置连通性核对失败 ${after.get(rail)}, 飞线 ${remaining}`);
    }
    if (!await eda.pcb_Document.save()) throw Error('光电偏置铺铜未保存');
    return {diodes: 8, analog: after.get(rail), remainingRatlines: remaining,
        unrouted: drc.find(group => group.name === 'Connection Error')?.count ?? 0};
} catch (error) {
    if (id) {
        if (!await eda.pcb_PrimitivePour.delete(id)) throw Error(`光电偏置铜面回退失败 ${error}`);
        await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    }
    await eda.pcb_Document.save();
    throw error;
}
