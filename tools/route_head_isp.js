// Replace the short digital rail corner and connect the boot-select pin in one transaction.
const plan = {
    old: [[3787.4, 4137.8], [3785, 4145], [3785, 4155], [3765, 4175], [3695, 4175],
        [3655, 4135], [3655, 3840], [3740, 3755], [3740, 3480], [3700, 3440], [3670, 3440], [3665.3, 3437]],
    power: [
        [16, [[3655, 4110], [3655, 3840], [3740, 3755], [3740, 3480], [3700, 3440], [3670, 3440], [3665.3, 3437]]],
        [8, [[3655, 4110], [3680, 4110], [3698.75, 4091.25], [3766.25, 4091.25],
            [3786.25, 4111.25], [3786.25, 4136.25], [3787.4, 4137.8]]],
    ],
    isp: [
        [1, [[3732.3, 4147.6], [3700, 4147.6], [3691.25, 4148.75]]],
        [2, [[3691.25, 4148.75], [3692.5, 4152.5], [3692.5, 4242.5]]],
        [1, [[3692.5, 4242.5], [3742.5, 4292.5], [3742.5, 4350], [3780, 4387.5], [3780, 4390]]],
    ],
    vias: [[3691.25, 4148.75], [3692.5, 4242.5]],
};
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前工程没有头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const supply = 'V3V3_D';
const boot = 'HEAD_ISP_N';
const near = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) < 0.09;
const untouched = async () => {
    const drc = await eda.pcb_Drc.check(true, false, true);
    const issues = drc.filter(group => group.name !== 'Connection Error').flatMap(group =>
        group.list.flatMap(item => item.list.map(issue =>
            [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])));
    if (issues.length) throw Error(JSON.stringify(issues));
    const connections = drc.find(group => group.name === 'Connection Error');
    return {counts: new Map(connections?.list.filter(item => item.name !== boot)
        .map(item => [item.name, item.count]) ?? []), remaining: connections?.count ?? 0};
};
const rat = net => eda.pcb_Document.getRatlines({net, page: 1, pageSize: 20});
const before = await untouched();
if (before.counts.has('GND') || before.counts.has(supply) || (await rat(boot)).total !== 1) {
    throw Error('ISP 改线的基线不匹配');
}

const all = await eda.pcb_PrimitivePolyline.getAll();
const powerRoutes = all.filter(item => item.getState_Net() === supply && item.getState_LineWidth() === 16 &&
    item.getState_Layer() === 1 && item.getState_Polygon().getSource().length === plan.old.length * 2 + 1);
const old = powerRoutes.find(item => {
    const coords = item.getState_Polygon().getSource().filter(x => typeof x === 'number');
    return plan.old.every((point, index) => near(point, coords.slice(index * 2, index * 2 + 2)));
});
if (!old) throw Error('找不到待调整的数字电源拐角');
const originalPath = old.getState_Polygon().getSource();

const newTracks = [];
const newVias = [];
let removed = false;
async function add(net, width, layer, [start, ...rest]) {
    const path = eda.pcb_MathPolygon.createPolygon([...start, 'L', ...rest.flat()]);
    const track = await eda.pcb_PrimitivePolyline.create(net, layer, path, width, false);
    if (track?.getState_Net() !== net) throw Error(`铜线未写入 ${net}`);
    newTracks.push(track);
}
try {
    for (const [width, points] of plan.power) {
        await add(supply, width, 1, points);
    }
    if (!await eda.pcb_PrimitivePolyline.delete([old])) throw Error('旧数字电源拐角未替换');
    removed = true;
    for (const [x, y] of plan.vias) {
        const via = await eda.pcb_PrimitiveVia.create(boot, x, y, 12, 24);
        if (via?.getState_Net() !== boot) throw Error('ISP 过孔未写入');
        newVias.push(via);
    }
    for (const [layer, points] of plan.isp) {
        await add(boot, 8, layer, points);
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    const after = await untouched();
    const bootRats = await rat(boot);
    if (bootRats.total || after.counts.size !== before.counts.size ||
        [...before.counts].some(([net, count]) => after.counts.get(net) !== count)) {
        const ground = await rat('GND');
        const power = await rat(supply);
        throw Error(JSON.stringify({isp: bootRats.items, ground: ground.items, supply: power.items}));
    }
    if (!await eda.pcb_Document.save()) throw Error('ISP 走线保存失败');
    return {isp: bootRats.total, power: 0, ground: 0, unrouted: after.remaining};
} catch (error) {
    if (newTracks.length && !await eda.pcb_PrimitivePolyline.delete(newTracks)) throw Error(`走线回退失败 ${error}`);
    if (newVias.length && !await eda.pcb_PrimitiveVia.delete(newVias)) throw Error(`过孔回退失败 ${error}`);
    if (removed) {
        const original = eda.pcb_MathPolygon.createPolygon(originalPath);
        if (!await eda.pcb_PrimitivePolyline.create(supply, 1, original, 16, false)) {
            throw Error(`数字电源走线回退失败 ${error}`);
        }
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    throw error;
}
