const {board, date} = __CLI__.args ?? {};
const layouts = new Map([
    ['PCB1', {pcb: 'df6d071872b34b46', x: 93.642, y: 97.100, angle: 0}],
    ['PCB2', {pcb: '2c80224f17b3390c', x: 101.953, y: 122.622, angle: 0}],
    ['PCB3', {pcb: 'e9be92e510ca103f', x: 82.600, y: 83.933, angle: 0}],
    ['PCB4', {pcb: 'a0a1eb862ee8e4f8', x: 113.600, y: 92.954, angle: 90}],
]);
if (!layouts.has(board)) throw Error('请选择 PCB1、PCB2、PCB3 或 PCB4');
if (typeof date !== 'string' || !/^20\d{6}$/.test(date)) {
    throw Error('请用 YYYYMMDD 提供实际制作日期');
}
const isoDate = date.slice(0, 4) + '-' + date.slice(4, 6) + '-' + date.slice(6);
const parsed = new Date(isoDate);
if (Number.isNaN(parsed.getTime()) || parsed.toISOString().slice(0, 10) !== isoDate) {
    throw Error('制作日期不合法');
}

const {pcb, x, y, angle} = layouts.get(board);
const needsPourExclusion = board === 'PCB4';
for (let attempts = 0; attempts < 15; attempts++) {
    const boards = await eda.dmt_Board.getAllBoardsInfo();
    if (boards?.some(board => board.pcb?.uuid === pcb)) break;
    await new Promise(resolve => setTimeout(resolve, 1000));
}
const tab = await eda.dmt_EditorControl.openDocument(pcb);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb) {
    throw Error('未打开 ' + board);
}
const originalText = await eda.pcb_PrimitiveString.getAll(1);
const text = originalText.map(mark => mark.getState_Text());
if (!text.includes('温州大学') || !text.includes('硅基彼岸')) {
    throw Error('请使用已写入学校和队名的试样工程');
}
if (originalText.some(mark => /^20\d{6}$/.test(mark.getState_Text()))) {
    throw Error('顶层已有日期，先核对现有日期');
}
const regionName = 'PCB4_DATE_TOP';
const mil = mm => Math.round(mm / 0.0254 * 100) / 100;
const drc = async () => (await eda.pcb_Drc.check(true, false, true)).map(group => [group.name, group.count]);
const baseline = await drc();
if (baseline.length) throw Error('添加前 DRC：' + JSON.stringify(baseline));
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildCopperRegionsByLayer(1);
    await eda.pcb_Document.startCalculatingRatline();
};
let region;
const marks = [];
try {
    if (needsPourExclusion) {
        const left = mil(x - 1), right = mil(x + 1);
        const bottom = mil(y - 3.7), top = mil(y + 3.7);
        const points = [left, bottom, 'L', right, bottom, right, top, left, top, left, bottom];
        const regions = await eda.pcb_PrimitiveRegion.getAll();
        if (regions.some(item => item.getState_Layer() === 1 && item.getState_RuleType()?.includes(7) &&
            JSON.stringify(item.getState_ComplexPolygon()?.getSource()) === JSON.stringify(points))) {
            throw Error('已有日期避铜区，先核对现有区域');
        }
        const boundary = eda.pcb_MathPolygon.createPolygon(points);
        // 仅禁止顶层自动覆铜。该区域允许铜字和对应阻焊开窗。
        region = await eda.pcb_PrimitiveRegion.create(1, boundary, [7], regionName, 6, true);
        if (!region) throw Error('未生成日期避铜区');
    }
    for (const layer of [1, 5]) {
        const mark = await eda.pcb_PrimitiveString.create(
            layer, mil(x), mil(y), date, 'default', 49, 6, 5, angle, false, 0, false, false,
        );
        if (!mark) throw Error('日期写入失败，层号 ' + layer);
        marks.push(mark.getState_PrimitiveId());
    }
    if (region) await rebuild();
    const issues = await drc();
    if (issues.length) throw Error('添加后 DRC：' + JSON.stringify(issues));
    if (!await eda.pcb_Document.save()) throw Error('未能保存日期');
} catch (error) {
    const textRestored = !marks.length || await eda.pcb_PrimitiveString.delete(marks);
    const regionRestored = !region || await eda.pcb_PrimitiveRegion.delete([region]);
    if (region) await rebuild();
    if (!textRestored || !regionRestored) throw Error('日期添加失败，副本未能完整还原：' + error);
    throw error;
}
return {board, date, pcb, drc: 0};
