// Use ONLY on a private copy of the four-board reserve. No date, QR or order.
if (__CLI__.args?.copy !== 'PCB4-2027-review') throw Error('请在未写日期的四板审查副本上执行');
const id = 'a0a1eb862ee8e4f8';
const tab = await eda.dmt_EditorControl.openDocument(id);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)
    || (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== id) throw Error('PCB4 未打开');
const drc = async () => (await eda.pcb_Drc.check(true, false, true)).map(g => [g.name, g.count]);
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildCopperRegionsByLayer(1);
    await eda.pcb_Document.startCalculatingRatline();
};
for (const layer of [1, 5]) {
    const text = (await eda.pcb_PrimitiveString.getAll(layer)).map(m => m.getState_Text());
    if (text.length !== 2 || !text.includes('温州大学') || !text.includes('硅基彼岸')) {
        throw Error('需要原版 PCB4，仅有校名与队名');
    }
}
if ((await drc()).length) throw Error('基线 DRC 未通过');
const marks = [];
try {
    for (const layer of [1, 5]) {
        const t = await eda.pcb_PrimitiveString.create(
            layer, 4572.83, 3950, '2027', 'default', 55, 6, 5, 90, false, 0, false, false,
        );
        if (!t || t.getState_Layer() !== layer) throw Error('无法写入年份');
        marks.push(t.getState_PrimitiveId());
    }
    await rebuild();
    const problems = await drc();
    if (problems.length) throw Error(JSON.stringify(problems));
    if (!await eda.pcb_Document.save()) throw Error('无法保存');
} catch (e) {
    if (marks.length && !await eda.pcb_PrimitiveString.delete(marks)) throw Error('请弃用副本，回退失败');
    await rebuild();
    throw e;
}
return {board:'PCB4', marks, drc:0};
