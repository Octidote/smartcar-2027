// Match the school and year markings on PCB1 and PCB2. Leave room for the final team identification.
const id = 'e9be92e510ca103f';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === id);
if (board?.schematic?.uuid !== '0f8686094d4426c7') throw Error('功率板关联不符');
const tab = await eda.dmt_EditorControl.openDocument(id);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== id) throw Error('功率板未打开');
const labels = [['温州大学', -15.8, 82], ['2027', -18.05, 64]];
const layers = [1, 5];
const existing = (await Promise.all(layers.map(layer=>eda.pcb_PrimitiveString.getAll(layer)))).flat();
if (existing.some(item=>labels.some(([text])=>item.getState_Text()===text)) ||
    (await eda.pcb_Drc.check(true,false,true)).length) throw Error('功率板标识或 DRC 基线已变化');
const added = [];
try {
    for (const layer of layers) {
        for (const [text, height, fontSize] of labels) {
            const y = Math.round((4000 + height/.0254)*100)/100;
            const item = await eda.pcb_PrimitiveString.create(layer, 4000, y, text, '黑体', fontSize, 6, 5,
                0, false, 0, false, false);
            if (!item || item.getState_Text() !== text || item.getState_Layer() !== layer) throw Error('功率板标识未写入');
            added.push(item.getState_PrimitiveId());
        }
    }
    const drc = await eda.pcb_Drc.check(true,false,true);
    if (drc.length) throw Error(JSON.stringify(drc.map(g=>[g.name,g.count])));
    if (!await eda.pcb_Document.save()) throw Error('功率板标识未保存');
    return {copper:labels.map(([text])=>text), maskOpenings:added.length/2, drc:0};
} catch (error) {
    if (added.length && !await eda.pcb_PrimitiveString.delete(added)) throw Error(`功率板标识回退失败 ${error}`);
    throw error;
}
