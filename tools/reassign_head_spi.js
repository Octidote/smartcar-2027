// Move the wireless adapter to the shorter LPSPI1 pin group and synchronize the head PCB.
const schematicId = '381c5c2e8a5fc854';
const pageId = 'a758968be0664314';
const pcbId = '2c80224f17b3390c';
const mapping = [
    ['RF_CS_N', '59', '39', 'P3_11'],
    ['RF_SCK', '57', '40', 'P3_10'],
    ['RF_MISO', '58', '41', 'P3_9'],
    ['RF_MOSI', '56', '42', 'P3_8'],
];
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
const schematic = await eda.dmt_Schematic.getSchematicInfo(schematicId);
if (board?.schematic?.uuid !== schematicId || !schematic?.page?.some(page => page.uuid === pageId)) {
    throw Error('找不到头部采样主控图页和对应 PCB');
}
async function open(id) {
    const tab = await eda.dmt_EditorControl.openDocument(id);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('文件未就绪 '+id);
}
async function layout() {
    const parts = await eda.pcb_PrimitiveComponent.getAll();
    const positions = parts.map(part => [part.getState_Designator(), part.getState_X(), part.getState_Y(), part.getState_Rotation()]);
    const tracks = (await eda.pcb_PrimitivePolyline.getAll()).map(item =>
        [item.getState_Net(), item.getState_Layer(), item.getState_LineWidth(), item.getState_Polygon().getSource()]);
    for (const item of await eda.pcb_PrimitiveLine.getAll()) {
        tracks.push([item.getState_Net(), item.getState_Layer(), item.getState_LineWidth(),
            [item.getState_StartX(), item.getState_StartY(), item.getState_EndX(), item.getState_EndY()]]);
    }
    const vias = (await eda.pcb_PrimitiveVia.getAll()).map(item =>
        [item.getState_Net(), item.getState_X(), item.getState_Y(), item.getState_Diameter()]);
    const zones = (await eda.pcb_PrimitivePour.getAll()).map(item => [item.getState_Net(), item.getState_Layer()]);
    const mcu = parts.find(part => part.getState_Designator() === 'U200');
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(mcu.getState_PrimitiveId());
    const padNets = new Map(pads.map(pad => [pad.padNumber, pad.net]));
    const signature = JSON.stringify([positions, tracks, vias, zones].map(items => items.map(item => JSON.stringify(item)).sort()));
    return {signature, padNets};
}
async function pcbProblems() {
    const drc = await eda.pcb_Drc.check(true, false, true);
    if (drc.some(group => group.name !== 'Connection Error')) throw Error('PCB 存在间距或规则错误');
    const items = drc.find(group => group.name === 'Connection Error')?.list ?? [];
    return JSON.stringify(items.map(item => [item.name, item.count]).sort());
}
async function schematicNets() {
    const file = await eda.sch_ManufactureData.getNetlistFile('HeadRadioPinmux', 'Protel2');
    const result = new Map();
    for (const block of (await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)) {
        const [net, ...pins] = block[1].trim().split(/\r?\n/).map(line => line.trim());
        result.set(net, pins.map(line => line.split(/\s+/)[0]).sort());
    }
    return result;
}
async function saveSchematic() {
    if (!await eda.sch_Document.save()) throw Error('原理图未保存');
    if (!(await eda.sch_Document.waitForAllDocsConsistent({timeoutMs: 30000}))?.ok) throw Error('原理图未同步');
}

await open(pcbId);
const initial = await layout();
const originalProblems = await pcbProblems();
for (const [net, from, to] of mapping) {
    if (initial.padNets.get(from) !== net || initial.padNets.get(to)) throw Error('原 PCB 无线引脚不匹配 '+net);
}
await open(pageId);
const mcu = (await eda.sch_PrimitiveComponent.getAll()).find(part => part.getState_Designator() === 'U200');
const pins = new Map((await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(mcu.getState_PrimitiveId()))
    .map(pin => [String(pin.pinNumber), pin]));
const wires = await eda.sch_PrimitiveWire.getAll();
const initialNets = await schematicNets();
const edited = [];
const planned = await Promise.all(mapping.map(async ([net, from, to, name]) => {
    const source = pins.get(from);
    const target = pins.get(to);
    const wire = wires.find(item => {
        if (item.getState_Net() !== net) return false;
        const line = item.getState_Line();
        return line.length === 4 && (line[0] === source.x && line[1] === source.y ||
            line[2] === source.x && line[3] === source.y);
    });
    if (!wire || source.noConnected || !target.noConnected || target.pinName !== name ||
        !initialNets.get(net)?.includes('U200-'+from)) throw Error('原理图无线引脚不匹配 '+net);
    const original = [...wire.getState_Line()];
    const id = wire.getState_PrimitiveId();
    const labels = (await eda.sch_PrimitiveAttribute.getAll(id)).filter(attr =>
        attr.getState_Key() === 'Name' && attr.getState_Value() === net);
    if (labels.length !== 1) throw Error('无线网络缺少唯一标签 '+net);
    const [label] = labels;
    const originalLabel = {x: label.getState_X(), y: label.getState_Y()};
    const dx = target.x - source.x, dy = target.y - source.y;
    const shifted = original.map((value, index) => value + (index % 2 ? dy : dx));
    const shiftedLabel = {x: originalLabel.x + dx, y: originalLabel.y + dy};
    return {net, from, to, source, target, original, shifted, id, label: label.getState_PrimitiveId(),
        originalLabel, shiftedLabel};
}));

let imported = false;
try {
    for (const change of planned) {
        const {net, source, target, shifted, id, label, shiftedLabel} = change;
        edited.push(change);
        await eda.sch_PrimitivePin.modify(target, {noConnected:false});
        if (!await eda.sch_PrimitiveWire.modify(id, {line:shifted, net})) throw Error('无线网络移动失败 '+net);
        if (!await eda.sch_PrimitiveAttribute.modify(label, shiftedLabel)) throw Error('无线标签移动失败 '+net);
        await eda.sch_PrimitivePin.modify(source, {noConnected:true});
    }
    await saveSchematic();
    const actual = await schematicNets();
    const targets = new Map(planned.map(change => [change.net, change]));
    if (actual.size !== initialNets.size || [...initialNets].some(([net,members]) => {
        const change = targets.get(net);
        const expected = change ? members.map(member => member==='U200-'+change.from ? 'U200-'+change.to : member).sort() : members;
        return JSON.stringify(actual.get(net)) !== JSON.stringify(expected);
    })) throw Error('头部原理图出现非预期网络变动');

    await open(pcbId);
    imported = true;
    if (!await eda.pcb_Document.importChanges(undefined, true)) throw Error('无法从原理图同步无线引脚');
    const updated = await layout();
    const expected = new Map(initial.padNets);
    for (const [net,from,to] of mapping) {
        expected.set(from,'');
        expected.set(to,net);
    }
    await eda.pcb_Document.startCalculatingRatline();
    if (updated.signature !== initial.signature || updated.padNets.size !== expected.size ||
        [...expected].some(([pin,net]) => updated.padNets.get(pin) !== net) ||
        await pcbProblems() !== originalProblems) throw Error('PCB 同步后存在非预期变化');
    if (!await eda.pcb_Document.save()) throw Error('头部 PCB 未保存');
    return {assignments: mapping.map(([net,,pin,gpio])=>[net,pin,gpio]), preservedLayout: true};
} catch (error) {
    await open(pageId);
    for (const {net,source,target,original,id,label,originalLabel} of edited.reverse()) {
        await eda.sch_PrimitivePin.modify(source,{noConnected:false});
        if (!await eda.sch_PrimitiveWire.modify(id,{line:original,net})) throw Error('原理图回退失败 '+error);
        if (!await eda.sch_PrimitiveAttribute.modify(label,originalLabel)) throw Error('无线标签回退失败 '+error);
        await eda.sch_PrimitivePin.modify(target,{noConnected:true});
    }
    await saveSchematic();
    if (imported) {
        await open(pcbId);
        if (!await eda.pcb_Document.importChanges(undefined,true) || (await layout()).signature !== initial.signature) {
            throw Error('PCB 回退检查失败 '+error);
        }
        if (!await eda.pcb_Document.save()) throw Error('PCB 回退未保存 '+error);
    }
    throw error;
}
