// Apply to a working copy of the PCB2 project, then verify the native files.
const schematicId = '381c5c2e8a5fc854';
const pageId = 'a758968be0664314';
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== schematicId || !board.schematic.page?.some(page => page.uuid === pageId)) {
    throw Error('头部原理图或 PCB 标识不符');
}

async function open(id) {
    const tab = await eda.dmt_EditorControl.openDocument(id);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('文档未就绪 ' + id);
}

async function schematicNets() {
    const file = await eda.sch_ManufactureData.getNetlistFile('PCB2-radio-power', 'Protel2');
    return new Map([...(await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)].map(match => {
        const [name, ...rows] = match[1].trim().split(/[\r\n]+/);
        return [name.trim(), rows.map(row => row.trim().split(/\s+/)[0]).sort()];
    }));
}

const originalPath = [3537.4, 4649.6, 'L', 3535, 4645, 3405, 4515, 3405, 4485, 3401.6, 4480.3];
const straightPower = 'V3V3_D';
const radioPower = 'V3V3_RF';
await open(pcbId);
if ((await eda.pcb_Drc.check(true, false, true)).length) throw Error('原 PCB 有 DRC 错误');
const originalTrace = (await eda.pcb_PrimitivePolyline.getAll()).find(piece =>
    piece.getState_Net() === straightPower && piece.getState_Layer() === 1 &&
    JSON.stringify(piece.getState_Polygon().getSource()) === JSON.stringify(originalPath));
if (!originalTrace) throw Error('找不到 J203 的单独供电支路');
const traceId = originalTrace.getState_PrimitiveId();

await open(pageId);
const before = await schematicNets();
if (before.has(radioPower) || !before.get(straightPower)?.includes('J203-1')) throw Error('原供电网不符');
const items = await eda.sch_PrimitiveComponent.getAll();
if (items.some(item => item.getState_Designator() === 'R206')) throw Error('原理图已有 R206');
const wire = (await eda.sch_PrimitiveWire.getAll()).find(piece => piece.getState_Net() === straightPower &&
    JSON.stringify(piece.getState_Line()) === JSON.stringify([950, 560, 1000, 560]));
if (!wire) throw Error('J203 电源引线坐标不符');
const wireId = wire.getState_PrimitiveId();
const label = (await eda.sch_PrimitiveAttribute.getAll(wireId)).find(attr =>
    attr.getState_Key() === 'Name' && attr.getState_Value() === straightPower);
const library = await eda.lib_LibrariesList.getSystemLibraryUuid();
const part = (await eda.lib_Device.search('C21189', library, undefined, undefined, 10, 1))
    .find(item => item.supplierId === 'C21189');
if (!part || !label) throw Error('找不到 0 Ω 器件库或网络标号');
if (!await eda.sch_PrimitiveWire.modify(wireId, {net: radioPower})) throw Error('无法改名 J203 电源网');
const updated = (await eda.sch_PrimitiveAttribute.getAll(wireId)).find(attr => attr.getState_Key() === 'Name');
if (updated?.getState_Value() !== radioPower &&
    !await eda.sch_PrimitiveAttribute.modify(label.getState_PrimitiveId(), {value: radioPower})) {
    throw Error('无法改名 J203 网络标号');
}
const resistor = await eda.sch_PrimitiveComponent.create({...part, libraryUuid: part.libraryUuid || library},
    880, 710, undefined, 0, false, true, true);
if (!resistor) throw Error('无法放置 R206');
const resistorId = resistor.getState_PrimitiveId();
if (!await eda.sch_PrimitiveComponent.modify(resistorId, {designator:'R206', name:'={Value}', addIntoBom:true, addIntoPcb:true})) {
    throw Error('无法写入 R206 位号');
}
const pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(resistorId);
for (const [number, net] of [['1', straightPower], ['2', radioPower]]) {
    const pin = pins.find(item => String(item.pinNumber) === number);
    if (!pin || ![0, 180].includes((pin.rotation + 360) % 360)) throw Error('R206 引脚方向不符');
    const end = pin.x + ((pin.rotation + 360) % 360 === 0 ? 35 : -35);
    if (!await eda.sch_PrimitiveWire.create([pin.x, pin.y, end, pin.y], net)) throw Error('无法连到 ' + net);
}
if (!await eda.sch_Document.save() || !(await eda.sch_Document.waitForAllDocsConsistent({timeoutMs: 25000}))?.ok) {
    throw Error('原理图未保存或未同步');
}
before.set(straightPower, before.get(straightPower).map(pin => pin === 'J203-1' ? 'R206-1' : pin).sort());
before.set(radioPower, ['J203-1', 'R206-2']);
const after = await schematicNets();
if (after.size !== before.size || [...before].some(([net, pins]) =>
    JSON.stringify(pins) !== JSON.stringify(after.get(net)))) throw Error('原理图网表存在额外改动');
const schematicDrc = await eda.sch_Drc.check(true, false, true);
if (schematicDrc.length) throw Error('原理图 DRC ' + JSON.stringify(schematicDrc));

await open(pcbId);
if (!await eda.pcb_Document.importChanges(undefined, true)) throw Error('PCB 导入变更失败');
const pieces = await eda.pcb_PrimitiveComponent.getAll();
const jumper = pieces.find(piece => piece.getState_Designator() === 'R206');
if (!jumper) throw Error('PCB 未导入 R206');
const jumperId = jumper.getState_PrimitiveId();
if (!await eda.pcb_PrimitiveComponent.modify(jumperId, {layer:2, x:3440, y:4552, rotation:0})) {
    throw Error('无法在 J203 供电线上布置 R206');
}
const land = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(jumperId);
const source = land.find(pad => pad.padNumber === '1' && pad.net === straightPower);
const load = land.find(pad => pad.padNumber === '2' && pad.net === radioPower);
if (!source || !load || source.layer !== 2 || load.layer !== 2 || source.x >= load.x) {
    throw Error('R206 焊盘坐标异常');
}

if ((await eda.pcb_PrimitivePolyline.getAll()).some(piece => piece.getState_PrimitiveId() === traceId) &&
    !await eda.pcb_PrimitivePolyline.delete(traceId)) throw Error('无法删除 J203 的直连支路');
for (const [net, x, y] of [[straightPower, 3405, 4518], [radioPower, 3490, 4566]]) {
    if (!await eda.pcb_PrimitiveVia.create(net, x, y, 12, 24)) throw Error('无法放置过孔 ' + net);
}
for (const [net, layer, path] of [
    [straightPower, 1, [3401.6, 4480.3, 'L', 3405, 4485, 3405, 4518]],
    [straightPower, 2, [3405, 4518, 'L', 3405, 4547, source.x, source.y]],
    [radioPower, 2, [load.x, load.y, 'L', 3484, 4566, 3490, 4566]],
    [radioPower, 1, [3490, 4566, 'L', 3490, 4600, 3535, 4645, 3537.4, 4649.6]],
]) {
    const polygon = eda.pcb_MathPolygon.createPolygon(path);
    if (!await eda.pcb_PrimitivePolyline.create(net, layer, polygon, 8, false)) throw Error('无法布通 ' + net);
}
await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
await eda.pcb_Document.startCalculatingRatline();
const drc = await eda.pcb_Drc.check(true, false, true);
if (drc.length) throw Error('PCB DRC ' + JSON.stringify(drc));
if (!await eda.pcb_Document.save()) throw Error('无法保存 PCB');
return {schematicDrc: 0, pcbDrc: 0, parts: pieces.length, power: after.get(radioPower),
    pads: land.map(pad => [pad.padNumber, pad.x, pad.y, pad.net])};
