// Synchronize the body power, IMU and hardware interlock schematics into their PCB.
const schematicId = 'fa1a79aa3d493b6b';
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
const schematic = await eda.dmt_Schematic.getSchematicInfo(schematicId);
if (board?.schematic?.uuid !== schematicId || !schematic?.page?.some(page => page.name === '驱动硬件关断')) {
    throw Error('找不到壳内 PCB 或硬件关断原理图');
}
async function open(uuid) {
    const tab = await eda.dmt_EditorControl.openDocument(uuid);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('文件未就绪 '+uuid);
}
const sources = new Set();
for (const page of schematic.page) {
    await open(page.uuid);
    for (const device of await eda.sch_PrimitiveComponent.getAll()) {
        const ref = device.getState_Designator();
        if (!ref || device.getState_AddIntoPcb?.() === false) continue;
        if (sources.has(ref)) throw Error('原理图器件位号重复 '+ref);
        sources.add(ref);
    }
}
const file = await eda.sch_ManufactureData.getNetlistFile('Body-Import-Audit', 'Protel2');
const expected = new Map();
for (const block of (await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)) {
    const [net,...members] = block[1].trim().split(/\r?\n/).map(line => line.trim());
    for (const member of members) {
        const pin = member.split(/\s+/)[0];
        const split = pin.lastIndexOf('-');
        if (sources.has(pin.slice(0,split))) expected.set(pin,net);
    }
}
if (!sources.size || !expected.size) throw Error('壳内原理图网表为空');

await open(pcbId);
if ((await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('当前 PCB 不是壳内主板');
if ((await eda.pcb_PrimitiveComponent.getAll()).length) throw Error('壳内 PCB 已导入，须按现有版图同步');
if (!await eda.pcb_Document.importChanges(undefined,true)) throw Error('壳内器件与网络导入失败');
const parts = await eda.pcb_PrimitiveComponent.getAll();
if (parts.length !== sources.size || parts.some(part => !sources.has(part.getState_Designator()))) {
    throw Error(`原理图与 PCB 器件清单不一致 ${parts.length} / ${sources.size}`);
}
const actual = new Map();
for (const part of parts) {
    const ref = part.getState_Designator();
    for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId())) {
        if (pad.net) actual.set(ref+'-'+pad.padNumber,pad.net);
    }
}
const different = [...expected].filter(([pin,net]) => actual.get(pin) !== net);
if (different.length) throw Error('壳内 PCB 网络映射不符 '+JSON.stringify(different));
const nets = new Set(actual.values());
if (!['VBAT_PROT','P3V3_IMU','DRIVE_EN','GND'].every(net => nets.has(net))) {
    throw Error('壳内 PCB 缺少电源或关断网络');
}
if (!await eda.pcb_Document.save()) throw Error('壳内 PCB 未保存');
return {pcbId, footprints:parts.length, schematicPinsVerified:expected.size, usedNets:nets.size};
