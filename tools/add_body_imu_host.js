// Add and synchronize the keyed test and host connector on the body logic board.
const pcbId = 'df6d071872b34b46';
const schematicId = 'fa1a79aa3d493b6b';
const pageId = 'd1d58f71299b72a3';
const ref = 'J106';
const position = {x: 665, y: 240};
const supplierId = 'C160390';
const nets = {1: 'GND', 2: 'IMU_SCL', 3: 'IMU_SDA', 4: 'IMU_INT1'};
const expectedPeers = {1: 'U2-1', 2: 'U2-13', 3: 'U2-14', 4: 'U2-4'};
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== schematicId) throw Error('壳内原理图与 PCB1 的关联错误');

async function open(uuid) {
    const tab = await eda.dmt_EditorControl.openDocument(uuid);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('未打开 ' + uuid);
}

await open(pageId);
if ((await eda.dmt_Schematic.getCurrentSchematicPageInfo())?.uuid !== pageId) throw Error('没有打开电源和 IMU 页');
let connector = (await eda.sch_PrimitiveComponent.getAll()).find(item => item.getState_Designator() === ref);
if (!connector) {
    const library = await eda.lib_LibrariesList.getSystemLibraryUuid();
    const parts = await eda.lib_Device.search(supplierId, library, undefined, undefined, 10, 1);
    const device = parts.find(item => item.supplierId === supplierId);
    if (!device) throw Error('未找到 JST 四针座');
    const {x, y} = position;
    connector = await eda.sch_PrimitiveComponent.create(
        {...device, libraryUuid: device.libraryUuid || library}, x, y, undefined, 0, false, true, true,
    );
    if (!connector) throw Error('无法绘制接口');
    const id = connector.getState_PrimitiveId();
    await eda.sch_PrimitiveComponent.modify(id, {designator: ref, x, y, rotation: 0});
    connector = await eda.sch_PrimitiveComponent.get(id);
}
if (connector?.getState_Designator() !== ref || connector.getState_SupplierId() !== supplierId) {
    throw Error('主控接口位号或库器件不符');
}

const connectorId = connector.getState_PrimitiveId();
let pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(connectorId);
if (connector.getState_X() === 995 && connector.getState_Y() === 179) {
    const previous = await eda.sch_PrimitiveWire.getAll();
    const original = pins.filter(pin => nets[pin.pinNumber]).map(pin => previous.find(wire => {
        if (wire.getState_Net() !== nets[pin.pinNumber]) return false;
        const line = wire.getState_Line();
        return line?.length === 4 && line[1] === pin.y && line[3] === pin.y &&
            Math.min(line[0], line[2]) === pin.x - 85 && Math.max(line[0], line[2]) === pin.x;
    }));
    if (original.some(wire => !wire)) throw Error('原 J106 导线与定位记录不符');
    if (!await eda.sch_PrimitiveWire.delete(original)) throw Error('原 J106 导线未移除');
    await eda.sch_PrimitiveComponent.modify(connectorId, position);
    pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(connectorId);
}
const signalPins = pins.filter(pin => pin.pinNumber !== '0');
if (signalPins.length !== 4 || !signalPins.every(pin => nets[pin.pinNumber])) {
    throw Error('接口引脚不符 ' + JSON.stringify(pins));
}
for (const anchor of pins.filter(pin => pin.pinNumber === '0' && !pin.noConnected)) {
    await eda.sch_PrimitivePin.modify(anchor, {noConnected: true});
}
const wires = await eda.sch_PrimitiveWire.getAll();
for (const pin of signalPins) {
    const net = nets[pin.pinNumber];
    const offsets = {0: [80, 0], 90: [0, 25], 180: [-85, 0], 270: [0, -25]};
    const [dx, dy] = offsets[(pin.rotation + 360) % 360];
    const segment = [pin.x, pin.y, pin.x + dx, pin.y + dy];
    const existing = wires.find(wire => {
        const line = wire.getState_Line();
        return line?.length === 4 && (line.every((value, i) => value === segment[i]) ||
            line.every((value, i) => value === segment[(i + 2) % 4]));
    });
    const wire = existing || await eda.sch_PrimitiveWire.create(segment, net);
    if (wire?.getState_Net() !== net) throw Error('未连线 ' + pin.pinNumber);
}

const notes = await eda.sch_PrimitiveText.getAll();
for (const [x, y, content, size] of [
    [555, 301, 'RT1180 姿态接口 · JST 1 mm', 14],
    [555, 281, '信号 3.3 V，主控独立供电。', 11],
]) {
    const note = notes.find(item => item.getState_Content() === content);
    if (note) {
        if (note.getState_X() !== x || note.getState_Y() !== y) {
            await eda.sch_PrimitiveText.modify(note.getState_PrimitiveId(), {x, y});
        }
    } else if (!await eda.sch_PrimitiveText.create(x, y, content, 0, '#15405A', null, size, false)) {
        throw Error('接口说明未写入');
    }
}
const footer = notes.find(item => item.getState_Content() === '原理图草稿 · 电机驱动与 PCB 布局待完成。');
if (footer) await eda.sch_PrimitiveText.modify(footer.getState_PrimitiveId(), {
    content: '壳内逻辑板 · 电机供电与功率驱动为独立支路。',
});
if (!await eda.sch_Document.save()) throw Error('原理图保存失败');
if (!(await eda.sch_Document.waitForAllDocsConsistent({timeoutMs: 30000}))?.ok) throw Error('原理图未同步');

const netfile = await eda.sch_ManufactureData.getNetlistFile('Body-IMU-Host', 'Protel2');
const netlist = new Map();
for (const block of (await netfile.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)) {
    const [net, ...members] = block[1].trim().split(/\r?\n/).map(line => line.trim());
    netlist.set(net, new Set(members.map(line => line.split(/\s+/)[0])));
}
for (const [pin, net] of Object.entries(nets)) {
    const members = netlist.get(net);
    if (!members?.has(ref + '-' + pin) || !members.has(expectedPeers[pin])) throw Error('网表接口不符 ' + net);
}

await open(pcbId);
if ((await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('没有打开壳内 PCB');
const before = await eda.pcb_PrimitiveComponent.getAll();
const layout = new Map(before.map(item => [item.getState_Designator(),
    [item.getState_PrimitiveId(), item.getState_X(), item.getState_Y(), item.getState_Rotation()].join(',')]));
if (!layout.has(ref) && !await eda.pcb_Document.importChanges(undefined, true)) throw Error('接口导入失败');
const parts = await eda.pcb_PrimitiveComponent.getAll();
for (const item of parts.filter(part => part.getState_Designator() !== ref)) {
    const location = [item.getState_PrimitiveId(), item.getState_X(), item.getState_Y(), item.getState_Rotation()].join(',');
    if (layout.get(item.getState_Designator()) !== location) throw Error('导入改变已有器件位置');
}
if (parts.length !== layout.size + (layout.has(ref) ? 0 : 1)) throw Error('导入器件数量不符');
const footprint = parts.find(item => item.getState_Designator() === ref);
if (!footprint) throw Error('新版图缺少 J106');
const coord = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
const id = footprint.getState_PrimitiveId();
if (!layout.has(ref) && !await eda.pcb_PrimitiveComponent.modify(id, {
    x: coord(-17.6), y: coord(-12.1), rotation: 180,
})) throw Error('接口放置失败');

const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(id);
if (!Object.entries(nets).every(([pin, net]) => pads.some(pad => pad.padNumber === pin && pad.net === net))) {
    throw Error('PCB 接口网络不符 ' + JSON.stringify(pads));
}
await eda.pcb_Document.startCalculatingRatline();
return {pins: pads.map(pad => [pad.padNumber, pad.net]), drc: (await eda.pcb_Drc.check(true, false, true))
    .map(group => [group.name, group.count, group.list.map(net => [net.name, net.count])])};
