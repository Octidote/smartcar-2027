// Invoke through the EasyEDA Pro CLI for the local smartcar project.
const projectId = '7239b9e3841acf1679d4c0f621eb0a6bfb1a772c5f56a66e25583fcb1d733b4d';
const pageId = 'd1d58f71299b72a3';
const ground = 'GND';
const raw = 'VBAT_IN';
const fused = 'VBAT_FUSED';
const protectedRail = 'VBAT_PROT';
const parts = [
    {ref: 'F201', sku: 'C185113', x: 355, y: 660, nets: {1: raw, 2: fused}},
    {ref: 'D201', sku: 'C123942', x: 555, y: 660, angle: 180, pins: {1: 'C', 2: 'A'},
     nets: {1: protectedRail, 2: fused}},
    {ref: 'D202', sku: 'C1509120', x: 760, y: 660, nets: {1: fused, 2: ground}},
    {ref: 'D203', sku: 'C123942', x: 975, y: 660, pins: {1: 'C', 2: 'A'},
     nets: {1: protectedRail, 2: ground}},
    {ref: 'C1', sku: 'C77102', before: 'C515687', x: 110, y: 535, nets: {1: protectedRail, 2: ground}},
    {ref: 'C11', sku: 'C77102', x: 620, y: 595, nets: {1: protectedRail, 2: ground}},
    {ref: 'R5', sku: 'C114633', before: 'C141685', x: 535, y: 535, nets: {1: 'BUCK_EN', 2: ground}},
];

const project = await eda.dmt_Project.getCurrentProjectInfo();
if (project?.uuid !== projectId) throw Error('当前打开的工程与预期不符');
const tab = await eda.dmt_EditorControl.openDocument(pageId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('P1 电源页未就绪');
if ((await eda.dmt_Schematic.getCurrentSchematicPageInfo())?.uuid !== pageId) throw Error('当前不是电源页');

async function exportNets() {
    const file = await eda.sch_ManufactureData.getNetlistFile('BodyPower', 'Protel2');
    if (!file) throw Error('无法导出壳内主板网表');
    return new Map([...(await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)]
        .map(block => {
            const [net, ...lines] = block[1].trim().split(/\r?\n/).map(line => line.trim());
            return [net, new Set(lines.map(line => line.split(/\s+/)[0]))];
        }));
}

const current = new Map((await eda.sch_PrimitiveComponent.getAll())
    .filter(item => item.getState_Designator()).map(item => [item.getState_Designator(), item]));
const requiredRefs = {J1: 'C158012', U1: 'C191884', U2: 'C5267406', U3: 'C404027', R4: 'C188257'};
for (const [ref, sku] of Object.entries(requiredRefs)) {
    if (current.get(ref)?.getState_SupplierId() !== sku) throw Error(`原工程位号或器件已改变：${ref}`);
}
for (const spec of parts) {
    const part = current.get(spec.ref);
    if (part && ![spec.sku, spec.before].includes(part.getState_SupplierId())) {
        throw Error(`图上已存在其他器件 ${spec.ref}`);
    }
}
const initialNets = await exportNets();
for (const [net, pin] of [[raw, 'J1-1'], [protectedRail, 'U1-3'], ['BUCK_EN', 'U1-5']]) {
    if (!initialNets.get(net)?.has(pin)) throw Error(`基准接线不符 ${net} ${pin}`);
}
const lib = await eda.lib_LibrariesList.getSystemLibraryUuid();
const devices = new Map(await Promise.all([...new Set(parts.map(part => part.sku))].map(async sku => {
    const items = await eda.lib_Device.search(sku, lib, undefined, undefined, 10, 1);
    const device = items.find(item => item.supplierId === sku);
    if (!device) throw Error(`元件库缺少 ${sku}`);
    return [sku, {...device, libraryUuid: device.libraryUuid || lib}];
})));
for (const spec of parts.filter(item => item.pins)) {
    const device = devices.get(spec.sku);
    const geometry = await eda.lib_Symbol.getGeometry(device.symbolUuid, device.libraryUuid);
    if (!geometry?.pins?.every(pin => spec.pins[pin.pinNumber] === pin.pinName)) {
        throw Error(`二极管极性需复核：${spec.ref}`);
    }
}

function hasEnd(line, x, y) {
    return Array.isArray(line) && line.length === 4 &&
        ((line[0] === x && line[1] === y) || (line[2] === x && line[3] === y));
}

async function pinsOf(item) {
    return await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId());
}

for (const spec of parts) {
    let item = current.get(spec.ref);
    const previousWires = new Map();
    if (item && item.getState_SupplierId() !== spec.sku) {
        const wires = await eda.sch_PrimitiveWire.getAll();
        for (const pin of await pinsOf(item)) {
            const matches = wires.filter(wire => hasEnd(wire.getState_Line(), pin.x, pin.y));
            if (matches.length !== 1 || matches[0].getState_Net() !== spec.nets[pin.pinNumber]) {
                throw Error(`替换前接线不符 ${spec.ref}.${pin.pinNumber}`);
            }
            previousWires.set(String(pin.pinNumber), {id:matches[0].getState_PrimitiveId(), oldPin:pin,
                line:matches[0].getState_Line()});
        }
        if (!await eda.sch_PrimitiveComponent.delete(item.getState_PrimitiveId())) {
            throw Error(`无法替换原器件 ${spec.ref}`);
        }
        item = undefined;
    }
    if (!item) {
        item = await eda.sch_PrimitiveComponent.create(
            devices.get(spec.sku), spec.x, spec.y, undefined, spec.angle ?? 0, false, true, true,
        );
        if (!item) throw Error(`无法放置 ${spec.ref}`);
        const id = item.getState_PrimitiveId();
        await eda.sch_PrimitiveComponent.modify(id, {designator:spec.ref, x:spec.x, y:spec.y});
        item = await eda.sch_PrimitiveComponent.get(id);
        if (item?.getState_Designator() !== spec.ref) throw Error(`位号未保存 ${spec.ref}`);
    }
    for (const pin of await pinsOf(item)) {
        const number = String(pin.pinNumber);
        const net = spec.nets[number];
        if (!net) throw Error(`缺少 ${spec.ref}.${number} 接线定义`);
        const wires = await eda.sch_PrimitiveWire.getAll();
        const old = previousWires.get(number);
        const attached = wires.find(wire => hasEnd(wire.getState_Line(), pin.x, pin.y));
        if (attached) {
            if (attached.getState_Net() !== net) throw Error(`新引脚接到错误网络 ${spec.ref}.${number}`);
            continue;
        }
        if (old && wires.some(wire => wire.getState_PrimitiveId() === old.id)) {
            const [x1,y1,x2,y2] = old.line;
            const line = x1 === old.oldPin.x && y1 === old.oldPin.y ? [pin.x,pin.y,x2,y2] : [x1,y1,pin.x,pin.y];
            await eda.sch_PrimitiveWire.modify(old.id, {line, net});
            continue;
        }
        const offsets = {0:[40,0], 90:[0,30], 180:[-55,0], 270:[0,-30]};
        const [dx,dy] = offsets[(pin.rotation + 360) % 360];
        const wire = await eda.sch_PrimitiveWire.create([pin.x,pin.y,pin.x+dx,pin.y+dy], net);
        if (!wire || wire.getState_Net() !== net) throw Error(`连线失败 ${spec.ref}.${number}`);
    }
}

for (const [ref, outputs] of [['U2', ['9','10','11']], ['U3', ['4']]]) {
    for (const pin of await pinsOf(current.get(ref))) {
        if (outputs.includes(String(pin.pinNumber))) {
            await eda.sch_PrimitivePin.modify(pin, {noConnected:true});
        }
    }
}

const existingText = await eda.sch_PrimitiveText.getAll();
const replacements = [
    [/^珠走玉盘 · 壳内主板/, 58, 775, '珠走玉盘 · 壳内主板 · 电源和 IMU', 18],
    [/^电池输入 · J1/, 64, 710, '3S 逻辑电池输入 · J1', 14],
    [/^VBAT_PROT 从电池保护电路进入/, 55, 125,
     '逻辑电源先经过保险丝、防反接二极管和瞬态钳位。J1 仅供逻辑支路。', 10],
    [/^原理图草稿 v0\.2/, 55, 85, '原理图草稿 · 电机驱动与 PCB 布局待完成。', 10],
];
for (const [pattern, x, y, content, fontSize] of replacements) {
    const label = existingText.find(text => pattern.test(text.getState_Content()));
    if (label) {
        await eda.sch_PrimitiveText.modify(label.getState_PrimitiveId(), {x,y,content,fontSize});
    }
}
const notes = [
    [64, 740, '3S 电池满充 12.6 V。逻辑电源和电机母线分开。', 11],
    [296, 705, 'F201 逻辑支路保险丝', 11],
    [496, 705, 'D201 防反接与反灌', 11],
    [707, 705, 'D202 双向钳位', 11],
    [916, 705, 'D203 负向钳位', 11],
];
for (const [x,y,content,size] of notes) {
    if (existingText.some(text => text.getState_Content() === content)) continue;
    if (!await eda.sch_PrimitiveText.create(x,y,content,0,'#15405A',null,size,false)) {
        throw Error(`无法绘制说明 ${content}`);
    }
}
if (!await eda.sch_Document.save()) throw Error('P1 保存失败');
if (!(await eda.sch_Document.waitForAllDocsConsistent({timeoutMs:30000}))?.ok) {
    throw Error('P1 尚未同步');
}

const expected = new Map([...initialNets].map(([net, pins]) => [net, new Set(pins)]));
for (const spec of parts) {
    for (const [number, net] of Object.entries(spec.nets)) {
        if (!expected.has(net)) expected.set(net, new Set());
        expected.get(net).add(`${spec.ref}-${number}`);
    }
}
const verified = await exportNets();
for (const [net, pins] of expected) {
    const actual = verified.get(net);
    if (actual?.size !== pins.size || [...pins].some(pin => !actual.has(pin))) {
        throw Error(`网表需复核 ${net}。实际：${[...(actual || [])]}；预期：${[...pins]}`);
    }
}
if (verified.size !== expected.size) throw Error('出现意外的额外网络');
const confirmed = (await eda.sch_PrimitiveComponent.getAll()).filter(item => parts.some(p => p.ref === item.getState_Designator()));
if (confirmed.length !== parts.length || confirmed.some(item =>
    parts.find(p => p.ref === item.getState_Designator()).sku !== item.getState_SupplierId())) {
    throw Error('落图后的器件料号与设计不符');
}
return {
    newParts: parts.filter(p => !p.before).length,
    updatedParts: parts.filter(p => p.before).length,
    nets: [raw, fused, protectedRail, 'BUCK_EN'].map(net => [net,[...verified.get(net)]]),
    warnings: await eda.sch_Drc.check(true, false, true),
};
