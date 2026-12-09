// Run in the local project using the EasyEDA Pro CLI. Select power with {"power":true}.
const projectId = '7239b9e3841acf1679d4c0f621eb0a6bfb1a772c5f56a66e25583fcb1d733b4d';
const schematicId = '381c5c2e8a5fc854';
const receiverId = '745895327fd97842';
const analog = 'V3V3_A';
const digital = 'V3V3_D';
const ground = 'GND';
const battery = 'BAT_1S';

const catalog = {
    mcu: 'C22420077', debug: 'C144400', radio: 'C144400', pair: 'C158012',
    zero: 'C21189', pull: 'C98220', bypass: 'C14663', local: 'C15849', bulk: 'C15850',
    converter: 'C15516', battery: 'C20504437', reverse: 'C15127', inductor: 'C408334',
    outputCap: 'C45783', divider: 'C23260',
};
// Board channel order maps to ADC0_A0, A1, A2, A3, A4, A5, A6, A9.
const adcPads = [14, 15, 17, 20, 16, 22, 24, 5];
const mcuSignals = {
    4: 'BAT_SENSE', 8: 'HEAD_RST_N', 11: ground, 12: analog, 13: digital,
    25: 'USB_BIAS_OFF', 28: ground, 29: digital, 32: 'HEAD_ISP_N',
    39: 'RF_CS_N', 40: 'RF_SCK', 41: 'RF_MISO', 42: 'RF_MOSI',
    45: 'RF_IRQ', 46: 'RF_GPIO', 47: ground, 48: digital, 49: 'SWDIO', 50: 'SWCLK',
    51: 'UART_RX', 52: 'UART_TX',
    60: digital, 61: ground,
};
adcPads.forEach((pad, index) => { mcuSignals[pad] = `ADC${index}`; });

const controller = {
    pageName: '头部采样主控',
    parts: [
        ['mcu', 'U200', 320, 505, mcuSignals, 0, true],
        ['zero', 'R201', 170, 710, {1: digital, 2: analog}],
        ['pair', 'J201', 440, 700, {1: digital, 2: ground}],
        ['debug', 'J202', 765, 600, {
            1: digital, 2: 'SWDIO', 3: ground, 4: 'SWCLK', 5: 'HEAD_RST_N',
            6: ground, 7: 'UART_TX', 8: 'UART_RX', 9: 'HEAD_ISP_N', 10: ground,
        }, 90],
        ['radio', 'J203', 1020, 600, {
            1: digital, 2: ground, 3: 'RF_SCK', 4: 'RF_MOSI', 5: 'RF_MISO',
            6: 'RF_CS_N', 7: 'RF_IRQ', 8: 'RF_GPIO', 9: ground,
        }, 90, true],
        ['pull', 'R202', 700, 475, {1: digital, 2: 'HEAD_RST_N'}],
        ['pull', 'R203', 700, 415, {1: digital, 2: 'HEAD_ISP_N'}],
        ['pull', 'R204', 965, 415, {1: 'USB_BIAS_OFF', 2: ground}],
        ['pull', 'R205', 965, 475, {1: digital, 2: 'RF_CS_N'}],
        ['bypass', 'C201', 210, 235, {1: digital, 2: ground}],
        ['bypass', 'C202', 370, 235, {1: digital, 2: ground}],
        ['bypass', 'C203', 530, 235, {1: digital, 2: ground}],
        ['bypass', 'C204', 690, 235, {1: digital, 2: ground}],
        ['local', 'C205', 850, 235, {1: digital, 2: ground}],
        ['bypass', 'C206', 210, 155, {1: analog, 2: ground}],
        ['local', 'C207', 370, 155, {1: analog, 2: ground}],
        ['bypass', 'C208', 700, 350, {1: 'HEAD_RST_N', 2: ground}],
        ['bulk', 'C209', 965, 350, {1: digital, 2: ground}],
    ],
    notes: [
        [70, 785, '珠走玉盘 · 头部采样主控', 18, true],
        [70, 752, '八路光电输出由同一块头部板上的 MCX A153 采样。J1 留作前端调试。', 11],
        [600, 723, 'SWD、串口与无线接口', 14, true],
        [600, 683, 'J202-1 仅作电平参考。短接 9–10 并复位进入 ISP。', 10],
        [840, 645, 'J203 待适配官方准用无线器件。', 10],
        [600, 325, 'USB 未使用。USB 电源脚按 NXP 要求经 10 kΩ 接地。', 10],
        [70, 285, '去耦与复位', 14, true],
        [70, 110, 'C201–C204 分别贴近 13、29、48、60 脚。C206/C207 贴近 12 脚。', 11],
        [70, 83, '台架从 J201 输入稳压 3.3 V 前先断开电池并移除电源页 R301。', 11],
    ],
};

const power = {
    pageName: '头部一节锂电稳压',
    parts: [
        ['battery', 'J301', 155, 615, {1: 'HEAD_BAT_RAW', 2: ground}],
        ['reverse', 'Q301', 300, 615, {1: ground, 2: battery, 3: 'HEAD_BAT_RAW'}],
        ['converter', 'U301', 600, 525, {
            1: 'HEAD_REG_3V3', 2: 'HEAD_SW2', 3: ground, 4: 'HEAD_SW1',
            5: battery, 6: battery, 7: battery, 8: battery, 9: ground,
            10: 'HEAD_REG_3V3', 11: ground,
        }],
        ['inductor', 'L301', 595, 670, {1: 'HEAD_SW1', 2: 'HEAD_SW2'}],
        ['bulk', 'C301', 175, 440, {1: battery, 2: ground}],
        ['bypass', 'C302', 330, 440, {1: battery, 2: ground}],
        ['outputCap', 'C303', 810, 500, {1: 'HEAD_REG_3V3', 2: ground}],
        ['outputCap', 'C304', 1000, 500, {1: 'HEAD_REG_3V3', 2: ground}],
        ['zero', 'R301', 940, 615, {1: 'HEAD_REG_3V3', 2: digital}],
        ['divider', 'R302', 175, 265, {1: battery, 2: 'BAT_SENSE'}],
        ['divider', 'R303', 355, 265, {1: 'BAT_SENSE', 2: ground}],
        ['bypass', 'C305', 545, 265, {1: 'BAT_SENSE', 2: ground}],
    ],
    notes: [
        [70, 785, '珠走玉盘 · 头部独立供电', 18, true],
        [70, 752, '一节带保护锂电池独立供电。台架先用限流电源，从 J301 输入约 3.7 V。', 11],
        [70, 706, '电池输入和反接保护', 14, true],
        [463, 706, '固定 3.3 V 升降压', 14, true],
        [840, 706, '3.3 V 输出隔离位', 14, true],
        [70, 529, 'J301-1 为正极。装接线端子前实测针序。', 10],
        [70, 385, 'C301 靠 VIN/PGND，C302 靠 VINA/GND。', 10],
        [468, 403, '固定 PWM 模式。L301 与两路开关节点的回路应短。', 10],
        [740, 435, 'C303/C304 靠输出和功率地。', 10],
        [790, 560, '从 J201 外供 3.3 V 前移除 R301。', 10],
        [70, 325, '电池电压采样', 14, true],
        [70, 204, 'BAT_SENSE 约等于电池电压的一半，接到 ADC0_A8。', 10],
        [70, 175, '带保护电池须拆下后使用适配的单节充电器。', 10],
    ],
};

const isPower = __CLI__.args?.power === true;
const {pageName, parts, notes} = isPower ? power : controller;
const project = await eda.dmt_Project.getCurrentProjectInfo();
const schematic = await eda.dmt_Schematic.getSchematicInfo(schematicId);
if (project?.uuid !== projectId || !schematic?.page?.some(page => page.uuid === receiverId)) {
    throw Error('当前工程缺少头部光电接收图页');
}

const libraryUuid = await eda.lib_LibrariesList.getSystemLibraryUuid();
const kinds = [...new Set(parts.map(part => part[0]))];
const devices = new Map(await Promise.all(kinds.map(async kind => {
    const code = catalog[kind];
    const matches = await eda.lib_Device.search(code, libraryUuid, undefined, undefined, 10, 1);
    const device = matches.find(match => match.supplierId === code);
    if (!device) throw Error(`未找到器件 ${code}`);
    return [kind, {...device, libraryUuid: device.libraryUuid || libraryUuid}];
})));

let pageId = schematic.page.find(page => page.name === pageName)?.uuid;
if (!pageId) {
    pageId = await eda.dmt_Schematic.createSchematicPage(schematicId);
    if (!pageId || !await eda.dmt_Project.waitForReady() ||
        !await eda.dmt_Schematic.modifySchematicPageName(pageId, pageName)) {
        throw Error(`无法创建图页 ${pageName}`);
    }
}
const tab = await eda.dmt_EditorControl.openDocument(pageId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error(`图页未打开 ${pageName}`);
const page = await eda.dmt_Schematic.getCurrentSchematicPageInfo();
if (page?.uuid !== pageId || page?.parentSchematicUuid !== schematicId) throw Error('当前图页不符');

const planned = new Map(parts.map(part => [part[1], part]));
const initial = new Map((await eda.sch_PrimitiveComponent.getAll())
    .filter(item => item.getState_Designator()).map(item => [item.getState_Designator(), item]));
const moveResetCap = __CLI__.args?.moveResetCap === true && !isPower;
for (const [ref, item] of initial) {
    const part = planned.get(ref);
    const previousResetPosition = moveResetCap && ref === 'C208' &&
        item.getState_X() === 530 && item.getState_Y() === 155;
    if (!part || catalog[part[0]] !== item.getState_SupplierId() ||
        (!previousResetPosition && (part[2] !== item.getState_X() || part[3] !== item.getState_Y()))) {
        throw Error(`图页已存在其他修改，请复核 ${ref}`);
    }
}

function stubSegment(pin, net) {
    const left = Math.max(35, 20 + 5 * net.length);
    const offsets = {0: [45, 0], 90: [0, 30], 180: [-left, 0], 270: [0, -35]};
    const [dx, dy] = offsets[(pin.rotation + 360) % 360];
    return [pin.x, pin.y, pin.x + dx, pin.y + dy];
}

function findStub(wires, segment) {
    return wires.find(wire => {
        const line = wire.getState_Line();
        return Array.isArray(line) && line.length === 4 &&
            (line.every((value, index) => value === segment[index]) ||
             line.every((value, index) => value === segment[(index + 2) % 4]));
    });
}

const expected = new Map();
const liveWires = await eda.sch_PrimitiveWire.getAll();
for (const [kind, ref, x, y, connections, rotation = 0, allowOpen = false] of parts) {
    let instance = initial.get(ref);
    if (!instance) {
        instance = await eda.sch_PrimitiveComponent.create(devices.get(kind), x, y, undefined, rotation, false, true, true);
        if (!instance) throw Error(`无法放置 ${ref}`);
        const id = instance.getState_PrimitiveId();
        await eda.sch_PrimitiveComponent.modify(id, {designator: ref, x, y, rotation, addIntoBom: true, addIntoPcb: true});
        instance = await eda.sch_PrimitiveComponent.get(id);
        if (instance?.getState_Designator() !== ref) throw Error(`位号未成功保存 ${ref}`);
    } else if (instance.getState_X() !== x || instance.getState_Y() !== y) {
        const id = instance.getState_PrimitiveId();
        const oldPins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(id);
        const oldStubs = oldPins.map(pin => findStub(liveWires, stubSegment(pin, connections[pin.pinNumber])));
        if (oldStubs.some((wire, index) => wire?.getState_Net() !== connections[oldPins[index].pinNumber]) ||
            !await eda.sch_PrimitiveWire.delete(oldStubs)) throw Error(`原有引脚附近的导线已变更 ${ref}`);
        await eda.sch_PrimitiveComponent.modify(id, {x, y});
        instance = await eda.sch_PrimitiveComponent.get(id);
        if (instance?.getState_X() !== x || instance?.getState_Y() !== y) throw Error(`未能移动 ${ref}`);
    }
    const pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(instance.getState_PrimitiveId());
    const numbers = new Set(pins.map(pin => String(pin.pinNumber)));
    if (Object.keys(connections).some(number => !numbers.has(number)) ||
        (!allowOpen && pins.some(pin => !connections[pin.pinNumber]))) {
        throw Error(`器件库引脚不符 ${ref} ${JSON.stringify(pins.map(pin => [pin.pinNumber, pin.pinName]))}`);
    }
    for (const pin of pins) {
        const net = connections[pin.pinNumber];
        if (!net) {
            await eda.sch_PrimitivePin.modify(pin, {noConnected: true});
            continue;
        }
        if (!expected.has(net)) expected.set(net, new Set());
        expected.get(net).add(`${ref}-${pin.pinNumber}`);
        const segment = stubSegment(pin, net);
        const existing = findStub(liveWires, segment);
        if (existing && existing.getState_Net() !== net) throw Error(`网络名不一致 ${ref}.${pin.pinNumber}`);
        if (!existing) {
            const wire = await eda.sch_PrimitiveWire.create(segment, net);
            if (wire?.getState_Net() !== net) throw Error(`连线失败 ${ref}.${pin.pinNumber} ${net}`);
        }
    }
}

const existingText = await eda.sch_PrimitiveText.getAll();
for (const [x, y, content, size, bold] of notes) {
    if (existingText.some(item => item.getState_Content() === content)) continue;
    if (!await eda.sch_PrimitiveText.create(x, y, content, 0, '#15405A', null, size, Boolean(bold))) {
        throw Error(`说明文字无法绘制 ${content}`);
    }
}
if (!await eda.sch_Document.save()) throw Error('图页保存失败');
const synced = await eda.sch_Document.waitForAllDocsConsistent({timeoutMs: 30000});
if (!synced?.ok) throw Error(`等待图页同步失败 ${JSON.stringify(synced)}`);

const file = await eda.sch_ManufactureData.getNetlistFile('HeadControl', 'Protel2');
const netlist = new Map();
for (const block of (await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)) {
    const [net, ...pins] = block[1].trim().split(/\r?\n/).map(line => line.trim());
    netlist.set(net, new Set(pins.map(line => line.split(/\s+/)[0])));
}
for (const [net, pins] of expected) {
    const actual = [...(netlist.get(net) || [])].filter(pin => planned.has(pin.split('-')[0]));
    if (actual.length !== pins.size || actual.some(pin => !pins.has(pin))) {
        throw Error(`请复核 ${net}，实际 ${actual}，预期 ${[...pins]}`);
    }
}
const shared = isPower ? [[digital, 'U200-13'], ['BAT_SENSE', 'U200-4'], [ground, 'U200-11']]
    : [[analog, 'J1-1'], [ground, 'J1-2'], ...adcPads.map((_, index) => [`ADC${index}`, `J1-${index + 3}`])];
for (const [net, pin] of shared) {
    if (!netlist.get(net)?.has(pin)) throw Error(`跨页连接缺少 ${net} ${pin}`);
}
return {
    pageId, components: parts.length, networks: expected.size,
    connectedPins: [...expected.values()].reduce((count, pins) => count + pins.size, 0),
    violations: await eda.sch_Drc.check(true, false, true),
};
