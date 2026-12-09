// Invoke this file through the EasyEDA Pro CLI in the local smartcar project.
const projectId = '7239b9e3841acf1679d4c0f621eb0a6bfb1a772c5f56a66e25583fcb1d733b4d';
const schematicId = 'fa1a79aa3d493b6b';
const powerPageId = 'd1d58f71299b72a3';
const pageName = '驱动硬件关断';
const rail = 'P3V3_IMU';
const ground = 'GND';

const catalog = {
    supervisor: 'C43698', watchdog: 'C702145', gate: 'C2868022',
    latch: 'C70285', inverter: 'C35740', bypass: 'C14663',
    timing: 'C190577', debounce: 'C15849', pull: 'C98220',
    limiter: 'C21190', series: 'C22962', pair: 'C158012',
    drive: 'C144395', control: 'C144400',
};

const parts = [
    ['supervisor', 'U101', 215, 670, {1: 'FAULT_N', 2: ground, 3: rail, 5: rail, 6: rail}, [4]],
    ['watchdog', 'U102', 215, 490, {
        1: rail, 2: 'WDT_CWD', 3: rail, 4: ground, 5: rail, 6: 'CTRL_HEARTBEAT',
        7: 'FAULT_N', 8: 'FAULT_N', 9: ground,
    }],
    ['gate', 'U103', 550, 580, {
        1: 'SAFE_LOOP_OK', 2: 'FAULT_N', 3: 'HW_CLR_N', 4: 'ARMED_Q', 5: 'RUN_REQ', 6: 'REQ_ARMED',
        7: ground, 8: 'DRIVE_EN', 9: 'HW_CLR_N', 10: 'REQ_ARMED', 11: 'ARM_CLK',
        12: 'ARM_RAW', 13: rail, 14: rail,
    }],
    ['latch', 'U104', 550, 415, {
        1: 'ARM_CLK', 2: 'ARM_D', 4: ground, 5: 'ARMED_Q', 6: 'HW_CLR_N', 7: rail, 8: rail,
    }, [3]],
    ['inverter', 'U105', 550, 280, {2: 'RUN_REQ', 3: ground, 4: 'ARM_D', 5: rail}, [1]],
    ['bypass', 'C101', 130, 605, {1: rail, 2: ground}],
    ['bypass', 'C102', 130, 390, {1: rail, 2: ground}],
    ['bypass', 'C103', 710, 640, {1: rail, 2: ground}],
    ['bypass', 'C104', 710, 415, {1: rail, 2: ground}],
    ['bypass', 'C105', 670, 250, {1: rail, 2: ground}],
    ['timing', 'C106', 310, 390, {1: 'WDT_CWD', 2: ground}],
    ['debounce', 'C107', 355, 125, {1: 'ARM_RAW', 2: ground}],
    ['pull', 'R101', 310, 605, {1: rail, 2: 'FAULT_N'}],
    ['pull', 'R102', 910, 535, {1: 'CTRL_HEARTBEAT', 2: ground}],
    ['pull', 'R103', 910, 485, {1: 'RUN_REQ', 2: ground}],
    ['pull', 'R104', 355, 245, {1: 'SAFE_LOOP_OK', 2: ground}],
    ['pull', 'R105', 355, 185, {1: 'ARM_RAW', 2: ground}],
    ['pull', 'R106', 865, 390, {1: 'START_PERMIT', 2: ground}],
    ['pull', 'R107', 1030, 260, {1: 'DRIVE_EN_L', 2: ground}],
    ['pull', 'R108', 1030, 220, {1: 'DRIVE_EN_R', 2: ground}],
    ['limiter', 'R109', 140, 245, {1: rail, 2: 'STOP_LOOP_SUPPLY'}],
    ['limiter', 'R110', 140, 185, {1: rail, 2: 'ARM_SWITCH_SUPPLY'}],
    ['series', 'R111', 800, 330, {1: 'DRIVE_EN', 2: 'DRIVE_EN_L'}],
    ['series', 'R112', 800, 275, {1: 'DRIVE_EN', 2: 'DRIVE_EN_R'}],
    ['control', 'J101', 995, 655, {
        1: ground, 2: 'RUN_REQ', 3: 'CTRL_HEARTBEAT', 4: 'ARMED_Q', 5: 'START_PERMIT',
        6: 'FAULT_N', 7: 'SAFE_LOOP_OK', 8: ground, 9: rail, 10: 'DRIVE_EN',
    }],
    ['pair', 'J102', 225, 300, {1: 'STOP_LOOP_SUPPLY', 2: 'SAFE_LOOP_OK'}],
    ['pair', 'J103', 225, 125, {1: 'ARM_SWITCH_SUPPLY', 2: 'ARM_RAW'}],
    ['drive', 'J104', 1025, 320, {1: ground, 2: 'DRIVE_EN_L', 3: 'DRIVE_EN_R', 4: 'FAULT_N'}],
    ['pair', 'J105', 1065, 390, {1: ground, 2: 'START_PERMIT'}],
];
const rotationFor = ref => ref === 'J101' ? 90 : 0;

const notes = [
    [68, 778, '珠走玉盘 · 独立驱动关断', 18, true],
    [68, 752, '3.3 V 逻辑由壳内主板供电。信标及赛场协议由主控与发车适配电路处理。', 11],
    [70, 723, '电源监控和外置看门狗', 14, true],
    [70, 360, '本地急停与准备开关', 14, true],
    [70, 334, 'J102 接常闭停机触点。拔出线束时关断。', 11],
    [70, 82, 'J103 接常开准备触点。释放急停后需再次确认。', 11],
    [415, 723, '硬件许可锁存与双路使能', 14, true],
    [410, 500, '任何硬件故障拉低 HW_CLR_N，直接关断并清除锁存。', 10],
    [413, 335, '驱动请求为低时，新的准备沿才能置位 ARMED_Q。', 10],
    [788, 723, '壳内主控接口', 14, true],
    [775, 438, 'J105 为台架发车逻辑输入。赛场接插件待官方定义。', 10],
    [860, 348, 'J104 接双路驱动，故障端仅接开漏。', 11],
    [69, 64, '台架图页。关断时序、供电边界和功率级输入电平须结合实物测量。', 11],
];

const project = await eda.dmt_Project.getCurrentProjectInfo();
if (project?.uuid !== projectId) throw Error('当前打开的工程与预期不符');
const main = await eda.dmt_Schematic.getSchematicInfo(schematicId);
if (!main?.page?.some(sheet => sheet.uuid === powerPageId)) throw Error('未找到壳内主板电源页');
const libraryUuid = await eda.lib_LibrariesList.getSystemLibraryUuid();
const devices = new Map(await Promise.all(Object.entries(catalog).map(async ([kind, code]) => {
    const hits = await eda.lib_Device.search(code, libraryUuid, undefined, undefined, 10, 1);
    const device = hits.find(hit => hit.supplierId === code);
    if (!device) throw Error(`库中未找到 ${code}`);
    return [kind, {...device, libraryUuid: device.libraryUuid || libraryUuid}];
})));

let pageId = main.page.find(sheet => sheet.name === pageName)?.uuid;
if (!pageId) {
    pageId = await eda.dmt_Schematic.createSchematicPage(schematicId);
    if (!pageId) throw Error('创建关断图页失败');
    if (!await eda.dmt_Project.waitForReady()) throw Error(`工程树未同步：${pageId}`);
    if (!await eda.dmt_Schematic.modifySchematicPageName(pageId, pageName)) throw Error(`图页改名失败：${pageId}`);
}
const tab = await eda.dmt_EditorControl.openDocument(pageId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('关断图页未就绪');
const currentPage = await eda.dmt_Schematic.getCurrentSchematicPageInfo();
if (currentPage?.uuid !== pageId || currentPage?.parentSchematicUuid !== schematicId) {
    throw Error('当前图页不属于壳内主板');
}

const initial = new Map((await eda.sch_PrimitiveComponent.getAll())
    .filter(item => item.getState_Designator()).map(item => [item.getState_Designator(), item]));
const planned = new Map(parts.map(part => [part[1], part]));
const refreshLayout = __CLI__.args?.refreshLayout === true;
for (const [ref, item] of initial) {
    const spec = planned.get(ref);
    if (!spec || item.getState_SupplierId() !== catalog[spec[0]] ||
        (!refreshLayout && (spec[2] !== item.getState_X() || spec[3] !== item.getState_Y()))) {
        throw Error(`图页已有其他修改，请复核 ${ref}`);
    }
}

const expected = new Map();
for (const [, ref, , , connections] of parts) {
    for (const [number, net] of Object.entries(connections)) {
        if (!expected.has(net)) expected.set(net, new Set());
        expected.get(net).add(`${ref}-${number}`);
    }
}

async function verifyNetlist() {
    const netfile = await eda.sch_ManufactureData.getNetlistFile('BodyInterlock', 'Protel2');
    const netlist = new Map();
    for (const block of (await netfile.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)) {
        const [net, ...pins] = block[1].trim().split(/\r?\n/).map(line => line.trim());
        netlist.set(net, new Set(pins.map(line => line.split(/\s+/)[0])));
    }
    for (const [net, pins] of expected) {
        const actual = netlist.get(net);
        const here = [...(actual || [])].filter(pin => planned.has(pin.split('-')[0]));
        if (here.length !== pins.size || here.some(pin => !pins.has(pin))) {
            throw Error(`请复核 ${net}，实际 ${here}，预期 ${[...pins]}`);
        }
    }
    for (const shared of [rail, ground]) {
        if (![...netlist.get(shared)].some(pin => !planned.has(pin.split('-')[0]))) {
            throw Error(`未和壳内 P1 共用 ${shared}`);
        }
    }
}

if (refreshLayout) {
    const wires = await eda.sch_PrimitiveWire.getAll();
    const pinCount = [...expected.values()].reduce((count, net) => count + net.size, 0);
    if (initial.size !== parts.length || wires.length !== pinCount ||
        !wires.every(wire => expected.has(wire.getState_Net()))) {
        throw Error('图页已偏离脚本生成的状态');
    }
    await verifyNetlist();
    if (!await eda.sch_PrimitiveWire.delete(wires)) throw Error('无法更新脚本生成的导线');
}

const pinLocations = [];
for (const [kind, ref, x, y, connections, opened = []] of parts) {
    let instance = initial.get(ref);
    const rotation = rotationFor(ref);
    if (!instance) {
        instance = await eda.sch_PrimitiveComponent.create(
            devices.get(kind), x, y, undefined, rotation, false, true, true,
        );
        if (!instance) throw Error(`无法放置 ${ref}`);
        const id = instance.getState_PrimitiveId();
        await eda.sch_PrimitiveComponent.modify(id, {
            designator: ref, x, y, rotation, addIntoBom: true, addIntoPcb: true,
        });
        instance = await eda.sch_PrimitiveComponent.get(id);
        if (instance?.getState_Designator() !== ref) throw Error(`位号未成功保存 ${ref}`);
    } else if (refreshLayout) {
        const id = instance.getState_PrimitiveId();
        await eda.sch_PrimitiveComponent.modify(id, {x, y, rotation});
        instance = await eda.sch_PrimitiveComponent.get(id);
    }
    const pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(instance.getState_PrimitiveId());
    const mapped = new Set([...Object.keys(connections), ...opened.map(String)]);
    for (const pin of pins) {
        const number = String(pin.pinNumber);
        if (!mapped.delete(number)) throw Error(`未处理 ${ref}.${number} 引脚`);
        if (connections[number]) {
            const net = connections[number];
            pinLocations.push({ref, number, net, pin});
        } else {
            await eda.sch_PrimitivePin.modify(pin, {noConnected: true});
        }
    }
    if (mapped.size) throw Error(`器件库引脚不符 ${ref} 缺少 ${[...mapped]} ${JSON.stringify(pins)}`);
}

const existingWires = await eda.sch_PrimitiveWire.getAll();
for (const {ref, number, net, pin} of pinLocations) {
    const leftLength = Math.max(35, 20 + 5 * net.length);
    const offsets = {0: [45, 0], 90: [0, 30], 180: [-leftLength, 0], 270: [0, -35]};
    const offset = offsets[(pin.rotation + 360) % 360];
    if (!offset) throw Error(`不支持的引脚朝向 ${ref}.${number}`);
    const [dx, dy] = offset;
    const segment = [pin.x, pin.y, pin.x + dx, pin.y + dy];
    const existing = existingWires.find(wire => {
        const line = wire.getState_Line();
        return Array.isArray(line) && line.length === 4 &&
            (line.every((value, index) => value === segment[index]) ||
             line.every((value, index) => value === segment[(index + 2) % 4]));
    });
    if (existing && existing.getState_Net() !== net) throw Error(`${ref}.${number} 连到了其他网络`);
    if (!existing) {
        const wire = await eda.sch_PrimitiveWire.create(segment, net);
        if (!wire || wire.getState_Net() !== net) throw Error(`未连线 ${ref}.${number} ${net}`);
    }
}

const existingText = await eda.sch_PrimitiveText.getAll();
for (const [x, y, content, size, bold] of notes) {
    const existing = existingText.find(item => item.getState_Content() === content);
    if (existing) {
        if (refreshLayout && (existing.getState_X() !== x || existing.getState_Y() !== y)) {
            const id = existing.getState_PrimitiveId();
            await eda.sch_PrimitiveText.modify(id, {x, y});
            const moved = await eda.sch_PrimitiveText.get(id);
            if (moved?.getState_X() !== x || moved?.getState_Y() !== y) {
                throw Error(`说明文字未移位 ${content}`);
            }
        }
        continue;
    }
    if (!await eda.sch_PrimitiveText.create(x, y, content, 0, '#15405A', null, size, Boolean(bold))) {
        throw Error(`说明文字无法绘制 ${content}`);
    }
}
if (!await eda.sch_Document.save()) throw Error('关断图页保存失败');
const synced = await eda.sch_Document.waitForAllDocsConsistent({timeoutMs: 30000});
if (!synced?.ok) throw Error(`等待图页同步失败 ${JSON.stringify(synced)}`);

await verifyNetlist();
const violations = await eda.sch_Drc.check(true, false, true);
return {
    pageId, components: parts.length, networks: expected.size,
    connectedPins: pinLocations.length, violations,
};
