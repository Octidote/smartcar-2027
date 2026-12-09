// Import an optical route plan with the EasyEDA Pro CLI and commit only after DRC.
const plan = typeof headAnalogPlan === 'undefined' ? __CLI__.args : headAnalogPlan;
if (!plan?.channels?.length || !plan.routes?.length || !plan.anchors?.length) throw Error('没有可导入的光电布线');

const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('未找到头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const adcMode = plan.mode === 'adc';
const prefixes = adcMode ? ['ADC'] : ['SUM', 'PD', 'BP', 'OUT'];
const nets = new Set(plan.channels.flatMap(channel => prefixes.map(prefix => `${prefix}${channel}`)));
if (plan.routes.some(([net, width, points]) => !nets.has(net) || width !== 8 || !points?.length)) {
    throw Error('导入文件含有其他网络或无效走线');
}
const existing = [...await eda.pcb_PrimitiveLine.getAll(), ...await eda.pcb_PrimitivePolyline.getAll()];
if (existing.some(trace => nets.has(trace.getState_Net()))) throw Error('规划的模拟网络已有走线');

const refs = new Set(plan.anchors.map(anchor => anchor[0]));
const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const movable = new Set(plan.channels.flatMap(i => adcMode ? [`C${4 + 5 * i}`] : [
    `R${1 + 4 * i}`, `R${2 + 4 * i}`, `R${3 + 4 * i}`, `C${2 + 5 * i}`,
]));
if (adcMode && !existing.some(trace => ['V3V3_A', 'GND'].includes(trace.getState_Net()))) {
    movable.add('C206');
    movable.add('C207');
}
for (const [ref, oldX, oldY, oldRotation] of plan.placements || []) {
    const item = parts.get(ref);
    if (!movable.has(ref) || !item || Math.hypot(item.getState_X() - oldX, item.getState_Y() - oldY) > 0.05 ||
        item.getState_Rotation() !== oldRotation) throw Error(`不能移动已有放置修改的器件 ${ref}`);
}

const added = [];
const moved = [];
try {
    for (const [ref, oldX, oldY, oldRotation, x, y, rotation] of plan.placements || []) {
        const id = parts.get(ref).getState_PrimitiveId();
        await eda.pcb_PrimitiveComponent.modify(id, {x, y, rotation});
        moved.push([id, {x: oldX, y: oldY, rotation: oldRotation}, ref]);
    }

    const actualPads = new Map();
    for (const ref of refs) {
        for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId())) {
            actualPads.set(`${ref}.${pad.padNumber}`, pad);
        }
    }
    for (const [ref, num, net, x, y] of plan.anchors) {
        const actual = actualPads.get(`${ref}.${num}`);
        if (actual?.net !== net || Math.hypot(actual.x - x, actual.y - y) > 0.25) {
            throw Error(`导入前焊盘位置或网络不符 ${ref}.${num} ${actual?.x} ${actual?.y}`);
        }
    }

    function snapEndpoint(net, node) {
        const anchor = plan.anchors.find(([, , name, x, y]) => name === net &&
            Math.hypot(node[0] - x, node[1] - y) < 0.25);
        if (!anchor) return node;
        const pad = actualPads.get(`${anchor[0]}.${anchor[1]}`);
        return [pad.x, pad.y];
    }

    for (const [net, width, nodes] of plan.routes) {
        const points = nodes.map((node, index) => index === 0 || index === nodes.length - 1
            ? snapEndpoint(net, node) : node);
        if (adcMode) {
            for (const [index, start] of points.slice(0, -1).entries()) {
                const end = points[index + 1];
                const line = await eda.pcb_PrimitiveLine.create(net, 1, ...start, ...end, width, false);
                if (line?.getState_Net() !== net) throw Error(`走线写入失败 ${net}`);
                added.push(line.getState_PrimitiveId());
            }
            continue;
        }
        const [first, ...rest] = points;
        const geometry = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        const trace = await eda.pcb_PrimitivePolyline.create(net, 1, geometry, width, false);
        if (trace?.getState_Net() !== net) throw Error(`走线写入失败 ${net}`);
        added.push(trace.getState_PrimitiveId());
    }

    if (adcMode && !await eda.pcb_Document.save()) throw Error('无法同步 ADC 扇出');
    let drc = await eda.pcb_Drc.check(true, false, true);
    const clearance = drc.find(group => group.name === 'Clearance Error');
    if (clearance) throw Error(JSON.stringify(clearance.list.flatMap(kind => kind.list.map(issue =>
        [issue.obj1.suffix, issue.obj2.suffix, issue.explanation.param.minDistance]))));
    let connections = drc.find(group => group.name === 'Connection Error');
    const incomplete = connections?.list.filter(group => nets.has(group.name)) || [];
    const rejected = [];
    if (adcMode) {
        for (const channel of plan.channels) {
            const net = `ADC${channel}`;
            const group = incomplete.find(item => item.name === net);
            const remaining = group?.list.map(item => item.obj1.suffix.split(': ').at(-1)) || [];
            const capAndAdc = plan.anchors.filter(anchor => anchor[2] === net)
                .filter(([ref, pin]) => remaining.includes(`${ref}_${pin}`));
            // EasyEDA may represent the newly connected group by a pad or by its trace ID.
            if (remaining.length !== 3 || capAndAdc.length > 1 || !remaining.includes(`R${4 + 4 * channel}_2`) ||
                !remaining.includes(`J1_${3 + channel}`)) {
                rejected.push(channel);
            }
        }
        if (rejected.length === plan.channels.length) throw Error('没有 ADC 连接通过验证');
        if (rejected.length) {
            const rejectedNets = new Set(rejected.map(i => `ADC${i}`));
            const rejectedCaps = new Set(rejected.map(i => `C${4 + 5 * i}`));
            if (rejected.includes(0)) {
                rejectedCaps.add('C206');
                rejectedCaps.add('C207');
            }
            const rejectedLines = (await eda.pcb_PrimitiveLine.getAll()).filter(line => rejectedNets.has(line.getState_Net()));
            if (!await eda.pcb_PrimitiveLine.delete(rejectedLines)) throw Error('未验证的 ADC 走线未能回退');
            for (const [id, position, ref] of moved) {
                if (rejectedCaps.has(ref)) await eda.pcb_PrimitiveComponent.modify(id, position);
            }
            if (!await eda.pcb_Document.save()) throw Error('部分 ADC 走线未能同步');
            drc = await eda.pcb_Drc.check(true, false, true);
            connections = drc.find(group => group.name === 'Connection Error');
            const reports = new Map(connections?.list.map(item => [item.name, item.count]));
            if (drc.some(item => item.name === 'Clearance Error') ||
                plan.channels.some(i => reports.get(`ADC${i}`) !== (rejected.includes(i) ? 4 : 3))) {
                throw Error('部分 ADC 走线回退后复查失败');
            }
        }
    } else if (incomplete.length) {
        throw Error(`模拟网络仍有未接焊盘 ${incomplete.map(group => group.name)}`);
    }
    if (!await eda.pcb_Document.save()) throw Error('PCB 保存失败');
    const channels = plan.channels.filter(i => !rejected.includes(i));
    const traces = (await (adcMode ? eda.pcb_PrimitiveLine : eda.pcb_PrimitivePolyline).getAll())
        .filter(trace => nets.has(trace.getState_Net())).length;
    return {channels, rejected, traces, clearance: 0,
        unrouted: connections?.count ?? 0};
} catch (error) {
    if (added.length) {
        const primitive = adcMode ? eda.pcb_PrimitiveLine : eda.pcb_PrimitivePolyline;
        const newTraces = (await primitive.getAll()).filter(trace => nets.has(trace.getState_Net()));
        if (!await primitive.delete(newTraces)) throw Error(`走线未能回退 ${error}`);
        if ((await primitive.getAll()).some(trace => nets.has(trace.getState_Net()))) {
            throw Error(`走线回退不完整 ${error}`);
        }
    }
    for (const [id, before] of moved) await eda.pcb_PrimitiveComponent.modify(id, before);
    await eda.pcb_Document.save();
    throw error;
}
