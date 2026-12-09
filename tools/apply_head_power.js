// Apply head power and sampling routes and keep blocks that pass connectivity checks.
const plan = typeof headPowerPlan === 'undefined' ? __CLI__.args : headPowerPlan;
const rails = ['V3V3_D', 'V3V3_A'];
const sampling = Array.from({length: 8}, (_, index) => `ADC${index}`);
const signalNets = {
    sampling,
    reference: ['REF165'],
    debug: ['HEAD_RST_N', 'HEAD_ISP_N', 'SWDIO', 'SWCLK', 'UART_RX', 'UART_TX', 'USB_BIAS_OFF'],
    radio: ['RF_CS_N', 'RF_SCK', 'RF_MOSI', 'RF_MISO', 'RF_IRQ', 'RF_GPIO'],
};
const allowed = plan?.ratlineVerification ? signalNets[plan.mode] ?? rails : rails;
const pcbId = '2c80224f17b3390c';
if (!plan?.blocks?.length || !plan.blocks.every(block => allowed.includes(block.net))) throw Error('缺少有效的头部布线');

const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前 PCB 不是头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const anchors = [];
for (const [ref, num, net, x, y] of plan.anchors) {
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId());
    const pad = pins.find(pin => pin.padNumber === num);
    if (pad?.net !== net || Math.hypot(pad.x - x, pad.y - y) > 0.08) throw Error(`头部焊盘不符 ${ref}.${num}`);
    anchors.push({net, x: pad.x, y: pad.y});
}

function snap(net, point) {
    const item = anchors.find(({net: name, x, y}) => name === net && Math.hypot(point[0] - x, point[1] - y) < 0.08);
    return item ? [item.x, item.y] : point;
}

function connectionCounts(drc) {
    return new Map(drc.find(group => group.name === 'Connection Error')?.list.map(group => [group.name, group.count]));
}

function nonConnectionIssues(drc) {
    return drc.filter(group => group.name !== 'Connection Error');
}

const initial = await eda.pcb_Drc.check(true, false, true);
let current = connectionCounts(initial);
if (nonConnectionIssues(initial).length || current.has('GND')) throw Error('当前 PCB 已有间距或地网络问题');
const signalLayers = new Set((await eda.pcb_Layer.getAllLayers())
    .filter(layer => layer.type === 'SIGNAL' && layer.layerStatus !== 0 && [1, 2, 16].includes(layer.id))
    .map(layer => layer.id));

const results = [];
async function applyBlocks(net, blocks) {
    const stitches = blocks.flatMap(block => block.groundStitches ?? []);
    const editableTrackNets = new Set(stitches.length ? [net, 'GND'] : [net]);
    const existing = new Set((await eda.pcb_PrimitivePolyline.getAll()).filter(trace => editableTrackNets.has(trace.getState_Net()))
        .map(trace => trace.getState_PrimitiveId()));
    const currentVias = await eda.pcb_PrimitiveVia.getAll();
    const oldVias = new Set(currentVias.filter(via => via.getState_Net() === net)
        .map(via => via.getState_PrimitiveId()));
    const repour = blocks.some(block => block.vias?.length || block.routes.some(route => route[3] !== undefined && route[3] !== 1));
    const promised = blocks.reduce((count, block) => count + block.join, 0);
    const residue = (current.get(net) ?? 0) - promised;
    const goal = residue <= 1 ? 0 : residue;
    const ratlines = () => eda.pcb_Document.getRatlines({net, page: 1, pageSize: 1});
    const initialRatlines = plan.ratlineVerification ? (await ratlines()).total : undefined;
    try {
        const groundViaAt = ([x, y]) => currentVias.some(via => via.getState_Net() === 'GND' &&
            Math.hypot(via.getState_X() - x, via.getState_Y() - y) < 0.1);
        for (const nodes of stitches) {
            if (nodes.length < 2 || !groundViaAt(nodes[0]) || !groundViaAt(nodes.at(-1))) {
                throw Error('地回流短跨接两端须是现有地过孔');
            }
            const [first, ...rest] = nodes;
            const geometry = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
            const trace = await eda.pcb_PrimitivePolyline.create('GND', 1, geometry, 8, false);
            if (trace?.getState_Net() !== 'GND') throw Error('地回流短跨接未生成');
        }
        for (const block of blocks) {
            for (const [x, y, drill, diameter] of block.vias || []) {
                if (drill !== 12 || diameter !== 24) throw Error('换层过孔孔径不符');
                const via = await eda.pcb_PrimitiveVia.create(net, x, y, drill, diameter);
                if (via?.getState_Net() !== net) throw Error('换层过孔未写入');
            }
            for (const [traceNet, width, nodes, layer = 1] of block.routes) {
                if (traceNet !== net || ![8, 12, 16].includes(width) || !signalLayers.has(layer)) {
                    throw Error('指定的网络、铜层或线宽不符');
                }
                const [first, ...rest] = nodes.map((node, i) => i === 0 || i === nodes.length - 1 ? snap(net, node) : node);
                const geometry = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
                const trace = await eda.pcb_PrimitivePolyline.create(net, layer, geometry, width, false);
                if (trace?.getState_Net() !== net) throw Error('铜线未生成');
            }
        }
        if (repour) await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
        if (plan.ratlineVerification) await eda.pcb_Document.startCalculatingRatline();
        const drc = await eda.pcb_Drc.check(true, false, true);
        const issues = nonConnectionIssues(drc);
        if (issues.length) throw Error(JSON.stringify(issues.flatMap(group => group.list.flatMap(item =>
            item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
        const after = connectionCounts(drc);
        const remaining = after.get(net) ?? 0;
        const minimum = plan.minimumVerifiedJoins?.[net];
        const remainingRatlines = plan.ratlineVerification ? (await ratlines()).total : undefined;
        const verifiedJoins = plan.ratlineVerification ? initialRatlines - remainingRatlines
            : (current.get(net) ?? 0) - remaining;
        const enough = (plan.ratlineVerification ? verifiedJoins === promised : remaining === goal) ||
            (Number.isInteger(minimum) && minimum > 0 && verifiedJoins >= minimum);
        const unrelated = new Set([...current.keys(), ...after.keys()]);
        unrelated.delete(net);
        const changed = [...unrelated].filter(name => after.get(name) !== current.get(name));
        if (!enough || changed.length) {
            const details = [];
            for (const name of changed) {
                const rats = await eda.pcb_Document.getRatlines({net: name, page: 1, pageSize: 5});
                details.push([name, current.get(name) ?? 0, after.get(name) ?? 0,
                    rats.items.map(({start, end}) => [start, end])]);
            }
            throw Error(`剩余连接 ${remaining}，预期 ${goal}，飞线 ${remainingRatlines ?? '未读取'}，其他网络 ${JSON.stringify(details)}`);
        }
        current = after;
        results.push({net, blocks: blocks.length, remaining, remainingRatlines,
            unresolvedBranches: remainingRatlines ?? Math.max(0, remaining - goal), terminals: drc.find(group => group.name === 'Connection Error')
                ?.list.find(item => item.name === net)?.list.map(issue => issue.obj1?.suffix) || []});
        return true;
    } catch (error) {
        const added = (await eda.pcb_PrimitivePolyline.getAll()).filter(trace => editableTrackNets.has(trace.getState_Net()) &&
            !existing.has(trace.getState_PrimitiveId()));
        if (added.length && !await eda.pcb_PrimitivePolyline.delete(added)) throw Error(`走线回退失败 ${error}`);
        const addedVias = (await eda.pcb_PrimitiveVia.getAll()).filter(via => via.getState_Net() === net &&
            !oldVias.has(via.getState_PrimitiveId()));
        if (addedVias.length && !await eda.pcb_PrimitiveVia.delete(addedVias)) throw Error(`过孔回退失败 ${error}`);
        if (repour) await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
        if (plan.ratlineVerification) await eda.pcb_Document.startCalculatingRatline();
        results.push({net, blocks: blocks.length, error: String(error)});
        return false;
    }
}

for (const net of new Set(plan.blocks.map(block => block.net))) {
    const blocks = plan.blocks.filter(block => block.net === net);
    if (!blocks.length || await applyBlocks(net, blocks)) continue;
    const batchSize = plan.retryIndividually ? 1 : plan.retryBatchSize;
    if (Number.isInteger(batchSize) && batchSize > 0 && blocks.length > batchSize) {
        for (let i = 0; i < blocks.length; i += batchSize) await applyBlocks(net, blocks.slice(i, i + batchSize));
    }
}
const final = await eda.pcb_Drc.check(true, false, true);
const verified = connectionCounts(final);
if (nonConnectionIssues(final).length || verified.has('GND') || verified.size !== current.size ||
    [...current].some(([net, count]) => verified.get(net) !== count)) throw Error('头部布线最终复查失败');
if (!await eda.pcb_Document.save()) throw Error('头部布线保存失败');
return {results, rails: rails.map(net => [net, verified.get(net) ?? 0]),
    unrouted: final.find(group => group.name === 'Connection Error')?.count ?? 0};
