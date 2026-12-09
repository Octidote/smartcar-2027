// Apply incremental motor-board copper and keep only native DRC-checked changes.
const plan = typeof motorPowerPlan === 'undefined' ? __CLI__.args : motorPowerPlan;
const pcb = 'e9be92e510ca103f';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcb);
if (board?.schematic?.uuid !== '0f8686094d4426c7') throw Error('双路电机功率板与原理图关联不符');
const tab = await eda.dmt_EditorControl.openDocument(pcb);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb) throw Error('双路电机功率板未打开');

const layers = (await eda.pcb_Layer.getAllLayers()).filter(item => item.type === 'SIGNAL' && item.layerStatus !== 0)
    .map(item => item.id).sort((a, b) => a - b);
if (JSON.stringify(layers) !== '[1,2,15,16]') throw Error('功率板尚未启用四个铜层');
const refs = new Set(plan.anchors.map(([name]) => name.split('.')[0]));
const pins = new Map();
for (const part of await eda.pcb_PrimitiveComponent.getAll()) {
    const ref = part.getState_Designator();
    if (!refs.has(ref)) continue;
    for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId())) {
        pins.set(`${ref}.${pad.padNumber}`, pad);
    }
}
for (const [ref, net, x, y] of plan.anchors) {
    const pad = pins.get(ref);
    if (pad?.net !== net || Math.hypot(pad.x - x, pad.y - y) > .08) throw Error('功率焊盘与计划不符 ' + ref);
}

async function drc() {
    const report = await eda.pcb_Drc.check(true, false, true);
    return {
        open: report.find(group => group.name === 'Connection Error')?.list.map(net => [net.name, net.count]) ?? [],
        other: report.filter(group => group.name !== 'Connection Error').flatMap(group => group.list.flatMap(kind =>
            kind.list.map(issue => [group.name, kind.name, issue.obj1, issue.obj2, issue.explanation?.param]))),
    };
}

const before = await drc();
const previous = new Map(before.open);
const replacement = plan.replace;
if (before.other.length || (!replacement && plan.nets.some(net => !previous.has(net)))) {
    throw Error('布线前的功率板状态已变化');
}
const oldTracks = [], oldVias = [];
if (replacement) {
    const expected = new Map([['ISENSE_L', 4], ['DRV_PWR_GOOD', 6], ['FAULT_N', 3], ['IN2_L', 2], ['IN2_R', 2]]);
    if (previous.size !== expected.size || before.open.some(([net, count]) => expected.get(net) !== count)) {
        throw Error('替换前的功率板网络状态已变化');
    }
    for (const track of await eda.pcb_PrimitivePolyline.getAll()) {
        const net = track.getState_Net(), layer = track.getState_Layer(), width = track.getState_LineWidth();
        if (replacement.controlNets.includes(net) || (replacement.motorNets.includes(net) && layer === 2 && width === 59)) {
            oldTracks.push([track.getState_PrimitiveId(), net, layer, width, track.getState_Polygon().getSource()]);
        }
    }
    for (const via of await eda.pcb_PrimitiveVia.getAll()) {
        const net = via.getState_Net();
        if (replacement.controlNets.includes(net)) oldVias.push([via.getState_PrimitiveId(), net,
            via.getState_X(), via.getState_Y(), via.getState_HoleDiameter(), via.getState_Diameter()]);
    }
    if (oldTracks.length !== replacement.tracks || oldVias.length !== replacement.vias) {
        throw Error('要替换的走线或过孔与规划基线不符');
    }
}
const tracks = [], vias = [], geometry = new Map();
let removedTracks = false, removedVias = false;
let previousRule;
async function refresh() {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
}
function detail(obj) {
    for (const id of Object.values(obj ?? {})) if (geometry.has(id)) return [obj.suffix, geometry.get(id)];
    const shortId = obj?.suffix?.match(/e\d+$/)?.[0];
    if (shortId && geometry.has(shortId)) return [obj.suffix, geometry.get(shortId)];
    return obj;
}

try {
    if (replacement && plan.vias.some(([, , , drill]) => drill < 11.8)) {
        const configuration = (await eda.pcb_Drc.getCurrentRuleConfiguration())?.config;
        const current = configuration?.Physics?.['Via Size']?.viaSize?.form;
        if (!current || Math.abs(current.viaInnerdiameterMin - .30) > .001 ||
            Math.abs(current.viaOuterdiameterMin - .50) > .001 ||
            plan.vias.some(([, , , drill, diameter]) => drill * .0254 < .20 || diameter * .0254 < .45)) {
            throw Error('PCB3 的过孔尺寸或嘉立创工艺基线不符');
        }
        const updated = JSON.parse(JSON.stringify(configuration));
        const limits = updated.Physics['Via Size'].viaSize.form;
        // JLCPCB's standard four-layer capability allows 0.20 mm through drills with 0.45 mm lands.
        // Preserve the default hole size and all copper-spacing rules.
        limits.viaInnerdiameterMin = .20;
        limits.viaOuterdiameterMin = .45;
        previousRule = configuration;
        if (!await eda.pcb_Drc.overwriteCurrentRuleConfiguration(updated)) throw Error('PCB3 过孔尺寸规则写入失败');
        const read = (await eda.pcb_Drc.getCurrentRuleConfiguration())?.config?.Physics?.['Via Size']?.viaSize?.form;
        if (!read || Math.abs(read.viaInnerdiameterMin - .20) > .001 || Math.abs(read.viaOuterdiameterMin - .45) > .001 ||
            Math.abs(read.viaInnerdiameterDefault - current.viaInnerdiameterDefault) > .001) {
            throw Error('PCB3 过孔尺寸规则回读不符');
        }
    }
    if (oldTracks.length) {
        removedTracks = await eda.pcb_PrimitivePolyline.delete(oldTracks.map(([id]) => id));
        if (!removedTracks) throw Error('旧走线未能移除');
    }
    if (oldVias.length) {
        removedVias = await eda.pcb_PrimitiveVia.delete(oldVias.map(([id]) => id));
        if (!removedVias) throw Error('旧过孔未能移除');
    }
    for (const [net, x, y, drill, diameter] of plan.vias) {
        const via = await eda.pcb_PrimitiveVia.create(net, x, y, drill, diameter);
        const id = via?.getState_PrimitiveId();
        if (!id) throw Error('过孔写入失败 ' + net);
        vias.push(id);
        geometry.set(id, [net, x, y, drill, diameter]);
    }
    for (const [net, layer, width, points] of plan.tracks) {
        const polygon = eda.pcb_MathPolygon.createPolygon([...points[0], 'L', ...points.slice(1).flat()]);
        const track = await eda.pcb_PrimitivePolyline.create(net, layer, polygon, width, false);
        const id = track?.getState_PrimitiveId();
        if (!id) throw Error('走线写入失败 ' + net);
        tracks.push(id);
        geometry.set(id, [net, layer, width, points]);
    }
    await refresh();
    const after = await drc();
    if (after.other.length || after.open.some(([net, count]) => replacement ||
        plan.nets.includes(net) || previous.get(net) !== count)) {
        throw Error(JSON.stringify({open: after.open, other: after.other.map(([group, kind, a, b, params]) =>
            [group, kind, detail(a), detail(b), params])}));
    }
    if (!await eda.pcb_Document.save()) throw Error('走线保存失败');
    return {tracks: tracks.length, vias: vias.length, before: before.open, after: after.open};
} catch (error) {
    if (tracks.length && !await eda.pcb_PrimitivePolyline.delete(tracks)) throw Error(`走线回退失败 ${error}`);
    if (vias.length && !await eda.pcb_PrimitiveVia.delete(vias)) throw Error(`过孔回退失败 ${error}`);
    if (removedVias) {
        for (const [, net, x, y, drill, diameter] of oldVias) {
            if (!await eda.pcb_PrimitiveVia.create(net, x, y, drill, diameter)) throw Error(`旧过孔未能回载 ${error}`);
        }
    }
    if (removedTracks) {
        for (const [, net, layer, width, source] of oldTracks) {
            const polygon = eda.pcb_MathPolygon.createPolygon(source);
            if (!await eda.pcb_PrimitivePolyline.create(net, layer, polygon, width, false)) throw Error(`旧走线未能回载 ${error}`);
        }
    }
    if (previousRule && !await eda.pcb_Drc.overwriteCurrentRuleConfiguration(previousRule)) {
        throw Error(`原过孔尺寸规则未能回载 ${error}`);
    }
    await refresh();
    if (removedTracks || removedVias) {
        const restored = await drc();
        if (restored.other.length || restored.open.length !== previous.size ||
            restored.open.some(([net, count]) => previous.get(net) !== count)) throw Error(`原布局回载后网络异常 ${error}`);
    }
    throw error;
}
