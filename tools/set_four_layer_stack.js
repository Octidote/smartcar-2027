// Inspect nominal JLC04161H-7628 geometry and persist changes on editors that
// support saving source edits. On 4.1, use the native layer manager preset.
const targets = [{
    pcb: 'df6d071872b34b46', schematic: 'fa1a79aa3d493b6b',
}, {
    pcb: '2c80224f17b3390c', schematic: '381c5c2e8a5fc854',
}];
const boards = await eda.dmt_Board.getAllBoardsInfo();
const closed = async () => (await eda.pcb_Drc.check(true, false, true)).length === 0;
const roundMil = mm => Math.round(mm / .0254 * 100000) / 100000;
const key = (type, id) => JSON.stringify([type, id]);
const refresh = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};

function records(text) {
    return text.split(/\r?\n/).filter(Boolean).map(row => {
        const delimiter = row.indexOf('||');
        if (delimiter < 0) throw Error('原生 PCB 记录格式不符');
        const body = row.slice(delimiter + 2, row.endsWith('|') ? -1 : undefined);
        return {head: JSON.parse(row.slice(0, delimiter)), data: JSON.parse(body),
            row: row.endsWith('|') ? row : row + '|'};
    });
}
async function geometryStamp() {
    const components = await Promise.all((await eda.pcb_PrimitiveComponent.getAll()).map(async item => [
        item.getState_Designator(), item.getState_X(), item.getState_Y(), item.getState_Rotation(),
        (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId()))
            .map(p => [p.padNumber, p.x, p.y, p.net, p.layer, p.rotation, p.pad, p.hole]).sort(),
    ]));
    const lines = (await eda.pcb_PrimitiveLine.getAll()).map(item =>
        [item.getState_Net(), item.getState_Layer(), item.getState_LineWidth(),
            item.getState_StartX(), item.getState_StartY(), item.getState_EndX(), item.getState_EndY()]);
    const shapes = (await eda.pcb_PrimitivePolyline.getAll()).map(item =>
        [item.getState_Net(), item.getState_Layer(), item.getState_LineWidth(), item.getState_Polygon().getSource()]);
    const vias = (await eda.pcb_PrimitiveVia.getAll()).map(item =>
        [item.getState_Net(), item.getState_X(), item.getState_Y(), item.getState_Diameter(), item.getState_HoleDiameter()]);
    const pours = (await eda.pcb_PrimitivePour.getAll()).map(item =>
        [item.getState_Net(), item.getState_Layer(), item.getState_ComplexPolygon().getSource()]);
    return JSON.stringify([components, lines, shapes, vias, pours].map(group => group
        .map(item => JSON.stringify(item, (_, v) => typeof v === 'number' ? +v.toFixed(3) : v)).sort()));
}
function stackSource(original) {
    const existingLayers = new Map(original.filter(i => i.head.type === 'LAYER').map(i => [i.data.layerId, i.data]));
    const template = existingLayers.get(361);
    if (![1, 2, 15, 16, 361].every(id => existingLayers.has(id)) ||
        [361, 362, 363].some(id => existingLayers.has(id) && existingLayers.get(id).layerType !== 'SUBSTRATE')) {
        throw Error('铜层或介质层编号不符');
    }
    const replacements = new Map([
        [1, [.035, null, null, null, 1000]],
        [361, [.2104, 'FR4', 4.4, .02, 1001]],
        [15, [.0152, null, null, null, 1002]],
        [362, [1.065, 'FR4', 4.6, .02, 1003]],
        [16, [.0152, null, null, null, 1004]],
        [363, [.2104, 'FR4', 4.4, .02, 1005]],
        [2, [.035, null, null, null, 9000]],
    ]);
    let ticket = original.reduce((max, i) => Math.max(max, i.head.ticket ?? 0), 0);
    const oldPhysical = id => original.find(i => i.head.id === key('LAYER_PHYS', id));
    const rows = original.filter(i => ![...replacements.keys()].some(id => i.head.id === key('LAYER_PHYS', id)))
        .map(i => i.row);
    const append = (type, id, data) => {
        const head = {type, ticket: ++ticket, id: key(type, id)};
        rows.push(JSON.stringify(head) + '||' + JSON.stringify(data) + '|');
    };
    for (const id of [362, 363]) {
        if (!existingLayers.has(id)) append('LAYER', id, {...template, layerId: id, layerName: `Dielectric${id - 360}`});
    }
    for (const [id, [thickness, material, permittivity, lossTangent, zIndex]] of replacements) {
        append('LAYER_PHYS', id, {material, thickness: roundMil(thickness), permittivity, lossTangent,
            isKeepIsland: oldPhysical(id)?.data.isKeepIsland ?? true, zIndex});
    }
    return rows.join('\n') + '\n';
}

const result = [];
for (const {pcb, schematic} of targets) {
    if (boards.find(b => b.pcb?.uuid === pcb)?.schematic?.uuid !== schematic) throw Error('原理图与 PCB 关联不符');
    let tab = await eda.dmt_EditorControl.openDocument(pcb);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
        (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb || !await closed()) throw Error('现有 PCB 校验失败');
    const oldStack = await eda.pcb_Layer.getStackup();
    const oldOrder = oldStack.layers.filter(l => l.kind === 'copper').map(l => l.layerId);
    if (JSON.stringify(oldOrder) === '[1,15,16,2]' && [1.5862, 1.6062].some(thickness =>
        Math.abs(.0254 * oldStack.totalThickness - thickness) < .005)) {
        result.push({pcb, order: oldOrder, thicknessMm: +(.0254 * oldStack.totalThickness).toFixed(4)});
        continue;
    }
    if (!['[1,2]', '[1,15,16,2]'].includes(JSON.stringify(oldOrder))) throw Error('原始物理叠层不符');
    const original = await eda.sys_FileManager.getDocumentSource();
    const parsed = records(original);
    const geometry = await geometryStamp();
    let applied = false;
    try {
        applied = await eda.sys_FileManager.setDocumentSource(stackSource(parsed));
        if (!applied || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('新物理叠层未载入');
        const stack = await eda.pcb_Layer.getStackup();
        const order = stack.layers.filter(l => l.kind === 'copper').map(l => l.layerId);
        const dielectric = stack.layers.filter(l => l.kind === 'dielectric');
        if (JSON.stringify(order) !== '[1,15,16,2]' || dielectric.length !== 3 ||
            Math.abs(.0254 * stack.totalThickness - 1.6062) > .005) throw Error('物理叠层回读不符');
        await refresh();
        const updatedGeometry = await geometryStamp();
        if (updatedGeometry !== geometry) {
            const saved = JSON.parse(geometry);
            const changes = JSON.parse(updatedGeometry).flatMap((group, i) => {
                const before = new Set(saved[i]), after = new Set(group);
                const removed = saved[i].filter(item => !after.has(item));
                const added = group.filter(item => !before.has(item));
                return removed.length || added.length
                    ? [[i, removed.length, added.length, removed[0]?.slice(0, 130), added[0]?.slice(0, 130)]] : [];
            });
            throw Error('几何回读差异 '+JSON.stringify(changes));
        }
        if (!await closed()) throw Error('叠层修改后 PCB DRC 未清零');
        if (!await eda.pcb_Document.save()) throw Error('物理叠层保存失败');
        if (!await eda.dmt_EditorControl.closeDocument(tab)) throw Error('关闭 PCB 以核对保存结果失败');
        tab = await eda.dmt_EditorControl.openDocument(pcb);
        if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
            (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb) throw Error('重开 PCB 以核对保存结果失败');
        const persisted = await eda.pcb_Layer.getStackup();
        if (JSON.stringify(persisted) === JSON.stringify(oldStack)) {
            applied = false;
            throw Error('客户端未保存源码叠层改动。请在图层管理器的物理堆叠中选 JLC04161H-7628 预设');
        }
        if (JSON.stringify(persisted) !== JSON.stringify(stack) || await geometryStamp() !== geometry ||
            !await closed()) throw Error('物理叠层重开回读不符');
        result.push({pcb, order, thicknessMm: +(persisted.totalThickness * .0254).toFixed(4)});
    } catch (error) {
        if (applied) {
            if (!tab || (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb ||
                !await eda.sys_FileManager.setDocumentSource(original) ||
                !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error(`原物理叠层无法回载 ${error}`);
            await refresh();
            if (await geometryStamp() !== geometry || !await closed() ||
                !await eda.pcb_Document.save()) throw Error(`回载后原 PCB 校验失败 ${error}`);
        }
        throw error;
    }
}
return result;
