// Run with the EasyEDA Pro CLI in the existing smartcar project.
const projectId = __CLI__.args?.projectId ?? '7239b9e3841acf1679d4c0f621eb0a6bfb1a772c5f56a66e25583fcb1d733b4d';
const pcbId = 'df6d071872b34b46';
const testPoints = [
    {id: 'TP201', silk: 'VIN', net: 'VBAT_PROT', at: [-29.4, 6.25], label: [-29.4, 7.45],
        trace: [[-28.75, 4.04], [-29.4, 4.69], [-29.4, 6.25]]},
    {id: 'TP202', silk: '5V', net: 'P5V', at: [-29.2, -10.75], label: [-29.2, -9.55],
        trace: [[-28.52, -13.25], [-29.2, -12.57], [-29.2, -10.75]]},
    {id: 'TP203', silk: '3V3', net: 'P3V3_IMU', at: [-16.45, 8.3], label: [-17.25, 9.6],
        trace: [[-16.45, 11.03], [-16.45, 8.3]]},
    {id: 'TP204', silk: 'GND', net: 'GND', at: [-29.2, -7.6], label: [-29.2, -6.4],
        trace: [[-29.2, -8.65], [-29.2, -7.6]], via: [-29.2, -8.65]},
];

if ((await eda.dmt_Project.getCurrentProjectInfo())?.uuid !== projectId) throw Error('工程标识不符');
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('PCB1 标识不符');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('PCB1 未就绪');

const mil = mm => 4000 + Math.round(mm / 0.0254 * 100) / 100;
const nativeToleranceMil = 1;
const matches = async () => (await eda.pcb_PrimitivePad.getAll(1)).filter(pad =>
    testPoints.some(point => pad.getState_PadNumber() === point.id));

async function verify() {
    const pads = await matches();
    const labels = await eda.pcb_PrimitiveString.getAll(3);
    if (pads.length !== testPoints.length) throw Error(`测点数 ${pads.length} 不符`);
    for (const point of testPoints) {
        const pad = pads.find(item => item.getState_PadNumber() === point.id);
        if (pad?.getState_Net() !== point.net || pad.getState_Hole() || pad.getState_PadType() !== 1 ||
            Math.abs(pad.getState_X() - mil(point.at[0])) > nativeToleranceMil ||
            Math.abs(pad.getState_Y() - mil(point.at[1])) > nativeToleranceMil) {
            throw Error(`测点回读不符 ${point.id}`);
        }
        if (!labels.some(label => label.getState_Text() === point.silk &&
                Math.abs(label.getState_X() - mil(point.label[0])) <= nativeToleranceMil &&
                Math.abs(label.getState_Y() - mil(point.label[1])) <= nativeToleranceMil)) {
            throw Error(`测点丝印回读不符 ${point.id}`);
        }
    }
    const copper = await eda.pcb_Drc.check(true, false, true);
    const errors = copper.flatMap(category => category.list.flatMap(group => group.list.map(item =>
        [item.errorObjType, item.obj1?.suffix, item.obj2?.suffix, item.param?.minDistance])));
    if (errors.length) throw Error(JSON.stringify(errors));
    return pads.map(pad => ({ref: pad.getState_PadNumber(), net: pad.getState_Net(),
        mask: pad.getState_SolderMaskAndPasteMaskExpansion(), shape: pad.getState_Pad()}));
}

if (__CLI__.args?.verify) return {pads: await verify(), drc: 0};
if ((await matches()).length) throw Error('原有测点已经存在');
if ((await eda.pcb_Drc.check(true, false, true)).length) throw Error('改动前 PCB1 的 DRC 未清空');
const parts = await eda.pcb_PrimitiveComponent.getAll();
for (const [ref, pin, net] of [['D203', '1', 'VBAT_PROT'], ['C5', '1', 'P5V'], ['R109', '1', 'P3V3_IMU']]) {
    const part = parts.find(item => item.getState_Designator() === ref);
    if (!part || !(await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId()))
        .some(pad => pad.padNumber === pin && pad.net === net)) throw Error(`电源网络标识不符 ${ref}`);
}

const created = [];
async function add(api, createArgs, name) {
    const item = await api.create(...createArgs);
    if (!item) throw Error(`放置失败 ${name}`);
    created.push([api, item.getState_PrimitiveId()]);
}

try {
    for (const point of testPoints) {
        await add(eda.pcb_PrimitivePad, [1, point.id, ...point.at.map(mil), 0, ['ELLIPSE', 60, 60],
            point.net, null, 0, 0, 0, false, 1, undefined, {topSolderMask: 3, topPasteMask: -31}], point.id);
        if (point.via) {
            await add(eda.pcb_PrimitiveVia, [point.net, ...point.via.map(mil), 12, 24], point.id + ' GND via');
        }
        const [first, ...rest] = point.trace.map(pair => pair.map(mil));
        const polygon = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
        await add(eda.pcb_PrimitivePolyline, [point.net, 1, polygon, 12, false], point.id + ' trace');
        await add(eda.pcb_PrimitiveString, [3, ...point.label.map(mil), point.silk, 'default', 34, 5, 5,
            0, false, 0, false, false], point.id + ' silk');
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    const pads = await verify();
    if (!await eda.pcb_Document.save()) throw Error('保存失败');
    return {pads, drc: 0};
} catch (error) {
    for (const [api, id] of created.reverse()) await api.delete(id);
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    throw error;
}
