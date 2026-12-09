// Use 1.5 mm more of the tray on each side for interlock fan-out while
// preserving the inner edge and chamfers of the two mast reliefs.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内 PCB 与原理图关联错误');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
const outline = (await eda.pcb_PrimitivePolyline.getAll()).find(item => item.getState_Layer() === 11);
const plane = (await eda.pcb_PrimitivePour.getAll('GND', 15))[0];
const shape = outline?.getState_Polygon().getSource();
const ground = plane?.getState_ComplexPolygon().getSource();
if (!shape || !ground || shape.filter(item => typeof item === 'number').length !== 34) throw Error('原板框或地铜不匹配');
const coord = mm => 4000 + Math.round(mm / .0254 * 100) / 100;
function extend(source, oldY, newY) {
    let position = 0, modified = 0;
    const points = source.map(item => {
        if (typeof item !== 'number' || position++ % 2 === 0) return item;
        for (const side of [-1, 1]) {
            if (Math.abs(item - coord(oldY * side)) > .1) continue;
            modified++;
            return coord(newY * side);
        }
        return item;
    });
    if (modified !== 9) throw Error(`需要调整的板框顶点数不符 ${modified}`);
    return points;
}
const widerOutline = extend(shape, 18, 19.5);
const widerGround = extend(ground, 17.55, 19.05);
const check = async () => {
    const result = await eda.pcb_Drc.check(true, false, true);
    if (result.some(g => g.name !== 'Connection Error')) throw Error('PCB 存在间距或板框错误');
    return JSON.stringify(result.map(g => [g.name, g.count, g.list.map(i => [i.name, i.count]).sort()]));
};
const before = await check();
let removedOutline = false, removedPlane = false, newOutline, newPlane;
const addOutline = async source => await eda.pcb_PrimitivePolyline.create('', 11,
    eda.pcb_MathPolygon.createPolygon(source), 5, true);
const addPlane = async source => await eda.pcb_PrimitivePour.create('GND', 15,
    eda.pcb_MathPolygon.createPolygon(source), 'solid', false, 'GND_INNER', 1, 8, false);
const rebuild = async () => {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
};
try {
    removedOutline = await eda.pcb_PrimitivePolyline.delete([outline]);
    removedPlane = await eda.pcb_PrimitivePour.delete(plane.getState_PrimitiveId());
    if (!removedOutline || !removedPlane) throw Error('原板框或铺铜移除失败');
    newOutline = await addOutline(widerOutline);
    newPlane = await addPlane(widerGround);
    if (!newOutline || !newPlane) throw Error('新板框或铺铜未写入');
    await rebuild();
    if (await check() !== before) throw Error('板框调整改变了原有网络');
    if (!await eda.pcb_Document.save()) throw Error('宽板框未保存');
    return {outlineMm: [62, 39], trayMm: [70, 42], unchangedMastClearance: true};
} catch (error) {
    if (newPlane) await eda.pcb_PrimitivePour.delete(newPlane.getState_PrimitiveId());
    if (newOutline) await eda.pcb_PrimitivePolyline.delete([newOutline]);
    if (removedOutline && !await addOutline(shape)) throw Error(`原板框回退失败 ${error}`);
    if (removedPlane && !await addPlane(ground)) throw Error(`原地铜回退失败 ${error}`);
    await rebuild();
    throw error;
}
