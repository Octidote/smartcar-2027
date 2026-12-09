// Add a bottom heat spreader after the DRV8874 footprint no longer has drills under its stencil aperture.
const id = 'e9be92e510ca103f';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === id);
if (board?.schematic?.uuid !== '0f8686094d4426c7') throw Error('功率板关联不符');
const tab = await eda.dmt_EditorControl.openDocument(id);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== id) throw Error('功率板未打开');

const targets = (await eda.pcb_PrimitiveComponent.getAll()).filter(p => ['U405','U406'].includes(p.getState_Designator()));
const baseline = await eda.pcb_Drc.check(true, false, true);
const layers = (await eda.pcb_Layer.getStackup()).layers.filter(l => l.kind === 'copper');
if (targets.length !== 2 || baseline.length || layers.length !== 4 ||
    Math.abs(layers.find(l=>l.layerId===15).thickness * .0254 - .0152) > .001 ||
    (await eda.pcb_PrimitivePour.getAll()).some(pour=>pour.getState_Layer()===2)) throw Error('散热修改前的四层板基线不符');

const all = await eda.pcb_PrimitiveVia.getAll();
const edits = [];
for (const part of targets) {
    const pin = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId())).find(p=>p.padNumber==='17');
    if (pin?.net !== 'PGND' || pin.pad[0] !== 'RECT' || Math.abs(pin.pad[1] - 139.8) > .05 ||
        Math.abs(pin.pad[2] - 96.9) > .05 || pin.solderMaskAndPasteMaskExpansion?.topPasteMask !== 0) {
        throw Error('散热焊盘尺寸或默认钢网不符 ' + part.getState_Designator());
    }
    const padDrill = all.some(v => Math.abs(v.getState_X() - pin.x) < 70 && Math.abs(v.getState_Y() - pin.y) < 49);
    const external = all.filter(v => v.getState_Net() === 'PGND' && Math.abs(Math.abs(v.getState_X() - pin.x) - 88) < .15 &&
        Math.abs(v.getState_Y() - pin.y) <= 31.15 && v.getState_HoleDiameter() === 12);
    if (padDrill || external.length !== 6) throw Error('散热焊盘内仍有孔或外部过孔数量不符 ' + part.getState_Designator());
    edits.push({part, pin, external});
}

for (const {part, pin} of edits) {
    const dx = 4.45 / .0254, dy = 2.25 / .0254;
    const a = [pin.x - dx, pin.y - dy], b = [pin.x + dx, pin.y + dy];
    const boundary = eda.pcb_MathPolygon.createPolygon([...a,'L',b[0],a[1],...b,a[0],b[1],...a]);
    const name = 'PGND_THERMAL_' + part.getState_Designator();
    const pour = await eda.pcb_PrimitivePour.create('PGND', 2, boundary, 'solid', false, name, 1, 8, false);
    if (!pour) throw Error('底层散热铜未建立 ' + name);
}
await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
await eda.pcb_Document.startCalculatingRatline();
const after = await eda.pcb_Drc.check(true, false, true);
const vias = await eda.pcb_PrimitiveVia.getAll();
const regions = (await eda.pcb_PrimitivePoured.getAll()).filter(r=>r.getState_Layer()===2);
if (after.length || vias.length !== all.length || regions.length < 2) {
    throw Error(JSON.stringify({drc:after.map(g=>[g.name,g.count]), vias:vias.length, regions:regions.length}));
}
if (!await eda.pcb_Document.save()) throw Error('功率板散热修改保存失败');
return {retainedOutside:edits.flatMap(item=>item.external).length, bottomCopper:regions.length, vias:vias.length};
