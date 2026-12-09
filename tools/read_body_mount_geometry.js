// Invoke through EasyEDA Pro to refresh the mechanical interface data of PCB1.
const pcbId = 'df6d071872b34b46';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== 'fa1a79aa3d493b6b') throw Error('壳内主板身份不符');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');

const mm = mil => Math.round(mil * 254) / 10000;
const offset = mil => mm(mil - 4000);
const outlines = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => item.getState_Layer() === 11);
if (outlines.length !== 1) throw Error('主板轮廓已改动');
const source = outlines[0].getState_Polygon().getSource();
const outline = source.filter(item => typeof item === 'number').map(offset);
if (source.some(item => typeof item !== 'number' && item !== 'L') ||
    outline.length < 8 || outline.length % 2) throw Error('主板轮廓不是折线');
const positions = {};
const pads = [];
const componentPadIds = new Set();
for (const part of await eda.pcb_PrimitiveComponent.getAll()) {
    const ref = part.getState_Designator();
    positions[ref] = [offset(part.getState_X()), offset(part.getState_Y()),
        part.getState_Rotation(), part.getState_SupplierId()];
    for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId())) {
        componentPadIds.add(pad.primitiveId);
        let bounds = [offset(pad.x), offset(pad.y), mm(pad.pad[1]), mm(pad.pad[2]), pad.rotation];
        if (pad.pad[0] === 'POLYGON') {
            const points = pad.pad[1].filter(item => typeof item === 'number');
            const xs = points.filter((_, index) => index % 2 === 0);
            const ys = points.filter((_, index) => index % 2 === 1);
            const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
            bounds = [offset((x0 + x1) / 2), offset((y0 + y1) / 2), mm(x1 - x0), mm(y1 - y0), 0];
        }
        if (!bounds.every(Number.isFinite)) throw Error('机械焊盘尺寸无效 ' + ref + '-' + pad.padNumber);
        pads.push([ref, pad.padNumber, ...bounds, Boolean(pad.hole)]);
    }
}
const standalone = (await eda.pcb_PrimitivePad.getAll())
    .filter(pad => !componentPadIds.has(pad.getState_PrimitiveId()));
for (const pad of standalone) {
    const ref = pad.getState_PadNumber();
    const shape = pad.getState_Pad();
    if (!/^TP20[1-4]$/.test(ref) || pad.getState_PadType() !== 1 || pad.getState_Layer() !== 1 ||
        pad.getState_Hole() || shape[0] !== 'ELLIPSE') throw Error('出现未知独立焊盘或安装孔，需复核托架');
    pads.push([ref, '1', offset(pad.getState_X()), offset(pad.getState_Y()), mm(shape[1]), mm(shape[2]),
        pad.getState_Rotation(), false]);
}
const vias = (await eda.pcb_PrimitiveVia.getAll()).map(via => [
    offset(via.getState_X()), offset(via.getState_Y()), mm(via.getState_Diameter()),
]);
const drc = await eda.pcb_Drc.check(true, false, true);
if (drc.length) throw Error('采集时存在 DRC 报错');
return {pcbId, outline, positions, pads, vias};
