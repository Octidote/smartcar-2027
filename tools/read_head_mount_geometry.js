// Invoke through EasyEDA Pro to capture the head PCB drilling pattern and optical directions.
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('头部 PCB 身份不符');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('头部 PCB 未就绪');

const mm = mil => Math.round(mil * 254) / 10000;
const outline = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => item.getState_Layer() === 11);
const source = outline[0]?.getState_Polygon().getSource();
if (outline.length !== 1) throw Error('头部板框不唯一');
const [ox, oy] = source[0] === 'CIRCLE' ? source.slice(1, 3) : [4000, 4000];
let diameter, contour;
if (source[0] === 'CIRCLE') {
    diameter = mm(2 * source[3]);
} else {
    const path = source.filter(value => value !== 'L');
    if (path.length % 2 || path.some(value => !Number.isFinite(value)) ||
        path[0] !== path.at(-2) || path[1] !== path.at(-1)) throw Error('头部板框不是闭合直线轮廓');
    contour = [];
    for (let i = 0; i < path.length - 2; i += 2) contour.push([mm(path[i] - ox), mm(path[i + 1] - oy)]);
    diameter = Math.round(2000 * Math.max(...contour.map(point => Math.hypot(...point)))) / 1000;
}
const mounts = (await eda.pcb_PrimitivePad.getAll()).filter(pad => /^MH[1-4]$/.test(pad.getState_PadNumber()))
    .map(pad => [pad.getState_PadNumber(), mm(pad.getState_X() - ox), mm(pad.getState_Y() - oy),
        mm(pad.getState_Hole()?.[1]), pad.getState_Metallization()]);
const optics = [], windows = [];
for (const part of await eda.pcb_PrimitiveComponent.getAll()) {
    const ref = part.getState_Designator();
    if (!/^D[1-8]$/.test(ref)) continue;
    const angle = (part.getState_Rotation() + 90 + 360) % 360;
    const phi = angle * Math.PI / 180;
    const pins = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId()))
        .filter(pin => ['1', '2'].includes(String(pin.padNumber)));
    if (pins.length !== 2) throw Error('未匹配光电管两只电极焊盘 ' + ref);
    const [a, b] = pins;
    // Package drawing locates the front face 1 mm from the two electrical lands' midpoint.
    const x = (a.x + b.x) / 2 - ox, y = (a.y + b.y) / 2 - oy;
    windows.push([ref, mm(x + Math.cos(phi) / .0254), mm(y + Math.sin(phi) / .0254), angle, .5]);
    optics.push([ref, mm(part.getState_X() - ox), mm(part.getState_Y() - oy), angle]);
}
if (mounts.length !== 4 || mounts.some(item => !Number.isFinite(item[3]) || item[4]) || optics.length !== 8) {
    throw Error('须复核头部安装孔或感光管');
}
if ((await eda.pcb_Drc.check(true, false, true)).length) throw Error('头部 PCB 有 DRC 报错');
return {pcbId, diameter, outline: contour, mounts, optics, windows};
