// Initial placement in EasyEDA Pro. The antenna and copper routing are still open.
const pcbId = '2c80224f17b3390c';
const headId = '381c5c2e8a5fc854';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.schematic?.uuid === headId);
if (board?.pcb?.uuid !== pcbId) throw Error('没有找到关联的头部 PCB');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未打开');

const origin = 4000;
const milPerMm = 1 / 0.0254;
const coord = mm => origin + Math.round(mm * milPerMm * 100) / 100;
const outline = (await eda.pcb_PrimitivePolyline.getAll(undefined, 11))[0]?.getState_Polygon().getSource();
if (outline?.[0] !== 'CIRCLE' || outline[1] !== origin || outline[2] !== origin ||
    Math.abs(outline[3] / milPerMm - 38) > 0.05) throw Error('头部 PCB 板框不符');
const traces = [...await eda.pcb_PrimitiveLine.getAll(), ...await eda.pcb_PrimitivePolyline.getAll()];
if (traces.some(line => line.getState_Net())) {
    throw Error('PCB 已布线，需人工核对后再移动器件');
}

const mounts = [[22, 13], [-22, 13], [22, -13], [-22, -13]];
const placement = new Map();
function place(ref, x, y, angle = 0) {
    if (placement.has(ref)) throw Error(`重复布局 ${ref}`);
    placement.set(ref, [x, y, (angle + 360) % 360]);
}

for (let i = 0; i < 8; ++i) {
    const angle = i * 45;
    const theta = angle * Math.PI / 180;
    const c = i * 5 + 1;
    const r = i * 4 + 1;
    const radial = Math.cos(theta);
    const tangent = Math.sin(theta);
    const ring = (ref, radius, side) => place(ref, radius * radial - side * tangent,
        radius * tangent + side * radial, angle - 90);
    // At zero footprint rotation the lens faces the line between pads 1/2, in +Y.
    ring(`D${i + 1}`, 35.5, 0);
    ring(`R${r}`, 32.5, -3.1);
    ring(`C${c + 1}`, 32.1, -0.3);
    ring(`R${r + 1}`, 29.7, -3.3);
    ring(`C${c}`, 30.4, 0.8);
    ring(`U${i + 1}`, 27.8, -0.1);
    ring(`C${c + 2}`, 27.1, 2.8);
    ring(`C${c + 4}`, 30.8, 3.8);
    ring(`R${r + 2}`, 23.2, 2.6);
    ring(`R${r + 3}`, 24.1, -0.5);
}

for (const spec of [
    ['U9', 2, 1], ['R33', 1, 5.5], ['R34', 3.8, 5.5], ['C41', 6.6, 5.5],
    ['R35', 4.8, 0.6], ['C42', 7.6, 0.6], ['C43', 9.5, 4.2], ['C44', 9.5, 7.2], ['C45', 11.1, 0.5],
    ['J1', 16, 1.5, 90], ['U200', -12.5, 0], ['R201', -0.7, 8.7], ['J201', 4, 10.6],
    ['J202', -3.2, -21.1], ['J203', -0.5, 16.5],
    ['R202', -15.4, -11.4], ['R203', -8.3, 10], ['R204', -2.9, 7.5], ['R205', -21.6, 4.3],
    ['C201', -8.5, -13.6, 90], ['C202', -4.7, 3.5], ['C203', -15.9, 8.6, 270],
    ['C204', -20.5, 1.3], ['C205', -11.8, 8.5], ['C206', -10.4, -7.9, 270],
    ['C207', -12, -11.5], ['C208', -18.2, -9.1], ['C209', -14.2, 12.2],
    ['C4', -6.9, -7.8, 270], ['C9', -9.5, -11.2, 270], ['C14', -3.9, -4.6],
    ['C19', -0.3, -4.1], ['C24', -4, -10.4, 270], ['C29', -3.9, -1.4],
    ['C34', -3.6, 1.4], ['C39', -13.1, -8.7, 270],
    ['U301', 12, -17.0], ['L301', 7, -16.5, 270], ['J301', 15.9, -25.1],
    ['Q301', 13.6, -22.7, 90], ['C301', 10.45, -20.0, 270], ['C302', 14.25, -15.9, 90],
    ['C303', 8.4, -12.6], ['C304', 12.6, -12.6, 90], ['R301', 16.6, -12.2],
    ['R302', -12.3, -14.5], ['R303', -17.2, -14.0], ['C305', -16.1, -7.9, 270],
]) place(...spec);

const devices = new Map((await eda.pcb_PrimitiveComponent.getAll())
    .map(item => [item.getState_Designator(), item]));
if (devices.size !== placement.size || [...devices.keys()].some(ref => !placement.has(ref))) {
    throw Error(`封装与布局不符，预期 ${placement.size}，实际 ${devices.size}`);
}
function padFits(x, y) {
    return Math.hypot(x, y) <= 37.6 && mounts.every(([hx, hy]) => Math.hypot(x - hx, y - hy) >= 2.9);
}

for (const [ref, [x, y, rotation]] of placement) {
    if (Math.hypot(x, y) > 36 || mounts.some(([hx, hy]) => Math.hypot(x - hx, y - hy) < 3.2)) {
        throw Error(`器件中心太靠近板边或安装柱 ${ref}`);
    }
    const item = devices.get(ref);
    const change = (rotation - item.getState_Rotation()) * Math.PI / 180;
    const cos = Math.cos(change);
    const sin = Math.sin(change);
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId());
    for (const pad of pads) {
        const dx = (pad.x - item.getState_X()) / milPerMm;
        const dy = (pad.y - item.getState_Y()) / milPerMm;
        if (!padFits(x + dx * cos - dy * sin, y + dx * sin + dy * cos)) {
            throw Error(`拟放置的焊盘进入机械间隙 ${ref}.${pad.padNumber}`);
        }
    }
}
const drillDiameter = Math.round(3 * milPerMm * 100) / 100;
const freestanding = await eda.pcb_PrimitivePad.getAll();
for (const [index, [x, y]] of mounts.entries()) {
    const number = `MH${index + 1}`;
    const known = freestanding.find(pad => pad.getState_PadNumber() === number);
    const drill = known || await eda.pcb_PrimitivePad.create(12, number, coord(x), coord(y), 0,
        ['ELLIPSE', drillDiameter, drillDiameter], '', ['ROUND', drillDiameter], 0, 0, 0, false, 0);
    if (!drill) throw Error(`无法建立安装孔 ${number}`);
}

for (const [ref, [x, y, rotation]] of placement) {
    const id = devices.get(ref).getState_PrimitiveId();
    if (!await eda.pcb_PrimitiveComponent.modify(id, {x: coord(x), y: coord(y), rotation})) {
        throw Error(`无法放置 ${ref}`);
    }
}

const placed = await eda.pcb_PrimitiveComponent.getAll();
let checkedPads = 0;
for (const item of placed) {
    const ref = item.getState_Designator();
    const [x, y, rotation] = placement.get(ref);
    if (Math.hypot(item.getState_X() - coord(x), item.getState_Y() - coord(y)) > 0.05 ||
        (item.getState_Rotation() + 360) % 360 !== rotation) throw Error(`封装位置未保存 ${ref}`);
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId());
    for (const pad of pads) {
        const px = (pad.x - origin) / milPerMm;
        const py = (pad.y - origin) / milPerMm;
        if (!padFits(px, py)) {
            throw Error(`焊盘中心进入机械间隙 ${ref}.${pad.padNumber}`);
        }
        ++checkedPads;
    }
    if (/^D[1-8]$/.test(ref)) {
        const byPin = new Map(pads.map(pad => [String(pad.padNumber), pad]));
        const anchor = byPin.get('3');
        const dx = (byPin.get('1').x + byPin.get('2').x) / 2 - anchor.x;
        const dy = (byPin.get('1').y + byPin.get('2').y) / 2 - anchor.y;
        if ((dx * x + dy * y) / (Math.hypot(dx, dy) * Math.hypot(x, y)) < 0.999) {
            throw Error(`光电管感光方向校验失败 ${ref}`);
        }
    }
}
if (!await eda.pcb_Document.save()) throw Error('头部 PCB 布局保存失败');
await eda.pcb_Document.zoomToBoardOutline();
const drc = await eda.pcb_Drc.check(true, false, true);
return {
    pcbId, placed: placed.length, checkedPads, optics: 8, mechanicalHoles: mounts.length,
    clearance: drc.filter(group => group.name === 'Clearance Error').flatMap(group =>
        group.list.flatMap(kind => kind.list.map(issue =>
            [issue.obj1.suffix, issue.obj2.suffix, issue.explanation.param.minDistance]))),
    unrouted: drc.find(group => group.name === 'Connection Error')?.count ?? 0,
};
