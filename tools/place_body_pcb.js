// Initial placement for PCB1 in EasyEDA Pro. Coordinates are mm relative to
// the tray center, with +X towards the front and +Y towards the left wheel.
const pcbId = 'df6d071872b34b46';
const schematicId = 'fa1a79aa3d493b6b';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== schematicId) throw Error('找不到关联的壳内 PCB');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('壳内 PCB 未就绪');
if ((await eda.pcb_PrimitivePolyline.getAll()).length ||
    (await eda.pcb_PrimitiveLine.getAll()).length) throw Error('壳内 PCB 已有板框或走线');

const outline = [
    [-31, -18], [-23, -18], [-23, -15.8], [-22.2, -15], [-15, -15], [-14.2, -15.8],
    [-14.2, -18], [31, -18], [31, 18], [-14.2, 18], [-14.2, 15.8], [-15, 15],
    [-22.2, 15], [-23, 15.8], [-23, 18], [-31, 18], [-31, -18],
];
const placement = {
    J1: [-27.01, 14.36, 0],
    F201: [-24.12, 9.24, 180],
    D202: [-23.32, 6.4, 0],
    D201: [-24.0, 3.92, 0],
    D203: [-28.75, 1.68, 270],
    U1: [-24.91, -1.04, 0],
    L1: [-25.01, -7.61, 270],
    C1: [-20.98, -1.35, 270],
    C2: [-23.02, -1.78, 270],
    C3: [-26.95, -1.7, 90],
    C4: [-25.4, -14.77, 90],
    C5: [-28.52, -14.77, 90],
    C6: [-20.95, -5.5, 90],
    C11: [-17.82, 13.14, 0],
    R1: [-20.81, -10.69, 90],
    R2: [-21.6, 1.63, 180],
    R3: [-24.25, 1.38, 180],
    R4: [-26.91, 1.43, 180],
    R5: [-29.0, -2.32, 0],
    U3: [-10.43, -13.55, 180],
    C7: [-13.1, -15.86, 90],
    C8: [-7.14, -15.97, 180],
    U2: [-6.83, -13.68, 0],
    C9: [-5.09, -16.37, 90],
    C10: [-4.65, -12.95, 90],
    R6: [-7.21, -11.02, 0],
    R7: [-10.7, -11.05, 0],
    J101: [7.82, 14.39, 0],
    J102: [-10.32, 14.32, 0],
    J103: [11.02, -14.31, 0],
    J104: [27.14, -11.24, 90],
    J105: [18.68, -14.4, 0],
    U101: [22.31, 7.87, 90],
    U102: [21.52, 2.5, 90],
    U103: [-0.12, -13.61, 90],
    U104: [-0.15, -16.68, 0],
    U105: [5.35, -15.38, 0],
    C101: [23.42, 10.65, 0],
    C102: [24.02, 0.04, 90],
    C103: [4.97, -11.01, 0],
    C104: [-3.26, -16.77, 0],
    C105: [5.58, -13.03, 90],
    C106: [20.22, 5.76, 90],
    C107: [4.85, -17.15, 0],
    R101: [23.7, 5.22, 0],
    R102: [20.22, -0.85, 90],
    R103: [0.55, -11.0, 0],
    R104: [-14.7, 13.12, 90],
    R105: [6.80, -12.13, 90],
    R106: [21.5, -10.3, 0],
    R107: [22.77, -5.77, 90],
    R108: [22.8, -8.45, 90],
    R109: [-15.7, 11.03, 0],
    R110: [20.4, -7.82, 90],
    R111: [26.78, -3.48, 0],
    R112: [29.41, -3.26, 0],
};
const origin = 4000;
const mmPerMil = 0.0254;
const toMil = mm => origin + Math.round(mm / mmPerMil * 100) / 100;
const toMm = mil => (mil - origin) * mmPerMil;
const angle = degrees => (degrees + 360) % 360;

const originals = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [
    item.getState_Designator(), {
        id: item.getState_PrimitiveId(), x: item.getState_X(), y: item.getState_Y(),
        rotation: item.getState_Rotation(),
    },
]));
if (originals.size !== Object.keys(placement).length || [...originals.keys()].some(ref => !placement[ref])) {
    throw Error('壳内 PCB 的器件位号与布局清单不符');
}

function pointFits(x, y) {
    if (Math.abs(x) < 19.5 && Math.abs(y) < 10.5) return false;
    let inside = false;
    for (let i = 1; i < outline.length; i++) {
        const [ax, ay] = outline[i - 1];
        const [bx, by] = outline[i];
        const dx = bx - ax;
        const dy = by - ay;
        const t = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)));
        if (Math.hypot(x - ax - t * dx, y - ay - t * dy) < 0.2) return false;
        if ((ay > y) !== (by > y) && x < ax + (y - ay) * dx / dy) inside = !inside;
    }
    return inside;
}

function padPoints(pad) {
    if (pad.pad[0] === 'POLYGON') {
        const coordinates = pad.pad[1].filter(item => typeof item === 'number');
        return coordinates.reduce((points, x, index) => {
            if (index % 2 === 0) points.push([x, coordinates[index + 1]]);
            return points;
        }, []);
    }
    const [, width, height] = pad.pad;
    if (!Number.isFinite(width) || !Number.isFinite(height)) throw Error('无法检查焊盘形状');
    const a = (pad.rotation || 0) * Math.PI / 180;
    const c = Math.cos(a);
    const s = Math.sin(a);
    return [-width / 2, width / 2].flatMap(dx => [-height / 2, height / 2]
        .map(dy => [pad.x + c * dx - s * dy, pad.y + s * dx + c * dy]));
}

const pinsBefore = new Map();
for (const [ref, {id}] of originals) {
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(id);
    for (const pad of pads) pinsBefore.set(`${ref}.${pad.padNumber}`, pad.net || '');
}
let outlineId;
const moved = [];
try {
    const [first, ...rest] = outline.map(point => point.map(toMil));
    const polygon = eda.pcb_MathPolygon.createPolygon([...first, 'L', ...rest.flat()]);
    const boundary = await eda.pcb_PrimitivePolyline.create('', 11, polygon, 5, true);
    if (!boundary) throw Error('板框创建失败');
    outlineId = boundary.getState_PrimitiveId();
    for (const [ref, original] of originals) {
        const [x, y, rotation] = placement[ref];
        moved.push(original);
        if (!await eda.pcb_PrimitiveComponent.modify(original.id, {x: toMil(x), y: toMil(y), rotation})) {
            throw Error(`放置失败 ${ref}`);
        }
    }

    let pinsChecked = 0;
    for (const item of await eda.pcb_PrimitiveComponent.getAll()) {
        const ref = item.getState_Designator();
        const [x, y, rotation] = placement[ref];
        if (Math.hypot(item.getState_X() - toMil(x), item.getState_Y() - toMil(y)) > 0.05 ||
            angle(item.getState_Rotation()) !== rotation) throw Error(`坐标校验失败 ${ref}`);
        const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId());
        for (const pad of pads) {
            const pin = `${ref}.${pad.padNumber}`;
            if (pinsBefore.get(pin) !== (pad.net || '')) throw Error(`焊盘网络变化 ${pin}`);
            if (padPoints(pad).some(([px, py]) => !pointFits(toMm(px), toMm(py)))) {
                throw Error(`焊盘进入板边或核心板包络 ${pin} ${JSON.stringify(padPoints(pad).map(point => point.map(toMm)))}`);
            }
            pinsChecked++;
        }
    }
    if (pinsChecked !== pinsBefore.size) throw Error('焊盘数量变化');
    const drc = await eda.pcb_Drc.check(true, false, true);
    const unexpected = drc.filter(group => group.name !== 'Connection Error');
    if (unexpected.length) throw Error('布局 DRC ' + JSON.stringify(unexpected.map(group => ({
        name: group.name, count: group.count, samples: group.list?.flatMap(kind => kind.list || [])
            .slice(0, 12).map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param]),
    }))));
    if (!await eda.pcb_Document.save()) throw Error('壳内 PCB 保存失败');
    return {
        pcbId, footprints: originals.size, pinsChecked,
        connectedPins: [...pinsBefore.values()].filter(Boolean).length,
        outline: [62, 36], notchDepth: 3,
        awaitingRouting: drc.find(group => group.name === 'Connection Error')?.count ?? 0,
    };
} catch (error) {
    for (const {id, x, y, rotation} of moved) {
        if (!await eda.pcb_PrimitiveComponent.modify(id, {x, y, rotation})) throw Error(`回退失败 ${error}`);
    }
    if (outlineId && !await eda.pcb_PrimitivePolyline.delete([outlineId])) throw Error(`板框回退失败 ${error}`);
    throw error;
}
