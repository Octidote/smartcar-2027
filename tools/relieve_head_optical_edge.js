// Cut eight optical windows in PCB2 and carry the analog rail on inner copper.
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('PCB2 与头部原理图不匹配');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('PCB2 未就绪');

const outline = (await eda.pcb_PrimitivePolyline.getAll()).filter(item => item.getState_Layer() === 11);
if (outline.length !== 1 || outline[0].getState_Polygon().getSource()[0] !== 'CIRCLE') {
    throw Error('PCB2 板框已改动，请对照光窗改版前备份');
}
const [, ox, oy, radius] = outline[0].getState_Polygon().getSource();
if (ox !== 4000 || oy !== 4000 || Math.abs(radius * .0254 - 38) > .002) throw Error('板框基准不符');
const baselineStack = await eda.pcb_Layer.getStackup();
if ((await eda.pcb_Drc.check(true, false, true)).length) throw Error('基线 PCB 有 DRC 错误');
const oldSource = await eda.sys_FileManager.getDocumentSource();
const railNet = 'V3V3_A';
const pours = await eda.pcb_PrimitivePour.getAll();
const grounds = pours.filter(pour => pour.getState_Net() === 'GND' && [2, 15].includes(pour.getState_Layer()));
const rail = pours.find(pour => pour.getState_Net() === railNet && pour.getState_Layer() === 1);
if (grounds.length !== 2 || !rail || pours.length !== 3 || grounds.some(pour =>
    pour.getState_ComplexPolygon().getSource()[0] !== 'CIRCLE')) throw Error('基线铜区不符');

const angleStep = Math.PI / 4;
const oxMm = x => (x - ox) * .0254, oyMm = y => (y - oy) * .0254;
const coordinate = value => Math.round(value / .0254 * 1000) / 1000;
const local = ([x, y], angle) => [
    x * Math.cos(angle) - y * Math.sin(angle), x * Math.sin(angle) + y * Math.cos(angle),
];
const polar = (radius, angle) => [radius * Math.cos(angle), radius * Math.sin(angle)];
const physical = ([x, y]) => [ox + coordinate(x), oy + coordinate(y)];

function relievedCircle(outerRadius, halfWidth) {
    const rootCenter = 36.73, flareStart = 36.95, blendRadius = .65;
    const startAngle = Math.atan(.045), endAngle = Math.atan(.60);
    const turn = Math.asin(halfWidth / rootCenter);
    const rootX = rootCenter - halfWidth * Math.sin(turn);
    const rootY = halfWidth * Math.cos(turn);
    const flareY = rootY + (flareStart - rootX) * Math.tan(startAngle);
    const flare = angle => [
        flareStart + blendRadius * (Math.sin(angle) - Math.sin(startAngle)),
        flareY + blendRadius * (Math.cos(startAngle) - Math.cos(angle)),
    ];
    const [blendX, blendY] = flare(endAngle);
    const mouthY = x => blendY + (x - blendX) * Math.tan(endAngle);
    let lo = blendX, hi = outerRadius;
    for (let iteration = 0; iteration < 30; iteration++) {
        const x = (lo + hi) / 2;
        if (Math.hypot(x, mouthY(x)) > outerRadius) hi = x;
        else lo = x;
    }
    const wall = Array.from({length: 7}, (_, index) => flare(startAngle + (endAngle - startAngle) * index / 6));
    wall.push([lo, mouthY(lo)]);
    const notch = wall.slice().reverse().map(([x, y]) => [x, -y]);
    for (let i = 0; i <= 24; i++) {
        const angle = -Math.PI / 2 - turn - (Math.PI - 2 * turn) * i / 24;
        notch.push([rootCenter + halfWidth * Math.cos(angle), halfWidth * Math.sin(angle)]);
    }
    notch.push(...wall);
    const mouth = Math.atan2(mouthY(lo), lo);
    const contour = [];
    for (let index = 0; index < 8; index++) {
        const angle = index * angleStep;
        contour.push(...notch.map(point => local(point, angle)));
        for (let segment = 1; segment < 24; segment++) {
            contour.push(polar(outerRadius, angle + mouth + (angleStep - 2 * mouth) * segment / 24));
        }
    }
    return contour;
}

const boardContour = relievedCircle(38, .69);
const polygon = points => eda.pcb_MathPolygon.createPolygon([
    ...physical(points[0]), 'L', ...points.slice(1).flatMap(physical), ...physical(points[0]),
]);
const segmentList = points => points.map((point, index) => [point, points[(index + 1) % points.length]]);
const boardSegments = segmentList(boardContour);
const pointSegmentDistance = ([x, y], [ax, ay], [bx, by]) => {
    const dx = bx - ax, dy = by - ay;
    const t = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)));
    return Math.hypot(x - ax - t * dx, y - ay - t * dy);
};
const cross = ([ax, ay], [bx, by], [cx, cy]) => (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
const lineDistance = ([a, b], [c, d]) => {
    if (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0) return 0;
    return Math.min(pointSegmentDistance(a, c, d), pointSegmentDistance(b, c, d),
        pointSegmentDistance(c, a, b), pointSegmentDistance(d, a, b));
};
const fixedPads = new Map();
let padClearance = Infinity;
const diodes = (await eda.pcb_PrimitiveComponent.getAll()).filter(part => /^D[1-8]$/.test(part.getState_Designator()));
if (diodes.length !== 8) throw Error('光电通道数不符');
for (const diode of diodes) {
    const id = diode.getState_PrimitiveId();
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(id);
    fixedPads.set(id, JSON.stringify(pins.map(({padNumber, x, y, net}) => [padNumber, x, y, net])));
    for (const pad of pins) {
        const [, w, h] = pad.pad;
        const cx = oxMm(pad.x), cy = oyMm(pad.y);
        const halfW = w * .0254 / 2, halfH = h * .0254 / 2;
        const corners = [[-halfW, -halfH], [halfW, -halfH], [halfW, halfH], [-halfW, halfH]]
            .map(point => local(point, pad.rotation * Math.PI / 180))
            .map(([x, y]) => [cx + x, cy + y]);
        for (const side of segmentList(corners)) {
            for (const edge of boardSegments) padClearance = Math.min(padClearance, lineDistance(side, edge));
        }
    }
}
if (padClearance < .30) throw Error('焊盘到新板边不足 0.30 mm，实际 ' + padClearance);

const feeds = new Map();
for (const via of await eda.pcb_PrimitiveVia.getAll(railNet)) {
    if (via.getState_Net() !== railNet) continue;
    const x = oxMm(via.getState_X()), y = oyMm(via.getState_Y()), r = Math.hypot(x, y);
    const angle = (Math.atan2(y, x) + 2 * Math.PI) % (2 * Math.PI);
    const index = Math.floor(angle / angleStep);
    const offset = angle - index * angleStep;
    if (r < 34.8 || r > 34.98 || offset < .065 || offset > .10) continue;
    const current = feeds.get(index);
    if (current && Math.hypot(current.x - x, current.y - y) > .002) throw Error('光电偏置分支有歧义 ' + index);
    feeds.set(index, {x, y, angle});
}
if (feeds.size !== 8) throw Error('必须匹配八个已有偏置过孔，实际 ' + feeds.size);

async function rebuild() {
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
}

try {
    if (!await eda.pcb_PrimitivePolyline.delete(outline)) throw Error('移除旧板框失败');
    if (!await eda.pcb_PrimitivePolyline.create('', 11, polygon(boardContour), 5, true)) throw Error('新板框未写入');
    if (!await eda.pcb_PrimitivePour.delete(rail.getState_PrimitiveId())) throw Error('旧偏置铜带未移除');
    const routeRadius = 34.4;
    const route = [];
    const feedOrder = [1, 2, 3, 4, 5, 6, 7, 0].map((index, order) => {
        const feed = feeds.get(index);
        return {...feed, angle: feed.angle + (order === 7 ? 2 * Math.PI : 0)};
    });
    for (const [index, feed] of feedOrder.entries()) {
        const {angle, x, y} = feed;
        const start = polar(routeRadius, angle);
        if (!route.length) route.push(start);
        const tapShape = eda.pcb_MathPolygon.createPolygon([...physical(start), 'L', ...physical([x, y])]);
        const tap = await eda.pcb_PrimitivePolyline.create(railNet, 16, tapShape, coordinate(.42), false);
        if (tap?.getState_Net() !== railNet) throw Error('模拟电源分支未写入 ' + index);
        if (index < feedOrder.length - 1) {
            const step = (feedOrder[index + 1].angle - angle) / 16;
            for (let part = 1; part <= 16; part++) route.push(polar(routeRadius, angle + part * step));
        }
    }
    const routeShape = eda.pcb_MathPolygon.createPolygon([...physical(route[0]), 'L', ...route.slice(1).flatMap(physical)]);
    const path = await eda.pcb_PrimitivePolyline.create(railNet, 16, routeShape, coordinate(.42), false);
    if (path?.getState_Net() !== railNet) throw Error('内层偏置干线未写入');

    await rebuild();
    const drc = await eda.pcb_Drc.check(true, false, true);
    if (drc.length) throw Error(JSON.stringify(drc.slice(0, 1).map(group => [group.name,
        group.list.slice(0, 2).map(item => [item.name, item.list.length, item.list.slice(0, 4)])])));
    for (const [id, before] of fixedPads) {
        const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(id);
        if (JSON.stringify(pins.map(({padNumber, x, y, net}) => [padNumber, x, y, net])) !== before) {
            throw Error('光电焊盘位置或网络和基线不符');
        }
    }
    const stack = await eda.pcb_Layer.getStackup();
    if (JSON.stringify(stack) !== JSON.stringify(baselineStack)) throw Error('光窗改版改变物理叠层');
    if (!await eda.pcb_Document.save()) throw Error('PCB2 未保存');
    return {opticalNotches: 8, padsMinToEdgeMm: +padClearance.toFixed(3), biasTaps: feeds.size,
        innerCopperLayerId: 16, outlineVertices: boardContour.length, drc: 0};
} catch (error) {
    if (!await eda.sys_FileManager.setDocumentSource(oldSource) ||
        !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('回退失败：' + error);
    await rebuild();
    if ((await eda.pcb_Drc.check(true, false, true)).length || !await eda.pcb_Document.save()) {
        throw Error('回退自检失败：' + error);
    }
    throw error;
}
