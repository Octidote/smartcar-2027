const {board, rows} = __CLI__.args ?? {};
const locations = new Map([
    ['PCB1', ['df6d071872b34b46', 92.975, 104.058]],
    ['PCB2', ['2c80224f17b3390c', 90.370, 128.747]],
    ['PCB3', ['e9be92e510ca103f', 133.500, 108.600]],
    ['PCB4', ['a0a1eb862ee8e4f8', 78.600, 106.100]],
]);
if (!locations.has(board)) throw Error('请选择 PCB1、PCB2、PCB3 或 PCB4');
const side = rows?.length;
if (!Array.isArray(rows) || ![29, 33, 37].includes(side) ||
    rows.some((row, index) => typeof row !== 'string' || row.length !== side ||
        !/^[01]+$/.test(row) || !row.startsWith('0000') || !row.endsWith('0000') ||
        ((index < 4 || index >= side - 4) && row.includes('1')))) {
    throw Error('二维码矩阵须为标准版本 1–3，含四格留白');
}

const [pcb, x, y] = locations.get(board);
const mmToMil = mm => mm / 0.0254;
const topSilk = 3;
const imageSide = mmToMil(10);
const left = mmToMil(x - 5);
const top = mmToMil(y + 5);
for (let attempts = 0; attempts < 15; attempts++) {
    const boards = await eda.dmt_Board.getAllBoardsInfo();
    if (boards?.some(item => item.pcb?.uuid === pcb)) break;
    await new Promise(resolve => setTimeout(resolve, 1000));
}
const tab = await eda.dmt_EditorControl.openDocument(pcb);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
    (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcb) {
    throw Error('未打开 ' + board);
}
const marks = (await eda.pcb_PrimitiveString.getAll(1)).map(mark => mark.getState_Text());
if (!marks.includes('温州大学') || !marks.includes('硅基彼岸')) {
    throw Error('请使用已写入学校和队名的试样工程');
}
const images = await eda.pcb_PrimitiveImage.getAll();
if (images.some(image => image.getState_Layer() === topSilk &&
    Math.abs(image.getState_X() - left) < 0.1 && Math.abs(image.getState_Y() - top) < 0.1)) {
    throw Error('已有二维码或图像，先核对原标记');
}
const drc = async () => (await eda.pcb_Drc.check(true, false, true)).map(group => [group.name, group.count]);
const baseline = await drc();
if (baseline.length) throw Error('添加前 DRC：' + JSON.stringify(baseline));

// 白色丝印对应浅色格和留白。深色格露出深色阻焊。
const cell = imageSide / side;
const paths = [];
for (const [rowIndex, row] of rows.entries()) {
    const y1 = (side - rowIndex) * cell;
    const y0 = y1 - cell;
    for (const run of row.matchAll(/0+/g)) {
        const x0 = run.index * cell;
        const x1 = (run.index + run[0].length) * cell;
        paths.push([x0, y0, 'L', x1, y0, x1, y1, x0, y1, x0, y0]);
    }
}
const polygons = eda.pcb_MathPolygon.createComplexPolygon(paths);
let image;
try {
    image = await eda.pcb_PrimitiveImage.create(left, top, polygons, topSilk, imageSide, imageSide, 0, false, true);
    if (!image || image.getState_Layer() !== topSilk) throw Error('二维码写入失败');
    const issues = await drc();
    if (issues.length) throw Error('添加后 DRC：' + JSON.stringify(issues));
    if (!await eda.pcb_Document.save()) throw Error('未能保存二维码');
} catch (error) {
    if (image && !await eda.pcb_PrimitiveImage.delete([image.getState_PrimitiveId()])) {
        throw Error('二维码添加失败，副本未能完整还原：' + error);
    }
    throw error;
}
return {board, pcb, sideMm: 10, version: (side - 25) / 4, drc: 0};
