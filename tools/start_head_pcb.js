// Open the existing local project before running this file with the EasyEDA Pro CLI.
const projectId = '7239b9e3841acf1679d4c0f621eb0a6bfb1a772c5f56a66e25583fcb1d733b4d';
const headId = '381c5c2e8a5fc854';
const bodyId = 'fa1a79aa3d493b6b';
const bodyPcbId = 'df6d071872b34b46';
const project = await eda.dmt_Project.getCurrentProjectInfo();
const head = await eda.dmt_Schematic.getSchematicInfo(headId);
if (project?.uuid !== projectId || head?.page?.length !== 3) throw Error('未找到头部三页原理图');

let board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.schematic?.uuid === headId);
if (!board) {
    const createdName = await eda.dmt_Board.createBoard(headId);
    if (!createdName || !await eda.dmt_Project.waitForReady()) throw Error('未能创建头部 PCB 板组');
    board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.schematic?.uuid === headId);
}

if (!board || board.schematic?.uuid !== headId) throw Error('头部 PCB 对应的原理图不正确');
const body = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.schematic?.uuid === bodyId);
if (body?.pcb?.uuid !== bodyPcbId) throw Error('壳内主板的原理图与 PCB 关联发生变化');

let pcbId = board.pcb?.uuid;
if (!pcbId) {
    pcbId = await eda.dmt_Pcb.createPcb(board.name);
    if (!pcbId || !await eda.dmt_Project.waitForReady()) throw Error('未能创建头部 PCB 文件');
}
if (pcbId === bodyPcbId) throw Error('不能在壳内主板绘制头部板框');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');
if ((await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid !== pcbId) throw Error('当前 PCB 不符');

const outlines = await eda.pcb_PrimitivePolyline.getAll(undefined, 11);
if (!outlines.length) {
    // The existing mechanical model reserves a round PCB with a 38 mm radius.
    const polygon = eda.pcb_MathPolygon.createPolygon(['CIRCLE', 4000, 4000, 38 / 0.0254]);
    if (!polygon || !await eda.pcb_PrimitivePolyline.create('', 11, polygon, 5, true)) {
        throw Error('未能保存直径 76 mm 的头部板框');
    }
}
let components = await eda.pcb_PrimitiveComponent.getAll();
if (!components.length) {
    if (!await eda.pcb_Document.importChanges(undefined, true)) throw Error('从头部原理图导入封装失败');
    components = await eda.pcb_PrimitiveComponent.getAll();
}
const refs = new Set(components.map(component => component.getState_Designator()));
for (const ref of ['D1', 'D8', 'U200', 'J203', 'U301', 'R301']) {
    if (!refs.has(ref)) throw Error(`PCB 缺少 ${ref} 封装`);
}
if (refs.size !== 128 || refs.has('U101')) throw Error(`PCB 器件与三页头部图不符，共 ${refs.size}`);
const nets = new Set(await eda.pcb_Net.getAllNetsName());
for (const net of ['GND', 'V3V3_A', 'V3V3_D', 'BAT_SENSE', ...Array.from({length: 8}, (_, i) => `ADC${i}`)]) {
    if (!nets.has(net)) throw Error(`PCB 缺少跨页网络 ${net}`);
}
if (!await eda.pcb_Document.save()) throw Error('头部 PCB 保存失败');
await eda.pcb_Document.zoomToBoardOutline();
return {pcbId, packages: refs.size, networks: nets.size, outline: (await eda.pcb_PrimitivePolyline.getAll(undefined, 11))
    .map(line => line.getState_Polygon().getSource())};
