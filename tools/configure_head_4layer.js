// Add a dedicated return plane and an internal routing layer to the head PCB.
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('头部 PCB 与原理图关联不符');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 尚未打开');

async function copperLayers() {
    return (await eda.pcb_Layer.getAllLayers()).filter(layer => layer.type === 'SIGNAL' && layer.layerStatus !== 0)
        .map(({id, name}) => [id, name]);
}
async function checkConnections() {
    const drc = await eda.pcb_Drc.check(true, false, true);
    const problems = drc.filter(group => group.name !== 'Connection Error');
    if (problems.length) throw Error(JSON.stringify(problems.flatMap(group => group.list.flatMap(item =>
        item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
    const items = drc.find(group => group.name === 'Connection Error')?.list ?? [];
    if (items.some(item => ['GND', 'V3V3_A', 'V3V3_D', 'REF165'].includes(item.name))) throw Error('地网或供电不连通');
    return JSON.stringify(items.map(item => [item.name, item.count]).sort());
}

const startLayers = await copperLayers();
if (startLayers.length !== 2 || startLayers.some(([id]) => ![1, 2].includes(id))) throw Error('原头部板层数不符');
const outline = (await eda.pcb_PrimitivePolyline.getAll()).find(item => item.getState_Layer() === 11)
    ?.getState_Polygon().getSource();
if (outline?.[0] !== 'CIRCLE' || outline[1] !== 4000 || outline[2] !== 4000 ||
    Math.abs(outline[3] - 1496.063) > 0.1) throw Error('头部圆形板框不符');
const before = await checkConnections();
let expanded = false;
let pourId;
try {
    if (!await eda.pcb_Layer.setTheNumberOfCopperLayers(4)) throw Error('新增内层失败');
    expanded = true;
    let layers = await copperLayers();
    for (let i = 0; layers.length !== 4 && i < 6; i++) {
        await new Promise(resolve => setTimeout(resolve, 250));
        layers = await copperLayers();
    }
    if (layers.length !== 4 || !layers.some(([id]) => id === 15) || !layers.some(([id]) => id === 16)) {
        throw Error('内层编号不符 '+JSON.stringify(layers));
    }
    const boundary = eda.pcb_MathPolygon.createPolygon(['CIRCLE', 4000, 4000, 1480]);
    const plane = await eda.pcb_PrimitivePour.create('GND', 15, boundary, 'solid', false, 'GND_INNER', 1, 8, false);
    if (!plane) throw Error('内层地平面未写入');
    pourId = plane.getState_PrimitiveId();
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    const regions = (await eda.pcb_PrimitivePoured.getAll()).filter(item => item.getState_Layer() === 15);
    const pours = (await eda.pcb_PrimitivePour.getAll()).filter(item => item.getState_Layer() === 15);
    if (!regions.length || pours.length !== 1 || pours[0].getState_Net() !== 'GND') throw Error('内层地铜未生成');
    if (await checkConnections() !== before) throw Error('改叠层后既有网络发生变化');
    if (!await eda.pcb_Document.save()) throw Error('四层头部 PCB 保存失败');
    return {layers, innerGroundRegions: regions.length, stackup: await eda.pcb_Layer.getStackup()};
} catch (error) {
    if (pourId && !await eda.pcb_PrimitivePour.delete(pourId)) throw Error('内层地铜回退失败 '+error);
    if (expanded && !await eda.pcb_Layer.setTheNumberOfCopperLayers(2)) throw Error('两层配置回退失败 '+error);
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    throw error;
}
