// Separate the reference-output lands and connect both bypass capacitors.
const pcbId = '2c80224f17b3390c';
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.pcb?.uuid === pcbId);
if (board?.schematic?.uuid !== '381c5c2e8a5fc854') throw Error('当前工程没有头部采样板');
const tab = await eda.dmt_EditorControl.openDocument(pcbId);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('头部 PCB 未就绪');

const parts = new Map((await eda.pcb_PrimitiveComponent.getAll()).map(item => [item.getState_Designator(), item]));
const reference = 'REF165';
const capacitor = parts.get('C42');
const original = {x: capacitor.getState_X(), y: capacitor.getState_Y(), rotation: capacitor.getState_Rotation()};
if (Math.hypot(original.x - 4299.21, original.y - 4023.62) > 0.08 || original.rotation !== 0) {
    throw Error('C42 已经调整，须复核当前焊盘');
}
const componentPad = async (ref, number) => {
    const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(parts.get(ref).getState_PrimitiveId());
    const pad = pins.find(item => item.padNumber === number);
    if (pad?.net !== reference) throw Error(`基准网络焊盘不匹配 ${ref}.${number}`);
    return [pad.x, pad.y];
};
const ratlines = async net => (await eda.pcb_Document.getRatlines({net, page: 1, pageSize: 1})).total;
const checkDrc = () => eda.pcb_Drc.check(true, false, true);
const relevant = results => new Map(results.find(group => group.name === 'Connection Error')?.list
    .filter(item => item.name !== reference).map(item => [item.name, item.count]) ?? []);
const beforeDrc = await checkDrc();
const before = relevant(beforeDrc);
const starting = await ratlines(reference);
if (beforeDrc.some(group => group.name !== 'Connection Error') || before.has('GND') || starting < 2) {
    throw Error('基准原始 PCB 状态异常');
}

const newTracks = [];
const capacitorId = capacitor.getState_PrimitiveId();
try {
    const moved = await eda.pcb_PrimitiveComponent.modify(capacitorId, {...original, x: original.x + 14});
    if (!moved) throw Error('C42 焊盘间距调整失败');

    const resistor = await componentPad('R35', '2');
    const bulk = await componentPad('C42', '1');
    const bypass = await componentPad('C45', '1');
    for (const [start, ...nodes] of [
        [resistor, bulk],
        [bulk, [4280, 4025], [4320, 4065], [4385, 4065], [4405, 4045], [4405, 4025], bypass],
    ]) {
        const geometry = eda.pcb_MathPolygon.createPolygon([...start, 'L', ...nodes.flat()]);
        const track = await eda.pcb_PrimitivePolyline.create(reference, 1, geometry, 8, false);
        if (track?.getState_Net() !== reference) throw Error('基准源到去耦的走线未写入');
        newTracks.push(track);
    }

    await eda.pcb_Document.startCalculatingRatline();
    const afterDrc = await checkDrc();
    const after = relevant(afterDrc);
    const problems = afterDrc.filter(group => group.name !== 'Connection Error');
    if (problems.length) throw Error(JSON.stringify(problems.flatMap(group => group.list.flatMap(item =>
        item.list.map(issue => [issue.obj1?.suffix, issue.obj2?.suffix, issue.explanation?.param?.minDistance])))));
    const ending = await ratlines(reference);
    if (ending !== starting - 1 || after.size !== before.size ||
        [...before].some(([net, value]) => after.get(net) !== value)) {
        throw Error(`移动 C42 后的连通性异常 ${starting} → ${ending}`);
    }
    if (!await eda.pcb_Document.save()) throw Error('基准源走线保存失败');
    return {reference: ending, ground: await ratlines('GND'), padMoveMil: 14};
} catch (error) {
    if (newTracks.length && !await eda.pcb_PrimitivePolyline.delete(newTracks)) throw Error(`基准走线回退失败 ${error}`);
    if (!await eda.pcb_PrimitiveComponent.modify(capacitorId, original)) throw Error(`C42 位置回退失败 ${error}`);
    await eda.pcb_Document.startCalculatingRatline();
    throw error;
}
