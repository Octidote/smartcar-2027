// Place the imported parts inside the front-mounted motor stage outline in EasyEDA.
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(item => item.name === '双路电机功率板');
const id = board?.pcb?.uuid;
if (!id) throw Error('双路电机功率板尚未创建');
const tab = await eda.dmt_EditorControl.openDocument(id);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('功率 PCB 未就绪');
const placement = {
    J401:[0,16,180], J402:[0,-9], J403:[-21,-9,90], J404:[-16.5,15.5], J405:[16.5,15.5], J406:[21,-9,90],
    Q401:[0,7.5,90], D401:[-5,6.5], D402:[-5.4,12.2,90],
    U401:[7,2], U402:[-18,-2.8], U403:[-7.7,-1.5], U404:[8.6,-4.5],
    U405:[-15.5,6], U406:[15.5,6],
    C401:[0,0.9], C402:[7.2,6.4], C403:[4,-2.9], C404:[1.7,-4.6],
    C405:[-20,-0.7], C406:[-4,-2.8], C407:[6,-4.8],
    C408:[-9.7,8.2,90], C409:[-10.4,11.1], C410:[-13.5,12.1], C411:[-16.6,10.8],
    C412:[-11.9,1.45], C413:[9.6,11.5], C414:[19.4,10.5], C415:[16.1,12.1], C416:[14,10.7],
    C417:[20.2,2], R401:[-4.8,3.6], R402:[12,-3.8], R403:[12,-5.4],
    R404:[-18.1,-5.8], R405:[-18.1,-7.5], R406:[16.5,-3.6], R407:[16.5,-5.3],
    R408:[-11.9,0], R409:[-17.5,1.4], R410:[20.2,0.5], R411:[13,0.5],
};
const origin = 4000;
const mil = mm => Math.round((origin + mm / 0.0254)*100)/100;
const pieces = await eda.pcb_PrimitiveComponent.getAll();
if (pieces.length !== Object.keys(placement).length || pieces.some(p => !placement[p.getState_Designator()])) {
    throw Error('功率板器件与原理图不同步');
}
const polylines = await eda.pcb_PrimitivePolyline.getAll();
if (polylines.some(piece=>piece.getState_Net()) ||
    (await eda.pcb_PrimitiveLine.getAll()).some(piece=>piece.getState_Net())) throw Error('功率 PCB 已布线');
const outline = eda.pcb_MathPolygon.createPolygon([
    mil(-26),mil(-20),'L',mil(26),mil(-20),mil(26),mil(20),mil(-26),mil(20),mil(-26),mil(-20),
]);
if (!polylines.some(piece => piece.getState_Layer()===11) &&
    !await eda.pcb_PrimitivePolyline.create('',11,outline,6,false)) throw Error('板框无法创建');
const mounts = [[-10,-15.5],[10,-15.5]];
const pads = await eda.pcb_PrimitivePad.getAll();
for (const [index,[x,y]] of mounts.entries()) {
    const ref = 'MH'+(index+1);
    if (pads.some(p=>p.getState_PadNumber()===ref)) continue;
    const drill = Math.round(3.2/0.0254*100)/100;
    if (!await eda.pcb_PrimitivePad.create(12,ref,mil(x),mil(y),0,
        ['ELLIPSE',drill,drill],'',['ROUND',drill],0,0,0,false,0)) throw Error('无法建立固定孔');
}
for (const piece of pieces) {
    const [x,y,rotation=0] = placement[piece.getState_Designator()];
    if (!await eda.pcb_PrimitiveComponent.modify(piece.getState_PrimitiveId(),{x:mil(x),y:mil(y),rotation})) {
        throw Error('布件失败 ' + piece.getState_Designator());
    }
}
await eda.pcb_Document.startCalculatingRatline();
const drc = await eda.pcb_Drc.check(true,false,true);
const conflicting = drc.filter(x=>x.name!=='Connection Error').flatMap(cat=>cat.list.flatMap(group=>group.list.map(item=>
    [group.name,item.obj1?.suffix,item.obj2?.suffix,item.explanation?.param?.minDistance])));
if (conflicting.length) throw Error(JSON.stringify(conflicting));
if (!await eda.pcb_Document.save()) throw Error('功率板布局未保存');
return {sizeMm:[52,40],mounts,footprints:pieces.length,nonConnectionDrc:0,
    outstandingConnections:drc.find(x=>x.name==='Connection Error')?.count ?? 0};
