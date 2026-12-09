const board = (await eda.dmt_Board.getAllBoardsInfo()).find(b=>b.name==='壳内双路编码器转接');
const id = board?.pcb?.uuid;
const tab = id && await eda.dmt_EditorControl.openDocument(id);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('编码器 PCB 未就绪');

const placement = {
    J501:[-8,10], J502:[-8,-10], J503:[0,0],
    U501:[5.5,8.5], U502:[5.5,-8.5,180],
    R501:[-6,6.8], R502:[-3,12.1], R503:[.2,6.7,90], R504:[.2,11.5,90],
    R505:[9,9.9], R506:[9,7], C501:[2.5,6.7,90], C502:[2.5,11.5,90], C503:[8.3,12.7],
    R507:[-6,-6.8], R508:[-3,-12.1], R509:[.2,-6.7,90], R510:[.2,-11.5,90],
    R511:[9,-9.9], R512:[9,-7], C504:[2.5,-6.7,90], C505:[2.5,-11.5,90], C506:[8.3,-12.7],
    C507:[-10,-4.7], C508:[-5,-4.7],
};
const mil = mm => Math.round((4000 + mm / .0254)*100)/100;
const mounts = [[-14,4],[14,4]];
const pieces = await eda.pcb_PrimitiveComponent.getAll();
if (pieces.length !== Object.keys(placement).length || pieces.some(p=>!placement[p.getState_Designator()])) {
    throw Error('PCB 器件和编码器布局不符');
}
const polylines = await eda.pcb_PrimitivePolyline.getAll();
if (polylines.some(p=>p.getState_Net()) || (await eda.pcb_PrimitiveLine.getAll()).some(p=>p.getState_Net())) {
    throw Error('编码器板已有布线');
}
const outline = [mil(-17),mil(-14.5),'L',mil(17),mil(-14.5),mil(17),mil(14.5),mil(-17),mil(14.5),mil(-17),mil(-14.5)];
if (!polylines.some(p=>p.getState_Layer()===11) &&
    !await eda.pcb_PrimitivePolyline.create('',11,eda.pcb_MathPolygon.createPolygon(outline),6,false)) throw Error('板框无法创建');
const padList = await eda.pcb_PrimitivePad.getAll();
for (const [index,[x,y]] of mounts.entries()) {
    const ref = 'MH'+(index+1);
    const drill = Math.round(2.2/.0254*100)/100;
    if (!padList.some(p=>p.getState_PadNumber()===ref) && !await eda.pcb_PrimitivePad.create(12,ref,mil(x),mil(y),0,
        ['ELLIPSE',drill,drill],'',['ROUND',drill],0,0,0,false,0)) throw Error('安装孔无法创建');
}
for (const piece of pieces) {
    const [x,y,rotation=0] = placement[piece.getState_Designator()];
    if (!await eda.pcb_PrimitiveComponent.modify(piece.getState_PrimitiveId(),{x:mil(x),y:mil(y),rotation})) {
        throw Error('布件失败 ' + piece.getState_Designator());
    }
}
await eda.pcb_Document.startCalculatingRatline();
const drc = await eda.pcb_Drc.check(true,false,true);
const initialErrors = drc.filter(g=>g.name!=='Connection Error').map(g=>[g.name,g.count]);
if (initialErrors.length) throw Error('布件 DRC ' + JSON.stringify(initialErrors));
if (!await eda.pcb_Document.save()) throw Error('布局保存失败');
const parts = [];
for (const p of await eda.pcb_PrimitiveComponent.getAll()) {
    const ref = p.getState_Designator();
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(p.getState_PrimitiveId());
    parts.push({ref,pads:pads.map(pin=>[pin.padNumber,pin.x,pin.y,pin.net,pin.rotation,pin.pad,null,pin.layer])});
}
parts.push({ref:'Screw',pads:mounts.map(([x,y],i)=>[String(i+1),mil(x),mil(y),'',0,['OVAL',178,178],null,12])});
return {pcb:id, parts, polylines:[['',6,11,outline]], vias:[]};
