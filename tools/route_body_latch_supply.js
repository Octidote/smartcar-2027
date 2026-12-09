const pcb='df6d071872b34b46';
const b=(await eda.dmt_Board.getAllBoardsInfo()).find(b=>b.pcb?.uuid===pcb);
if(b?.schematic?.uuid!=='fa1a79aa3d493b6b') throw Error('错误工程');
const tab=await eda.dmt_EditorControl.openDocument(pcb);
if(!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('PCB 未打开');
const net='P3V3_IMU', mil=mm=>4000+Math.round(mm/.0254*100)/100;
const n=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1])<.12;
const old=[3976,3344];
const oldVia=(await eda.pcb_PrimitiveVia.getAll()).find(v=>v.getState_Net()===net && n([v.getState_X(),v.getState_Y()],old));
const linked=(await eda.pcb_PrimitivePolyline.getAll()).filter(t=>t.getState_Net()===net)
    .map(t=>({t,path:t.getState_Polygon().getSource(),layer:t.getState_Layer(),width:t.getState_LineWidth()}))
    .filter(i=>n(i.path.slice(0,2),old)||n(i.path.slice(-2),old));
if(!oldVia||linked.length!==4)throw Error('锁存器电源支路已变动');
const viaAt=[mil(-.48),mil(-17.12)];
const added=[], deleted=[];
let removed=false,v;
const rebuild=async()=>{await eda.pcb_PrimitivePour.rebuildAllCopperRegions();await eda.pcb_Document.startCalculatingRatline()};
const ends=drc=>drc.find(g=>g.name==='Connection Error')?.count??0;
const baseline=await eda.pcb_Drc.check(true,false,true);
if(baseline.length!==1||ends(baseline)!==51)throw Error('现有布线基线不符');
try {
  for(const item of linked) {
    if(!await eda.pcb_PrimitivePolyline.delete([item.t]))throw Error('旧走线未移除');
    deleted.push(item);
  }
  removed=await eda.pcb_PrimitiveVia.delete([oldVia]);
  if(!removed)throw Error('旧过孔未移除');
  v=await eda.pcb_PrimitiveVia.create(net,...viaAt,12,24);
  if(!v)throw Error('新过孔未写入');
  for(const i of linked) {
    const other=n(i.path.slice(0,2),old)?i.path.slice(-2):i.path.slice(0,2);
    const ox=(other[0]-4000)*.0254, oy=(other[1]-4000)*.0254;
    let turns;
    if(i.layer===1) turns=oy<-17.2?[[-1.10,-17.43],[-.79,-17.12]]:[[-.83,-16.93],[-.64,-17.12]];
    else turns=ox<0?[[-.70,-16.06],[-.70,-16.90]]:[[2.85,-16.21],[.43,-16.21]];
    const path=[...other,'L',...turns.flatMap(p=>p.map(mil)),...viaAt];
    const track=await eda.pcb_PrimitivePolyline.create(net,i.layer,eda.pcb_MathPolygon.createPolygon(path),i.width,false);
    if(!track)throw Error('新支路未写入');
    added.push(track);
  }
  await rebuild();
  const drc=await eda.pcb_Drc.check(true,false,true);
  if(drc.length!==1||ends(drc)!==51)throw Error(JSON.stringify(drc.filter(g=>g.name!=='Connection Error').flatMap(g=>g.list.flatMap(k=>k.list.map(i=>[i.obj1?.suffix,i.obj2?.suffix,i.explanation?.param])))));
  if(!await eda.pcb_Document.save())throw Error('调整未保存');
  return {paths:added.length,remaining:ends(drc)};
} catch(e) {
  if(added.length)await eda.pcb_PrimitivePolyline.delete(added);
  if(v)await eda.pcb_PrimitiveVia.delete([v]);
  if(removed)await eda.pcb_PrimitiveVia.create(net,...old,12,24);
  for(const i of deleted)await eda.pcb_PrimitivePolyline.create(net,i.layer,eda.pcb_MathPolygon.createPolygon(i.path),i.width,false);
  await rebuild();
  throw e;
}
