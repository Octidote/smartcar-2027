// Run only on a disposable copy of the four-board mark-reservation project.
// Strictly match the original PCB2 outline before replacing a single polygon.
const pcbId='2c80224f17b3390c';
const board=(await eda.dmt_Board.getAllBoardsInfo()).find(b=>b.pcb?.uuid===pcbId);
if(board?.schematic?.uuid!=='381c5c2e8a5fc854') throw Error('Wrong schematic');
const tab=await eda.dmt_EditorControl.openDocument(pcbId);
if(!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab) ||
   (await eda.dmt_Pcb.getCurrentPcbInfo())?.uuid!==pcbId) throw Error('Wrong board');
const outline=async()=> (await eda.pcb_PrimitivePolyline.getAll()).filter(t=>t.getState_Layer()===11);
const shape=async()=>{
    const a=await outline();
    if(a.length!==1) throw Error('Expected one contour');
    return a[0].getState_Polygon().getSource();
};
function makeShape(start,slope) {
    const wall=[], half=.69,root=36.73,blend=.65;
    const a=Math.atan(.045), b=Math.atan(slope),turn=Math.asin(half/root);
    const y0=half*Math.cos(turn)+(start-root+half*Math.sin(turn))*Math.tan(a);
    for(let i=0;i<=6;i++) {
        const t=a+(b-a)*i/6;
        wall.push([start+blend*(Math.sin(t)-Math.sin(a)),y0+blend*(Math.cos(a)-Math.cos(t))]);
    }
    const [x,y]=wall.at(-1);
    let lo=x, hi=38;
    for(let i=0;i<40;i++) {
        const mid=(lo+hi)/2;
        if(Math.hypot(mid,y+(mid-x)*slope)>38) hi=mid;
        else lo=mid;
    }
    wall.push([lo,y+(lo-x)*slope]);
    const mouth=Math.atan2(wall.at(-1)[1],lo);
    const section=wall.slice().reverse().map(([u,v])=>[u,-v]);
    for(let i=0;i<=24;i++) {
        const t=-Math.PI/2-turn-(Math.PI-2*turn)*i/24;
        section.push([root+half*Math.cos(t),half*Math.sin(t)]);
    }
    section.push(...wall);
    for(let i=1;i<24;i++) {
        const t=mouth+(Math.PI/4-2*mouth)*i/24;
        section.push([38*Math.cos(t),38*Math.sin(t)]);
    }
    const points=[];
    const coord=u=>4000+Math.round(u/.0254*1000)/1000;
    for(let i=0;i<8;i++) {
        const a=i*Math.PI/4,c=Math.cos(a),s=Math.sin(a);
        for(const [x,y] of section) points.push([coord(x*c-y*s),coord(x*s+y*c)]);
    }
    return [...points[0],'L',...points.slice(1).flat(),...points[0]];
}
function confirmShape(actual,expected) {
    const vertices=path=>{
        if(path.length!==1027 || path[2]!=='L' || path[0]!==path.at(-2) || path[1]!==path.at(-1))
            throw Error('Unexpected outline format');
        const numbers=path.filter(x=>Number.isFinite(x));
        if(numbers.length!==1026)throw Error('Expected 512 straight edges');
        return Array.from({length:512},(_,i)=>[numbers[2*i],numbers[2*i+1]]);
    };
    const old=vertices(actual), next=vertices(expected);
    const same=([x,y],[u,v])=>Math.abs(x-u)<.0011 && Math.abs(y-v)<.0011;
    const start=next.findIndex(p=>same(p,old[0]));
    if(start<0 || ![1,-1].some(dir=>old.every((p,i)=>same(p,next[(start+dir*i+512)%512]))))
        throw Error('Contour mismatch');
}
async function snapshot() {
    const parts=await eda.pcb_PrimitiveComponent.getAll();
    if(parts.length!==129)throw Error('Component count changed');
    const pads=[];
    for (const part of parts) {
        const pins=await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId());
        for(const p of pins) pads.push(JSON.stringify([part.getState_Designator(),p.padNumber,p.x,p.y,p.net,p.layer]));
    }
    const planes=(await eda.pcb_PrimitivePour.getAll()).map(p=>p.getState_Net()+':'+p.getState_Layer()).sort();
    if(planes.join(',')!=='GND:15,GND:2')throw Error('Unexpected pours');
    if(!pads.length)throw Error('No pads');
    return pads.sort();
}
const variant=__CLI__.args?.variant;
if(!['extra','wide'].includes(variant))throw Error('Explicit trial variant required');
const target=variant==='wide'?makeShape(36.85,1.5):makeShape(36.75,2.0);
confirmShape(await shape(),makeShape(36.95,.60));
const before=await snapshot();
const drc=async()=>{
    const errors=await eda.pcb_Drc.check(true,false,true);
    if(!Array.isArray(errors)||errors.length)throw Error('PCB2 DRC '+JSON.stringify(errors).slice(0,950));
};
await drc();
const original=await eda.sys_FileManager.getDocumentSource();
if(!original)throw Error('Cannot take copy');
try {
    if(!await eda.pcb_PrimitivePolyline.delete(await outline()))throw Error('Outline deletion failed');
    if(!await eda.pcb_PrimitivePolyline.create('',11,eda.pcb_MathPolygon.createPolygon(target),5,true))
        throw Error('Outline creation failed');
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    confirmShape(await shape(),target);
    if(JSON.stringify(before)!==JSON.stringify(await snapshot()))throw Error('Pad change');
    await drc();
    if(!await eda.pcb_Document.save())throw Error('Save failed');
    return {pcbId,variant,parts:129,pads:before.length,points:512,planes:[2,15],drc:0};
} catch(error) {
    if(!await eda.sys_FileManager.setDocumentSource(original))throw Error('Discard this trial copy: '+error);
    throw error;
}
