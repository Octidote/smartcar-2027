const {plan} = __CLI__.args ?? {};
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(b=>b.name==='壳内双路编码器转接');
if (!plan?.tracks?.length || board?.pcb?.uuid !== plan.pcb) throw Error('编码器布线方案与当前 PCB 不符');
const tab = await eda.dmt_EditorControl.openDocument(plan.pcb);
if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('编码器 PCB 未打开');
if ((await eda.pcb_PrimitivePolyline.getAll()).some(p=>p.getState_Net()) ||
    (await eda.pcb_PrimitiveVia.getAll()).length || (await eda.pcb_PrimitivePour.getAll()).length) {
    throw Error('编码器 PCB 已有布线或覆铜');
}
const pads = new Map();
for (const part of await eda.pcb_PrimitiveComponent.getAll()) {
    for (const pin of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId())) {
        pads.set(`${part.getState_Designator()}.${pin.padNumber}`,pin);
    }
}
for (const [ref,net,x,y] of plan.anchors) {
    const pin = pads.get(ref);
    if (pin?.net !== net || Math.hypot(pin.x-x,pin.y-y) > .08) throw Error('PCB 焊盘偏移或网络变动 ' + ref);
}
const traces = [], vias = [], pours = [];
try {
    for (const [net,x,y,drill,diameter] of plan.vias) {
        const p = await eda.pcb_PrimitiveVia.create(net,x,y,drill,diameter);
        if (!p) throw Error('无法写入过孔 ' + net);
        vias.push(p.getState_PrimitiveId());
    }
    for (const [net,layer,width,points] of plan.tracks) {
        const geometry = eda.pcb_MathPolygon.createPolygon([...points[0],'L',...points.slice(1).flat()]);
        const p = await eda.pcb_PrimitivePolyline.create(net,layer,geometry,width,false);
        if (!p) throw Error('无法写入走线 ' + net);
        traces.push(p.getState_PrimitiveId());
    }
    const mil = mm => Math.round((4000 + mm/.0254)*100)/100;
    const ground = eda.pcb_MathPolygon.createPolygon([
        mil(-16.55),mil(-14.05),'L',mil(16.55),mil(-14.05),mil(16.55),mil(14.05),
        mil(-16.55),mil(14.05),mil(-16.55),mil(-14.05),
    ]);
    for (const layer of [2,1]) {
        const pour = await eda.pcb_PrimitivePour.create('GND',layer,ground,'solid',false,
            layer===2?'ENC_GND_BOTTOM':'ENC_GND_TOP',0,8,false);
        if (!pour) throw Error('无法写入地铜');
        pours.push(pour.getState_PrimitiveId());
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    await eda.pcb_Document.startCalculatingRatline();
    const errors = await eda.pcb_Drc.check(true,false,true);
    if (errors.length) {
        const sample = errors.flatMap(g=>g.list.flatMap(s=>s.list.map(p=>[g.name,s.name,p.obj1,p.obj2,p.explanation])));
        throw Error('布线 DRC ' + JSON.stringify({counts:errors.map(g=>[g.name,g.count]),sample:sample.slice(0,10)}));
    }
    if (!await eda.pcb_Document.save()) throw Error('编码器布线保存失败');
    return {pcb:plan.pcb, traces:traces.length, vias:vias.length, pours:pours.length, drc:0};
} catch (error) {
    if (pours.length) await eda.pcb_PrimitivePour.delete(pours);
    if (traces.length) await eda.pcb_PrimitivePolyline.delete(traces);
    if (vias.length) await eda.pcb_PrimitiveVia.delete(vias);
    throw error;
}
