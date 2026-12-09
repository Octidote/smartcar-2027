const args = __CLI__.args ?? {};
if (!await eda.dmt_Project.waitForReady()) throw Error('工程还在加载');
const boards = await eda.dmt_Board.getAllBoardsInfo();
if (!boards) throw Error('无法读取工程板卡');
const board = boards.find(b=>b.name==='壳内双路编码器转接');
if (boards.length!==4 || !board?.pcb?.uuid || board.schematic?.page?.length!==1) throw Error('编码器工程结构不符');
const open = async uuid => {
    const tab = await eda.dmt_EditorControl.openDocument(uuid);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('无法打开 ' + uuid);
};
await open(board.schematic.page[0].uuid);
if (args.alignTitles) {
    const titles = new Map([
        ['温州大学 · 珠走玉盘 · 双路编码器电平转换',{y:791,fontSize:17}],
        ['左轮 · J501',{y:645,fontSize:14}], ['右轮 · J502',{y:645,fontSize:14}],
    ]);
    for (const p of await eda.sch_PrimitiveText.getAll()) {
        const property = titles.get(p.getState_Content());
        if (!property) continue;
        if (!await eda.sch_PrimitiveText.modify(p.getState_PrimitiveId(), property)) throw Error('原理图标题对齐失败');
        titles.delete(p.getState_Content());
    }
    if (titles.size || !await eda.sch_Document.save()) throw Error('原理图标题保存失败');
}
if ((await eda.sch_Drc.check(true,false,true)).length) throw Error('编码器原理图 DRC 有异常');
const save = async (path, file) => {
    if (path && (!file || !await eda.sys_FileSystem.saveFileToFileSystem(path,file))) throw Error('无法导出 ' + path);
};
if (args.png) await save(args.png,await eda.sch_ManufactureData.getPngFile('双路编码器转接板',{width:2100}));

const pinList = async ref => {
    const part = (await eda.pcb_PrimitiveComponent.getAll()).find(p=>p.getState_Designator()===ref);
    if (!part) throw Error('接口缺失 ' + ref);
    return (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(part.getState_PrimitiveId()))
        .sort((a,b)=>Number(a.padNumber)-Number(b.padNumber));
};
const pitch = pins => +(Math.hypot(pins[1].x-pins[0].x,pins[1].y-pins[0].y)*.0254).toFixed(2);
const expectedPower = ['PGND','PWM_L','DIR_L','PWM_R','DIR_R','DRV_PWR_GOOD','','','','PGND'];
const expectedHost = ['GND','ENC_5V','ENC_3V3','L_A_3V3','GND','L_B_3V3','R_A_3V3','GND','R_B_3V3',''];
const verifyPins = (pins, nets) => pins.length===nets.length && nets.every((net,i)=>net===(pins[i].net || ''));
for (const one of boards) {
    await open(one.pcb.uuid);
    const errors = await eda.pcb_Drc.check(true,false,true);
    if (errors.length) throw Error('PCB DRC 有异常 ' + one.name);
    if (one.pcb.uuid==='e9be92e510ca103f' && args.hostPh) {
        const pins = await pinList('J402');
        if (!verifyPins(pins,expectedPower) || pitch(pins)!==2.5) throw Error('PCB3 J402 针序或间距不符');
    }
}
await open(board.pcb.uuid);
const mil = mm => Math.round((4000 + mm/.0254)*100)/100;
if (args.addSchool) {
    const added = [];
    try {
        for (const layer of [1,5]) {
            const text = await eda.pcb_PrimitiveString.create(layer,mil(14.55),mil(-6.0),'温州大学','黑体',55,6,
                5,90,false,0,false,false);
            if (!text || text.getState_Layer()!==layer) throw Error('学校标记写入失败');
            added.push(text.getState_PrimitiveId());
        }
        await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
        const errors = await eda.pcb_Drc.check(true,false,true);
        if (errors.length) throw Error('学校标记位置冲突 ' + JSON.stringify(errors.map(e=>[e.name,e.count])));
        if (!await eda.pcb_Document.save()) throw Error('学校标记保存失败');
    } catch (error) {
        if (added.length) await eda.pcb_PrimitiveString.delete(added);
        throw error;
    }
}
const copper = (await eda.pcb_Layer.getStackup()).layers.filter(l=>l.kind==='copper');
if (copper.length!==2) throw Error('编码器板铜层数不符');
const outline = (await eda.pcb_PrimitivePolyline.getAll()).find(p=>p.getState_Layer()===11)?.getState_Polygon().getSource();
if (!outline) throw Error('未找到编码器板框');
const mm = value=>Math.round((value-4000)*.0254*1000)/1000;
const xy = outline.filter(x=>typeof x==='number');
const axis = n => xy.filter((_,i)=>i%2===n).map(mm);
const size = [0,1].map(n=>+((Math.max(...axis(n))-Math.min(...axis(n))).toFixed(3)));
if (size.some((x,i)=>Math.abs(x-[34,29][i])>.01)) throw Error('编码器板框与机械布局不符');
const pieces = await eda.pcb_PrimitiveComponent.getAll();
const connectors = {};
const connectorPitches = {};
for (const p of pieces.filter(p=>p.getState_Designator().startsWith('J'))) {
    const ref = p.getState_Designator();
    connectors[ref] = [mm(p.getState_X()),mm(p.getState_Y()),p.getState_Rotation()];
    const pins = await pinList(ref);
    connectorPitches[ref] = pitch(pins);
    if (ref==='J503' && !verifyPins(pins,expectedHost)) throw Error('PCB4 J503 针序不符');
}
const holes = {};
for (const p of (await eda.pcb_PrimitivePad.getAll()).filter(p=>p.getState_PadNumber().startsWith('MH'))) {
    const hole = p.getState_Hole();
    if (hole?.[0]!=='ROUND' || p.getState_Metallization() || Math.abs(hole[1]*.0254-2.2)>.01) throw Error('编码器孔型不符');
    holes[p.getState_PadNumber()] = [mm(p.getState_X()),mm(p.getState_Y()),+(hole[1]*.0254).toFixed(3)];
}
if (pieces.length!==25 || Object.keys(connectors).length!==3 || Object.keys(holes).length!==2) throw Error('封装或安装孔计数有误');
for (const layer of [1,5]) {
    if (!(await eda.pcb_PrimitiveString.getAll(layer)).some(p=>p.getState_Text()==='温州大学')) throw Error('学校铜标或开窗缺失');
}
if (args.gerber) await save(args.gerber,await eda.pcb_ManufactureData.getGerberFile('encoder-adapter-check'));
if (args.hostPh && (connectorPitches.J503!==2 || connectorPitches.J501!==2.5 || connectorPitches.J502!==2.5)) {
    throw Error('防误插版本引脚间距不符');
}
return {pcb:board.pcb.uuid, size_mm:size, connectors, connector_pitch_mm:connectorPitches,
    mounting_npth_mm:holes, components:pieces.length,
    vias:(await eda.pcb_PrimitiveVia.getAll()).length,copper_layers:copper.length,schematic_drc:0,pcb_drc:0,checked_pcbs:boards.length};
