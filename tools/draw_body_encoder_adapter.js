// Draw the dual encoder interface in the headless copy of the three-board project.
const title = '壳内双路编码器转接';
const hostPh = __CLI__.args?.hostPh === true;
const base = ['df6d071872b34b46', '2c80224f17b3390c', 'e9be92e510ca103f'];
if (!await eda.dmt_Project.waitForReady()) throw Error('工程未加载完成');
const boards = await eda.dmt_Board.getAllBoardsInfo();
if (!boards) throw Error('无法读取工程板卡');
const extra = boards.filter(b => !base.includes(b.pcb?.uuid));
if (extra.length > 1 || !base.every(id => boards.some(b => b.pcb?.uuid === id))) {
    throw Error('编码器转接板需要三板工程副本');
}
const catalog = {
    xh4:'C144395', host:hostPh?'C158038':'C144400', schmitt:'C50714',
    input:'C21190', weak:'C25819', filter:'C376776', output:'C22962', bypass:'C14663', bulk:'C15849',
};
const lib = await eda.lib_LibrariesList.getSystemLibraryUuid();
const devices = new Map(await Promise.all(Object.entries(catalog).map(async ([type, sku]) => {
    const hit = (await eda.lib_Device.search(sku, lib, undefined, undefined, 10, 1)).find(p => p.supplierId === sku);
    if (!hit?.footprintUuid) throw Error('器件库缺少 ' + sku);
    return [type, {...hit, libraryUuid:hit.libraryUuid || lib}];
})));

const ground = 'GND';
const sensorRail = 'ENC_5V';
const logicRail = 'ENC_3V3';
const part = (type, ref, x, y, nets, nc = []) => ({type, ref, x, y, nets, nc});
const two = (type, ref, x, y, a, b) => part(type, ref, x, y, {1:a, 2:b});
const parts = [
    part('host','J503',180,260,{1:ground,2:sensorRail,3:logicRail,4:'L_A_3V3',5:ground,
        6:'L_B_3V3',7:'R_A_3V3',8:ground,9:'R_B_3V3'},[10]),
    two('bulk','C507',400,305,sensorRail,ground),
    two('bulk','C508',400,235,logicRail,ground),
];
for (const [index, side] of ['L', 'R'].entries()) {
    const x = 550 * index;
    const u = 501 + index;
    const r = 501 + 6 * index;
    const c = 501 + 3 * index;
    const a = side + '_A';
    const b = side + '_B';
    parts.push(
        part('xh4','J'+u,x+110,730,{1:ground,2:sensorRail,3:a+'_RAW',4:b+'_RAW'}),
        part('schmitt','U'+u,x+340,740,{1:a+'_RC',2:ground,3:b+'_RC',4:b+'_BUF',5:logicRail,6:a+'_BUF'}),
        two('bypass','C'+(c+2),x+290,635,logicRail,ground),
        two('input','R'+r,x+105,580,a+'_RAW',a+'_RC'),
        two('input','R'+(r+1),x+105,445,b+'_RAW',b+'_RC'),
        two('weak','R'+(r+2),x+235,580,a+'_RC',ground),
        two('weak','R'+(r+3),x+235,445,b+'_RC',ground),
        two('filter','C'+c,x+365,580,a+'_RC',ground),
        two('filter','C'+(c+1),x+365,445,b+'_RC',ground),
        two('output','R'+(r+4),x+495,580,a+'_BUF',a+'_3V3'),
        two('output','R'+(r+5),x+495,445,b+'_BUF',b+'_3V3'),
    );
}

if (!extra.length && (!await eda.dmt_Board.createBoard() || !await eda.dmt_Project.waitForReady())) throw Error('建板失败');
const board = (await eda.dmt_Board.getAllBoardsInfo()).find(b => !base.includes(b.pcb?.uuid));
if (!board?.pcb?.uuid || !board.schematic?.uuid) throw Error('缺少编码器板文档');
const schematic = await eda.dmt_Schematic.getSchematicInfo(board.schematic.uuid);
if (schematic?.page?.length !== 1) throw Error('编码器板缺少初始原理图页');
const page = schematic.page[0].uuid;
const open = async uuid => {
    const tab = await eda.dmt_EditorControl.openDocument(uuid);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('无法打开 ' + uuid);
};
await open(page);
if ((await eda.sch_PrimitiveComponent.getAll()).some(p => p.getState_Designator())) throw Error('编码器原理图已有器件');

const expected = new Map();
for (const {type, ref, x, y, nets, nc} of parts) {
    const instance = await eda.sch_PrimitiveComponent.create(devices.get(type),x,y,undefined,0,false,true,true);
    const id = instance?.getState_PrimitiveId();
    if (!id || !await eda.sch_PrimitiveComponent.modify(id,{designator:ref,addIntoBom:true,addIntoPcb:true})) {
        throw Error('无法写入 ' + ref);
    }
    const pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(id);
    if (pins.length !== Object.keys(nets).length + nc.length) throw Error('引脚数不符 ' + ref);
    for (const pin of pins) {
        const number = String(pin.pinNumber);
        if (nc.includes(Number(number))) {
            if (!await eda.sch_PrimitivePin.modify(pin,{noConnected:true})) throw Error('无法标记空脚 ' + ref + '-' + number);
            continue;
        }
        const net = nets[number];
        const stub = ['xh4','host','schmitt'].includes(type) ? 50 : 35;
        const offset = {0:[stub,0],90:[0,stub],180:[-stub,0],270:[0,-stub]}[(pin.rotation + 360) % 360];
        if (!net || !offset) throw Error('库引脚不符 ' + ref + '-' + number);
        const wire = await eda.sch_PrimitiveWire.create([pin.x,pin.y,pin.x+offset[0],pin.y+offset[1]],net);
        if (wire?.getState_Net() !== net) throw Error('无法接入 ' + ref + '-' + number);
        if (!expected.has(net)) expected.set(net,[]);
        expected.get(net).push(ref+'-'+number);
    }
}
for (const [x,y,text,size] of [
    [65,791,'温州大学 · 珠走玉盘 · 双路编码器电平转换',17],
    [65,645,'左轮 · J501',14],[615,645,'右轮 · J502',14],
    [65,370,'主控接口 · J503',16],
    [525,310,'3.3 V 与 RT1180 I/O 同源。5 V 为编码器独立供电，不接入 3.3 V。',12],
    [525,265,'每路采用 1 kΩ 串联、220 pF 对地和 47 kΩ 下拉。两路 A/B 同相输出。',12],
    [525,220,'电机端的两根动力线直接去 PCB3。实测确认六芯电机线的针序后，再压接 J501/J502。',12],
]) {
    if (!await eda.sch_PrimitiveText.create(x,y,text,0,'#15405A',null,size,size>=16)) throw Error('无法写入图注');
}
if (!await eda.sch_Document.save() || !(await eda.sch_Document.waitForAllDocsConsistent({timeoutMs:25000}))?.ok) {
    throw Error('原理图保存或同步失败');
}
const file = await eda.sch_ManufactureData.getNetlistFile('encoder-adapter','Protel2');
const actual = new Map([...(await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)]
    .map(m => {
        const [name,...rows] = m[1].trim().split(/[\r\n]+/);
        return [name.trim(),rows.map(row=>row.trim().split(/\s+/)[0]).sort()];
    }));
if (actual.size !== expected.size || [...expected].some(([n,p])=>JSON.stringify(p.sort())!==JSON.stringify(actual.get(n)))) {
    throw Error('网表和设计不符 ' + JSON.stringify([...actual]));
}
const schematicDrc = await eda.sch_Drc.check(true,false,true);
if (schematicDrc.length) throw Error('原理图 DRC ' + JSON.stringify(schematicDrc));
await open(board.pcb.uuid);
if (!await eda.pcb_Document.importChanges(undefined,true)) throw Error('PCB 同步失败');
const placed = await eda.pcb_PrimitiveComponent.getAll();
if (placed.length !== parts.length) throw Error('PCB 器件数不符');
for (const item of placed) {
    const ref = item.getState_Designator();
    const pads = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId());
    const definition = parts.find(part=>part.ref===ref);
    if (!definition || pads.some(pad=>(pad.net || '')!==(definition.nets[pad.padNumber] || ''))) {
        throw Error('PCB 焊盘网络不符 ' + ref);
    }
}
if (!await eda.pcb_Document.save()) throw Error('PCB 保存失败');
await eda.dmt_Board.modifyBoardName(board.name,title);
const saved = (await eda.dmt_Board.getAllBoardsInfo()).find(b=>b.pcb?.uuid===board.pcb.uuid);
if (saved?.name !== title) throw Error('编码器板名回读失败 ' + JSON.stringify(saved));
return {pcb:board.pcb.uuid, schematic:board.schematic.uuid, page, components:placed.length,nets:actual.size,schematicDrc:0};
