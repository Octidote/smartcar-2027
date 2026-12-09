// Draw and check the separately fused dual brushed-motor board in the smartcar project.
const name = '双路电机功率板';
const gnd = 'PGND';
const vm = 'DRV_VM';
const logic = 'DRV_3V3';
const pg = 'DRV_PWR_GOOD';
const fault = 'FAULT_N';
const catalog = {
    bridge: 'C1855818', ldo: 'C181239', reverse: 'C461089', battery: 'C428721', motor: 'C160315',
    interlock: 'C144395', host: 'C144400', inverter: 'C37361', guard: 'C352973', decode: 'C465737',
    tvs: 'C1509120', zener: 'C2103', bulk: 'C53237859', ceramic: 'C105199', bypass: 'C14663',
    pump: 'C21122', filter: 'C100042', sense: 'C22978', pull: 'C98220', weak: 'C25819',
};
const two = (kind, ref, x, y, first, second, rotation = 0) =>
    ({kind, ref, x, y, nets: {1:first, 2:second}, rotation});
const part = (kind, ref, x, y, nets, nc = [], rotation = 0) => ({kind, ref, x, y, nets, nc, rotation});
const powerAndControl = [
    two('battery','J401',135,610,gnd,'DRV_PACK'),
    part('reverse','Q401',290,625,{1:'REV_GATE',2:'DRV_PACK',3:vm}),
    two('zener','D401',290,545,vm,'REV_GATE'),
    two('pull','R401',140,545,'REV_GATE',gnd),
    two('tvs','D402',140,465,vm,gnd),
    two('bulk','C401',290,465,vm,gnd),
    part('ldo','U401',715,595,{1:logic,3:pg,4:gnd,5:vm,8:vm,9:gnd},[2,6,7]),
    two('ceramic','C402',485,555,vm,gnd),
    two('ceramic','C403',950,555,logic,gnd),
    two('pull','R402',495,475,logic,pg),
    two('weak','R403',730,475,pg,gnd),
    two('bypass','C404',950,475,logic,gnd),
    part('host','J402',135,300,{1:gnd,2:'PWM_L',3:'DIR_L',4:'PWM_R',5:'DIR_R',6:pg,10:gnd},[7,8,9],90),
    part('interlock','J403',135,155,{1:gnd,2:'PERMIT_L',3:'PERMIT_R',4:fault}),
    part('inverter','U402',365,315,{1:'DIR_L',2:gnd,3:'DIR_R',4:'DIR_R_N',5:logic,6:'DIR_L_N'}),
    part('decode','U403',630,300,{
        1:'PWM_L', 2:'DIR_L_N', 3:'IN1_L', 4:'PWM_L', 5:'DIR_L', 6:'IN2_L', 7:gnd,
        8:'IN1_R', 9:'PWM_R', 10:'DIR_R_N', 11:'IN2_R', 12:'PWM_R', 13:'DIR_R', 14:logic,
    }),
    part('guard','U404',940,305,{
        1:'PERMIT_L',2:pg,3:'SLEEP_R_N',4:gnd,5:'PERMIT_R',6:pg,7:'SLEEP_L_N',8:logic,
    }),
    two('bypass','C405',365,220,logic,gnd),
    two('bypass','C406',630,220,logic,gnd),
    two('bypass','C407',940,220,logic,gnd),
    two('pull','R404',355,405,'PWM_L',gnd),
    two('pull','R405',520,405,'DIR_L',gnd),
    two('pull','R406',700,405,'PWM_R',gnd),
    two('pull','R407',895,405,'DIR_R',gnd),
];

const bridgeParts = [];
for (const [index, side, x] of [[0,'L',290],[1,'R',830]]) {
    const number = 405 + index;
    const c = 408 + 5 * index;
    const r = 408 + 2 * index;
    bridgeParts.push(
        part('bridge','U'+number,x,540,{
            1:'IN1_'+side,2:'IN2_'+side,3:'SLEEP_'+side+'_N',4:fault,5:logic,6:'ISENSE_'+side,
            8:'MOTOR1_'+side,9:gnd,10:'MOTOR2_'+side,11:vm,12:'VCP_'+side,13:'CPH_'+side,14:'CPL_'+side,
            15:gnd,16:logic,17:gnd,
        },[7]),
        two('motor','J'+(404+index),x+135,670,'MOTOR1_'+side,'MOTOR2_'+side),
        two('ceramic','C'+c,x-140,360,vm,gnd),
        two('bypass','C'+(c+1),x+20,360,vm,gnd),
        two('bypass','C'+(c+2),x-140,285,'VCP_'+side,vm),
        two('pump','C'+(c+3),x+20,285,'CPH_'+side,'CPL_'+side),
        {...two('filter','C'+(c+4),x+20,235,'ISENSE_'+side,gnd),optional:true},
        two('sense','R'+r,x-140,235,'ISENSE_'+side,gnd),
        two('pull','R'+(r+1),x+155,235,'SLEEP_'+side+'_N',gnd),
    );
}
bridgeParts.push(part('interlock','J406',285,75,{1:gnd,2:'ISENSE_L',3:'ISENSE_R',4:gnd}));
const pages = [
    {name:'母线与驱动逻辑', parts:powerAndControl, notes:[
        [70,775,'珠走玉盘 · 双路有刷电机功率板',18],
        [70,740,'3S 动力支路须经过线束保险。J401-2 为正极，J401-1 为回流地。',11],
        [70,705,'电池反接保护与母线储能',14],
        [465,705,'本地 3.3 V 与电源就绪',14],
        [70,390,'主控指令、独立许可与故障线',14],
        [70,35,'J403 按 PCB1 J104 针序直连。PG 与硬件许可同时为高，驱动才会唤醒。',10],
    ]},
    {name:'左右 H 桥',parts:bridgeParts,notes:[
        [70,775,'珠走玉盘 · 左右有刷电机 H 桥',18],
        [70,741,'左轮 · U405',14], [605,741,'右轮 · U406',14],
        [70,412,'母线、充电泵与限流',14], [605,412,'母线、充电泵与限流',14],
        [70,174,'J406 仅作电流测量。VREF 取本地 3.3 V，限流初值约 2.20 A。',10],
        [70,145,'C412、C417 首件留空。IMODE 悬空，硬件关断或双输入低时桥臂为高阻态。',10],
    ]},
];

const boards = await eda.dmt_Board.getAllBoardsInfo();
const baseIds = ['df6d071872b34b46','2c80224f17b3390c'];
if (!baseIds.every(id => boards.some(board => board.pcb?.uuid === id))) throw Error('工程不匹配');
const extras = boards.filter(board => !baseIds.includes(board.pcb?.uuid));
if (extras.length > 1 || extras.some(board => board.name !== 'Board2' && board.name !== name)) {
    throw Error('已存在其他板卡');
}
const library = await eda.lib_LibrariesList.getSystemLibraryUuid();
const devices = new Map(await Promise.all(Object.entries(catalog).map(async ([kind, sku]) => {
    const hit = (await eda.lib_Device.search(sku,library,undefined,undefined,10,1)).find(item => item.supplierId === sku);
    if (!hit?.footprintUuid) throw Error('未找到器件及封装 ' + sku);
    return [kind,{...hit,libraryUuid:hit.libraryUuid || library}];
})));

if (!extras.length && !await eda.dmt_Board.createBoard()) throw Error('无法创建双路功率板');
let board;
for (let attempt=0; attempt<20; ++attempt) {
    board = (await eda.dmt_Board.getAllBoardsInfo()).find(board => board.pcb?.uuid &&
        !baseIds.includes(board.pcb.uuid) && board.schematic?.uuid);
    if (board) break;
    await new Promise(resolve=>setTimeout(resolve,200));
}
if (!board?.pcb?.uuid || !board.schematic?.uuid) throw Error('新板缺少关联文档');
const schematicId = board.schematic.uuid;
const info = await eda.dmt_Schematic.getSchematicInfo(schematicId);
if (info?.page?.length !== 1) throw Error('新原理图缺少初始页');
const other = await eda.dmt_Schematic.createSchematicPage(schematicId);
if (!other || !await eda.dmt_Project.waitForReady()) throw Error('无法添加驱动图页');

async function open(id) {
    const tab = await eda.dmt_EditorControl.openDocument(id);
    if (!tab || !await eda.dmt_EditorControl.waitForDocumentReady(tab)) throw Error('文档未就绪 ' + id);
}

const expected = new Map();
const pageIds = [info.page[0].uuid,other];
for (const [index, page] of pages.entries()) {
    const id = pageIds[index];
    if (!await eda.dmt_Schematic.modifySchematicPageName(id,page.name)) throw Error('图页改名失败 ' + page.name);
    await open(id);
    if ((await eda.sch_PrimitiveComponent.getAll()).some(item=>item.getState_Designator())) {
        throw Error('功率板已有原理图器件 ' + page.name);
    }
    for (const item of page.parts) {
        const instance = await eda.sch_PrimitiveComponent.create(
            devices.get(item.kind),item.x,item.y,undefined,item.rotation ?? 0,false,true,true);
        if (!instance) throw Error('无法放置 ' + item.ref);
        const id = instance.getState_PrimitiveId();
        const modified = await eda.sch_PrimitiveComponent.modify(id,{
            designator:item.ref, addIntoBom:!item.optional, addIntoPcb:true,
        });
        if (!modified) throw Error('无法写入 ' + item.ref);
        const pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(id);
        const pinSet = new Set(pins.map(pin=>String(pin.pinNumber)));
        if (pinSet.size !== Object.keys(item.nets).length + (item.nc?.length ?? 0) ||
            Object.keys(item.nets).some(pin=>!pinSet.has(pin))) throw Error('库引脚和设计不符 ' + item.ref);
        for (const pin of pins) {
            const number = String(pin.pinNumber);
            if (item.nc?.includes(Number(number))) {
                if (!await eda.sch_PrimitivePin.modify(pin,{noConnected:true})) throw Error('无法标记空脚 ' + item.ref + '-' + number);
                continue;
            }
            const net = item.nets[number];
            const length = /^(J|U|Q)/.test(item.ref) ? 60 : 40;
            const offset = {0:[length,0],90:[0,35],180:[-length,0],270:[0,-35]}[(pin.rotation + 360) % 360];
            if (!offset || !net) throw Error('无法识别 ' + item.ref + '-' + number);
            const line = [pin.x,pin.y,pin.x+offset[0],pin.y+offset[1]];
            const wire = await eda.sch_PrimitiveWire.create(line,net);
            if (!wire || wire.getState_Net() !== net) throw Error('无法接入 ' + item.ref + '-' + number);
            if (!expected.has(net)) expected.set(net,[]);
            expected.get(net).push(item.ref+'-'+number);
        }
    }
    for (const [x,y,text,size] of page.notes) {
        if (!await eda.sch_PrimitiveText.create(x,y,text,0,'#15405A',null,size,size>=14)) throw Error('图注保存失败');
    }
    if (!await eda.sch_Document.save()) throw Error('原理图保存失败 ' + page.name);
}
if (!(await eda.sch_Document.waitForAllDocsConsistent({timeoutMs:25000}))?.ok) throw Error('原理图未同步');
const file = await eda.sch_ManufactureData.getNetlistFile('dual-brushed-drive','Protel2');
const netlist = new Map([...(await file.text()).matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)]
    .map(match => {
        const [name, ...rows] = match[1].trim().split(/[\r\n]+/);
        return [name.trim(), rows.map(row=>row.trim().split(/\s+/)[0]).sort()];
    }));
if (expected.size !== netlist.size || [...expected].some(([net, pins]) =>
    JSON.stringify(pins.sort()) !== JSON.stringify(netlist.get(net)))) {
    throw Error('网表不符 '+JSON.stringify([...expected].filter(([net,pins]) =>
        JSON.stringify(pins) !== JSON.stringify(netlist.get(net))).map(([net,pins])=>[net,pins,netlist.get(net)])));
}
const drc = await eda.sch_Drc.check(true,false,true);
if (drc.length) throw Error('原理图 DRC ' + JSON.stringify(drc));
await open(board.pcb.uuid);
if (!await eda.pcb_Document.importChanges(undefined,true)) throw Error('功率 PCB 导入失败');
const placed = await eda.pcb_PrimitiveComponent.getAll();
const actual = new Map();
for (const item of placed) {
    for (const pad of await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(item.getState_PrimitiveId())) {
        if (pad.net) actual.set(item.getState_Designator()+'-'+pad.padNumber,pad.net);
    }
}
const pinCount = [...expected.values()].reduce((a,b)=>a+b.length,0);
if (placed.length !== powerAndControl.length + bridgeParts.length ||
    [...expected].some(([net,pins])=>pins.some(pin=>actual.get(pin)!==net)) || actual.size !== pinCount) {
    throw Error('功率 PCB 引脚或器件导入不完整');
}
if (!await eda.pcb_Document.save()) throw Error('功率 PCB 保存失败');
if (board.name !== name) await eda.dmt_Board.modifyBoardName(board.name,name);
return {schematicId, pcbId:board.pcb.uuid, pageIds, components:placed.length, pins:pinCount,
    nets:expected.size, schematicDrc:0};
