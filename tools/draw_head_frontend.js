// Run from Advanced > Run Script in the A3 head receiver sheet of the local EDA project.
(async () => {
    const sheetId = '745895327fd97842';
    const bodySheetId = 'd1d58f71299b72a3';
    const projectName = '珠走玉盘-壳内主板';
    const catalog = {
        diode: ['C3211032', 'VEMD10940F'], amp: ['C5268455', 'TSV771ILT'],
        header: ['C144400', 'B10B-XH-A'], bleed: ['C98220', '10k'],
        bias: ['C105576', '2k'], feedback: ['C95684', '44.2k'],
        adcSeries: ['C112310', '680R'], isolation: ['C107701', '22R'],
        coupling: ['C21122', '22nF'], tuning: ['C85979', '470pF'],
        adcCap: ['C16036', '4.7nF'], bypass: ['C14663', '100nF'],
        bulk: ['C15850', '10uF'],
    };

    try {
        const project = await eda.dmt_Project.getCurrentProjectInfo();
        const pages = await eda.dmt_Schematic.getAllSchematicPagesInfo();
        if (!project.name.endsWith(projectName) || !pages.some(page => page.uuid === bodySheetId) ||
            !pages.some(page => page.uuid === sheetId)) {
            throw Error('工程与图页标识不符。');
        }

        const initialParts = (await eda.sch_PrimitiveComponent.getAll()).filter(c => c.getState_Designator());
        const initialWires = await eda.sch_PrimitiveWire.getAll();
        const seedPoints = new Set(['138,890', '670,895', '135,816', '1510,1062']);
        const onlySeeds = initialParts.length === 4 && initialParts.every(c =>
            seedPoints.has(`${c.getState_X()},${c.getState_Y()}`));
        const desired = [];
        const snap = position => 5 * Math.round(position / 5);
        const add = (kind, ref, x, y, nets, rotation = 0) => desired.push({
            kind, ref, originalX: x, originalY: y, x: snap(x), y: snap(y), nets, rotation,
        });
        const gnd = 'GND';
        const rail = 'V3V3_A';
        const reference = 'REF165';

        for (let channel = 0; channel < 8; channel++) {
            const x = 70 + 780 * (channel % 2);
            const y = 890 - 200 * Math.floor(channel / 2);
            const r = channel * 4 + 1;
            const c = channel * 5 + 1;
            const pd = `PD${channel}`;
            const bp = `BP${channel}`;
            const sum = `SUM${channel}`;
            const out = `OUT${channel}`;
            const adc = `ADC${channel}`;

            // The third photodiode pad is the mechanical reinforcement, intentionally open.
            add('diode', `D${channel + 1}`, x + 68, y, {1: pd, 2: rail});
            add('bleed', `R${r}`, x + 190, y, {1: pd, 2: gnd});
            add('coupling', `C${c + 1}`, x + 315, y, {1: pd, 2: bp});
            add('bias', `R${r + 1}`, x + 440, y, {1: bp, 2: reference});
            add('amp', `U${channel + 1}`, x + 600, y + 5, {1: out, 2: gnd, 3: reference, 4: sum, 5: rail});
            add('tuning', `C${c}`, x + 65, y - 74, {1: bp, 2: sum});
            add('tuning', `C${c + 2}`, x + 190, y - 74, {1: bp, 2: out});
            add('feedback', `R${r + 2}`, x + 315, y - 74, {1: sum, 2: out});
            add('adcSeries', `R${r + 3}`, x + 440, y - 74, {1: out, 2: adc});
            const outputRow = channel >= 6 ? y - 50 : y - 112;
            add('adcCap', `C${c + 3}`, x + 565, outputRow, {1: adc, 2: gnd});
            add('bypass', `C${c + 4}`, x + 692, outputRow, {1: rail, 2: gnd});
        }

        add('bleed', 'R33', 140, 1062, {1: rail, 2: 'REFDIV'});
        add('bleed', 'R34', 260, 1062, {1: 'REFDIV', 2: gnd});
        add('bypass', 'C41', 390, 1062, {1: 'REFDIV', 2: gnd});
        add('amp', 'U9', 545, 1062, {1: 'REFBUF', 2: gnd, 3: 'REFDIV', 4: 'REFBUF', 5: rail});
        add('isolation', 'R35', 695, 1062, {1: 'REFBUF', 2: reference});
        add('bulk', 'C42', 815, 1062, {1: reference, 2: gnd});
        add('bulk', 'C43', 945, 1062, {1: rail, 2: gnd});
        add('bypass', 'C44', 1075, 1062, {1: rail, 2: gnd});
        add('bypass', 'C45', 1205, 1062, {1: reference, 2: gnd});

        const headerNets = {1: rail, 2: gnd};
        for (let channel = 0; channel < 8; channel++) headerNets[channel + 3] = `ADC${channel}`;
        add('header', 'J1', 1510, 1062, headerNets, 90);

        const expectedLayout = new Map(desired.map(part => [part.ref, `${part.x},${part.y}`]));
        const complete = initialParts.length === desired.length && initialParts.every(c =>
            expectedLayout.get(c.getState_Designator()) === `${c.getState_X()},${c.getState_Y()}`);
        if (!complete && (initialWires.length || (initialParts.length && !onlySeeds))) {
            throw Error('当前图页已有其他电路。请切换至头部页。');
        }

        const devices = new Map();
        if (!complete) {
            const lib = await eda.lib_LibrariesList.getSystemLibraryUuid();
            const catalogEntries = await Promise.all(Object.entries(catalog).map(async ([key, [id]]) => {
                const hits = await eda.lib_Device.search(id, lib, undefined, undefined, 10, 1);
                const device = hits.find(result => result.supplierId === id);
                if (!device) throw Error(`所需的立创料号未入库 ${id}`);
                return [key, {...device, libraryUuid: device.libraryUuid || lib}];
            }));
            for (const [key, device] of catalogEntries) devices.set(key, device);
        }
        const connections = new Map();
        for (const part of desired) {
            const {kind, ref, x, y, nets, rotation} = part;
            for (const [number, net] of Object.entries(nets)) {
                if (!connections.has(net)) connections.set(net, []);
                connections.get(net).push(`${ref}-${number}`);
            }
            if (complete) continue;
            const seed = initialParts.find(c => c.getState_X() === part.originalX && c.getState_Y() === part.originalY);
            const placed = seed || await eda.sch_PrimitiveComponent.create(
                devices.get(kind), x, y, undefined, rotation, false, true, true,
            );
            if (!placed) throw Error(`放置 ${ref} 失败`);
            const id = placed.getState_PrimitiveId();
            const name = ref.startsWith('R') ? '={Value}' : devices.get(kind).name;
            await eda.sch_PrimitiveComponent.modify(id, {
                designator: ref, name, x, y, rotation, addIntoBom: true, addIntoPcb: true,
            });
            const refreshed = await eda.sch_PrimitiveComponent.get(id);
            if (refreshed.getState_Designator() !== ref) throw Error(`位号未写入 ${ref}`);
            const pins = await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(id);
            if (kind === 'diode') {
                const mountingPad = pins.find(pin => String(pin.pinNumber) === '3');
                await eda.sch_PrimitivePin.modify(mountingPad, {noConnected: true});
            }
            for (const [number, net] of Object.entries(nets)) {
                const pin = pins.find(pin => String(pin.pinNumber) === number);
                if (!pin) throw Error(`未找到 ${ref}.${number}`);
                const offsets = {0: [35, 0], 90: [0, 20], 180: [-35, 0], 270: [0, -20]};
                const offset = offsets[(pin.rotation + 360) % 360];
                if (!offset) throw Error(`不支持的引脚朝向 ${ref}.${number}`);
                const [dx, dy] = offset;
                const wire = await eda.sch_PrimitiveWire.create([pin.x, pin.y, pin.x + dx, pin.y + dy], net);
                if (!wire || wire.getState_Net() !== net) throw Error(`未连接 ${ref}.${number} 至 ${net}`);
            }
        }

        async function note(x, y, content, size, bold = false) {
            if (!await eda.sch_PrimitiveText.create(x, y, content, 0, '#15405A', null, size, bold)) {
                throw Error(`写入图纸说明失败 ${content}`);
            }
        }
        if (!complete) {
            await note(70, 1140, '珠走玉盘 · 壳外头部 40 kHz 光电接收 · 原理图', 19, true);
            await note(70, 1112, '3.3 V 模拟电源与 1.65 V 缓冲中点  /  J1 输出八路原始波形供头部 ADC', 12);
            for (let channel = 0; channel < 8; channel++) {
                const x = 70 + 780 * (channel % 2);
                const y = 958 - 200 * Math.floor(channel / 2);
                await note(x, y, `CH${channel}  ·  ${channel * 45}°`, 15, true);
            }
            await note(73, 137, '850 nm · VEMD10940F · D1–D8 的 3 脚为加固焊盘，悬空。', 13);
            await note(73, 110, 'J1：1 = 3.3 V 模拟，2 = 地，3–10 = ADC0–ADC7。仅供壳外头部连接。', 13);
            await note(73, 83, '调试基线为每路 160 kS/s。保留壳外 ADC、供电和无线控制板接口。', 13);
            await note(73, 56, 'PCB 布局及实物验证待完成。见仓库头部光电前端说明。', 13);
            if (!await eda.sch_Document.save()) throw Error('头部图页保存失败。');
        }

        const file = await eda.sch_ManufactureData.getNetlistFile('Head_40k', 'Protel2');
        if (!file) throw Error('已保存，仍需复核导出网表。');
        const content = await file.text();
        const netlist = new Map();
        for (const block of content.matchAll(/^[ \t]*\([ \t]*\r?\n([\s\S]*?)^[ \t]*\)[ \t]*\r?$/gm)) {
            const [name, ...pins] = block[1].trim().split(/\r?\n/).map(line => line.trim());
            netlist.set(name, new Set(pins.map(line => line.split(/\s+/)[0])));
        }
        for (const [name, pins] of connections) {
            const nodes = netlist.get(name);
            if (!nodes || nodes.size !== pins.length || pins.some(pin => !nodes.has(pin))) {
                throw Error(`导出网表需复核 ${name} ${JSON.stringify([...(nodes || [])].slice(0, 8))}`);
            }
        }
        eda.sys_MessageBox.showInformationMessage(
            `图纸已保存。${desired.length} 个实际库器件，${connections.size} 个命名网络，每个有线引脚均通过导出网表的核对。`,
            '头部光电接收',
        );
    } catch (error) {
        eda.sys_MessageBox.showInformationMessage(String(error), '头部光电接收');
    }
})();
