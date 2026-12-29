/* Build only. The offline pages need neither Node nor marked. */
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const { Marked, Renderer } = require('marked');
const dir = path.resolve(__dirname, '..');
const root = 'hardware/PCB/PCB2-单路透光打样/';
const home = '先看这里.html';
const read = file => fs.readFileSync(path.join(dir,file),'utf8').replace(/\r\n/g,'\n');
const esc = s => String(s).replace(/[&<>"']/g,c =>
    ({ '&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&#39;' })[c]);
const x = v => +(64 + v).toFixed(3);
const y = v => +(48 - v).toFixed(3);
const board = JSON.parse(read(root + 'PCB2首件助手.html').match(/const BOARD=(.+);<\/script>/)[1]);
const first = board.parts.filter(p => p.group === 0);
if (first.length !== 4 || board.mounts.length !== 4 || board.outline.length !== 512 ||
    board.revision !== '3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e')
    throw Error('First article changed. Recheck labels and printed guidance.');

function picture() {
    const a = ['<svg xmlns="http://www.w3.org/2000/svg" role="img" aria-label="原版 PCB2 顶视图，右侧高亮 D1、C5、R1，中部 R201" viewBox="0 0 128 96">',
        '<circle cx="64" cy="48" r="43.5" fill="none" stroke="#497165" stroke-width=".2" stroke-dasharray="1 2"/>',
        '<polygon fill="#175349" stroke="#75b4a4" stroke-width=".36" points="' +
        board.outline.map(([u,v]) => x(u) + ',' + y(v)).join(' ') + '"/>'];
    for (const [,u,v,d] of board.mounts) {
        a.push(`<circle cx="${x(u)}" cy="${y(v)}" r="${d/2}" fill="#0f3934" stroke="#79b9a8" stroke-width=".29"/>`);
    }
    for (const p of board.pads) {
        const active = first.some(f => f.ref === p.ref);
        const r = p.shape === 'R' ? 0 : Math.min(p.h,p.w) / 2;
        a.push(`<g transform="translate(${x(p.x)},${y(p.y)}) rotate(${-p.a})">`);
        if (active) a.push('<circle r="2.8" fill="#ffcc7030"/>');
        a.push(`<rect x="${-p.w/2}" y="${-p.h/2}" width="${p.w}" height="${p.h}" rx="${r}" fill="${active ? '#ffd078' : '#80b6a9'}"/>`);
        if (p.drill) a.push(`<circle r="${p.drill/2}" fill="#103b36"/>`);
        a.push('</g>');
    }
    a.push('<g font-family="Consolas,monospace" font-size="4.3" font-weight="bold" fill="#ffdc92">');
    for (const [name,px,py,bend,lx,ly] of [
        ['R201',61,38,36,10,22], ['C5',96,42,109,113,27],
        ['D1',103,48,109,113,48], ['R1',99,52,109,113,67],
    ]) {
        const end = name === 'R201' ? lx + 13 : lx - 1.8;
        a.push(`<path fill="none" stroke="#f7cc7c" stroke-width=".4" d="M${px} ${py}L${bend} ${ly}H${end}"/>`);
        a.push(`<text x="${lx}" y="${ly+1.35}">${name}</text>`);
    }
    a.push('</g></svg>');
    return a.join('');
}
const rows = first.map(p => '<tr>' +
    [p.ref,p.value + ' · ' + p.package,p.sku,p.note].map(s => '<td>' + esc(s) + '</td>').join('') +
    '</tr>').join('');

const basic = [
    ['school','工作记录/温大-报名与借用.md','校内报名与借用','可复制的询问稿、实验室与支持计划'],
    ['first',root+'到货先读.md','到货先读','上电前检查、接法、测点和补焊顺序'],
    [null,root+'原版接线.html','翻面找孔与接线','按板面读针号，断电核对 J201 与各路测点'],
    [null,root+'PCB2首件助手.html','单路首件助手','看焊盘、导入波形、对比 D1 三个角度'],
    [null,'hardware/BOM/PCB2单路与球壳透光核价.html','根据库存核价','改包装数量、现货及运费，导出缺料表'],
    ['range',root+'视野与压灯.md','球外视野与灭灯距离','一颗光电管能测什么，哪些留到整车'],
    [null,root+'球外视野检查.html','单点光源的视野','按板高、后仰角与偏心查 360 个方向'],
    [null,root+'灯面遮挡检查.html','整块灯的遮挡','区分理想发光面和实测出光点'],
    [null,'hardware/结构/过灯侧拍.html','空壳手推量坡度','一段侧面视频，三轮测球心抬升和最陡点'],
    ['path','hardware/结构/过灯侧拍.md','手推取点步骤','怎样放手机、取球心和复核误差'],
    [null,'hardware/结构/过灯侧拍标尺.pdf','过灯标尺 · 三张 A4','横向按实际大小打印，也可照说明手画'],
    [null,root+'压灯距离记录.html','八路齐全后再推灯','使用真实信标，记录失锁和首次灭灯'],
    [null,root+'PCB2首件卡.pdf','首件卡与 1∶1 方位纸','四页 PDF，按 A4 实际大小打印'],
];
const more = [
    ['state','工作记录/12月29日-到货前.md','这一版做到哪里','先借器材，再按原版 PCB2 做一次直射'],
    [null,'hardware/结构/限流与过灯验证.html','PCB3 限流与球体过灯','试算电阻、轮压和遮挡，打印一比一纸样并记录慢推结果'],
    ['cross','hardware/结构/限流与过灯.md','怎么借灯验证','两只电阻的选取条件、前后试片对照和缓坡往返记录'],
    [null,'hardware/结构/电机配重与滚动核对.html','电机、配重与滚动核对','填实重、比含运价，导入侧拍取点并核对轮壳滚动'],
    ['motor','hardware/结构/传动后移试样/电机与配重.md','先借哪只电机','轴端与线束、限流风险、配重试样和过灯力矩'],
    ['guard','firmware/C版失锁与单轮停机.md','等灯还是锁止','查断流、坏帧和单轮停滞的判据及实测边界'],
    ['defense','工作记录/答辩准备/答辩与实测.md','三分钟讲稿与追问','按问题找原始证据，标清仿真和待测项'],
    [null,'工作记录/答辩准备/珠走玉盘设计答辩-实测前.pptx','设计答辩 · PowerPoint','七页演示，含可编辑表格和逐页讲稿'],
    [null,'工作记录/答辩准备/珠走玉盘技术报告-实测前.docx','技术报告 · Word','六页可编辑内部稿，待实测后补数据'],
    [null,'工作记录/答辩准备/实测记录单.pdf','机械与联锁记录单','两张 A4，称重、角度、故障与滑行位置'],
    ['cut','hardware/PCB/断线联锁修订/README.md','C 版联锁与旧版区别','主板、功率板、回读线和原理图。当前不接动力'],
    ['cuttest','hardware/PCB/断线联锁修订/八路实测.md','断线与换向怎么验','C 版空线束、测量通道与记录表'],
    [null,'hardware/PCB/断线联锁修订/C版四板分步缺料.html','C 版四板缺料','对照改版用量和库存，暂不采购'],
    [null,'hardware/PCB/断线联锁修订/C版RT1186接点核对.html','C 版核心板接点','核对 24 路信号和独立回读线'],
    [null,'hardware/PCB/装配间距修订/四板焊点查找.html','A、B、C 三版焊点查找','按实物版本、位号和针号查网络'],
    ['fit','hardware/结构/四板装配复核/README.md','四板装配与线束','拆板顺序、三维间距和 C 版分线表'],
    ['gapB','hardware/PCB/装配间距修订/README.md','B 版装配检查','哪些焊盘和插座发生了移动'],
    [null,'hardware/BOM/四板分步缺料.html','原 A 版缺料对照','已订原版 PCB2 可用，旧主板与驱动板不备货'],
    ['rules','规则解读/README.md','公告与组别答疑','12 月 29 日答疑至第 79 条，头部辅助芯片暂不装'],
    [null,'hardware/结构/装配透视.html','球内外装配透视','免 CAD 旋转、剖视和点选零件'],
    [null,'hardware/结构/磁力与轮压.html','轮子能压住球壳吗','拖动配重，记录重心、分离力与六点接触'],
    [null,'hardware/结构/手推与抓地.html','过缝与起滑对照','偏心过灯看侧向负担，平地查正反向卸载'],
    ['grip','hardware/结构/手推与抓地.md','断电手推怎么量','三处轮位、九对牵引、两档起滑与解释'],
    [null,'hardware/结构/俯拍转向.html','俯拍转向','量球心、车架和头部，和轮程记录对照'],
    ['overhead','hardware/结构/俯拍转向.md','俯拍操作','布置地面标记，导出跟随和里程计表'],
    ['balance','hardware/结构/小磁座试样/README.md','小磁座与称重方法','先试假块，检查吸力和过缝'],
    ['drive14','hardware/结构/传动后移试样/README.md','14° 传动与紧固件','试装图、轮轴方向、螺钉伸入和起停载荷'],
    ['mast','hardware/结构/固定头横梁试样/README.md','固定头装配与检修','穿带、滚珠和干涉检查，先用绝缘假块'],
    ['yaw','firmware/固定头方位复核.md','直装与半档对照','正前、侧向和安装角误差'],
    [null,'hardware/结构/球壳与自由运动.html','球壳与接缝记录','先量样壳，再手推核验相对运动'],
    ['shell','hardware/结构/壳内自由运动.md','球壳与安装说明','检查突出量、滚动接触和过缝'],
    [null,'hardware/结构/PCB2倾角试样/侧拍取点.html','侧拍量后仰角','使用打印标尺和手机侧面照片'],
    ['mfg','hardware/PCB/赛用制板清单.md','正式制板前的清单','审查副本还缺日期和图文码'],
    [null,'hardware/PCB/赛用说明书底稿/index.html','原 A 版图纸存档','旧版图文底稿，不能据此接线或下单'],
    [null,'hardware/PCB/RT1186接点核对.html','原 A、B 版接点存档','只看旧版本，J101-10 已改变'],
    ['swc','firmware/连续变间隔采样.md','头部独立采样','SWC1 先核对 DMA、采样数和时间'],
    [null,'firmware/八路方位记录.html','八路光电头测一圈','看合成回放，八路齐后读入每档的采样记录'],
    ['ring','firmware/连续采样转台.md','单人测角与复核','方位纸、安装角、采集顺序和复算方法'],
    ['clk','firmware/独立测时与校正.md','独立测时与单板校正','八路齐后，先看 J202-7 探头接法'],
    ['srf','firmware/连续采样无线联调.md','连续采样无线联调','SRF1 两端配对、导出和判读'],
    ['bus','firmware/无线总线测量.md','逻辑分析仪对照','核实收发时序与 SWD 记录'],
    ['radio','firmware/无线双端台架.md','固定包无线基线','先验证 10 秒收发和断流'],
    ['shadow','firmware/无线导航观察.md','车身导航输出检查','看内存里的控制结果，保持电机断电'],
    [null,'firmware/无线追灯时间图.html','无线追灯时间图','用合成示例看换向与中断，也能导入双端原始文件'],
    ['watch','firmware/无线追灯全程观察.md','如何记录一整轮','从短导航到末包超时，固定轴判断只写内存'],
    ['bringup','首轮联调.md','后续台架步骤','接线、检查项与复现命令'],
];

const slug = s => s.trim().toLowerCase().replace(/[^\p{L}\p{N}_\s-]/gu,'').replace(/\s+/g,'-');
const fullSkip = file => (/^hardware\/PCB\/[^/]+\.eprj2$/.test(file) &&
    !file.endsWith('四板标识预留试样.eprj2')) || file.endsWith('硅基彼岸-四板首件核对包.zip');
// Keep a downloaded source tree usable without the private build directories.
// Match the printable fixtures shipped in Git, even when generating on a full workstation.
const driveFixtures = new Set([
    ...Object.keys(JSON.parse(read('hardware/结构/传动后移试样/后移复核.json')).reuse),
    '低位配重托架_v1.stl','配重限位块_7mm.stl',
    '后滚珠支架试样/240mm-2mm壁厚/后滚珠调节支架.stl',
    '后滚珠支架试样/后滚珠垫片_1mm.stl','后滚珠支架试样/后滚珠垫片_0.5mm.stl',
    '侧置传动支架试样/624轴承座配合试片.stl','侧置传动支架试样/M3热熔螺母配合试片.stl',
].map(name=>'hardware/结构/'+name));
const localOnly = file => /^firmware\/(body|head)\/build\//.test(file) ||
    (file.endsWith('.stl') && !driveFixtures.has(file) && !/^hardware\/结构\/(PCB2倾角试样|PCB2台架供电夹具|固定头横梁试样|小磁座试样|传动后移试样|四板装配复核)\//.test(file));
const editions = {
    source: ['工程源码', '编译镜像和部分旧模型只在本地完整联调包中提供。审查图纸不可直接下单。'],
    full: ['到货前联调包', '本包包含工程及电脑验证记录。审查图纸不可直接下单。'],
    lite: ['PCB2 首件包', '本包只含首件工具与说明。'],
};
function render(edition) {
    const lite = edition === 'lite';
    const cards = lite ? basic : [...basic,...more];
    const pages = new Map();
    const included = new Set([...cards.map(c => c[1]),root+'PCB2分步备料.csv',
        'hardware/BOM/PCB2单路模拟首焊.csv','test/pcb2-shift.csv',home]);
    const tiles = [];
    for (const [id,file,name,tip] of cards) {
        if (!fs.existsSync(path.join(dir,file))) throw Error('Missing ' + file);
        if (id && (pages.has(file) || [...pages.values()].includes('doc-' + id)))
            throw Error('Duplicate offline document ' + id + ' or file ' + file);
        if (id) pages.set(file,'doc-' + id);
        tiles.push(`<a href="${id ? '#doc-' + id : esc(file)}"><strong>${esc(name)}</strong><small>${esc(tip)}</small></a>`);
    }
    const content = [];
    for (const [file,id] of pages) {
        const renderer = new Renderer();
        const headings = new Set();
        renderer.heading = function({tokens,depth,text}) {
            const base = slug(text) || 'topic';
            let anchor = base;
            let n = 0;
            while (headings.has(anchor)) anchor = base + '-' + ++n;
            headings.add(anchor);
            return `<h${depth} id="h-${esc(anchor)}">${this.parser.parseInline(tokens)}</h${depth}>\n`;
        };
        renderer.html = ({text}) => /^<br\s*\/?>$/i.test(text) ? '<br>' : esc(text);
        renderer.link = function({href,tokens}) {
            const label = this.parser.parseInline(tokens);
            if (/^https?:\/\//i.test(href)) return `<a target="_blank" rel="noreferrer" href="${esc(href)}">${label} ↗</a>`;
            const [rel,hash] = decodeURIComponent(href).split('#');
            const target = rel ? path.posix.join(path.posix.dirname(file),rel) : file;
            if (/^(\.\.|\/)|[:\\]/.test(target) || (lite ? !included.has(target) : fullSkip(target)))
                return `<span class="omitted">${label}（${lite ? '见联调包' : '原工程存档'}）</span>`;
            if (edition === 'source' && localOnly(target))
                return `<span class="omitted">${label}（仅本地完整联调包）</span>`;
            if (target === home) return `<a href="#home">${label}</a>`;
            if (!fs.existsSync(path.join(dir,target))) throw Error(file + ' → ' + target);
            if (target.endsWith('.md') && !pages.has(target)) pages.set(target,'doc-ref' + pages.size);
            const url = pages.has(target) ? '#' + pages.get(target) + (hash ? '/h-' + slug(hash) : '')
                : target + (hash ? '#' + encodeURIComponent(hash) : '');
            return `<a href="${esc(url)}">${label}</a>`;
        };
        renderer.image = function({href,text}) {
            if (/^(https?:|\.\.|\/)/i.test(href) || !/\.(?:png|jpe?g|svg)$/i.test(href)) return esc(text);
            const src = path.posix.join(path.posix.dirname(file),href);
            if (!fs.existsSync(path.join(dir,src)) || lite) return esc(text);
            return `<img loading="lazy" src="${esc(src)}" alt="${esc(text)}">`;
        };
        renderer.table = function(token) {
            return '<div class="scroll">' + Renderer.prototype.table.call(this,token) + '</div>';
        };
        const body = new Marked({renderer}).parse(read(file));
        content.push(`<template id="template-${id}">${body}</template>`);
    }
    let index = read('tools/prearrival.html.in');
    for (const [key,value] of Object.entries({
        ROOT:root, FIGURE:picture(), PARTS:rows, TILES:tiles.join('\n'), PAGES:content.join('\n'),
        DATE:lite ? '2026.12.28' : '2026.12.29',
        VERSION:editions[edition][0], LIMIT:editions[edition][1],
    })) {
        const marker = '@@'+key+'@@';
        if (!index.includes(marker)) throw Error('Template missing '+marker);
        index = index.split(marker).join(value);
    }
    if (index.match(/@@[A-Z]+@@/)) throw Error('Incomplete guide');
    return index;
}

// The packager receives its own guide on stdout. No temporary HTML in the repository.
const args = process.argv.slice(2);
if (args.length === 2 && args[0] === '--emit' && Object.hasOwn(editions,args[1])) {
    process.stdout.write(render(args[1]));
} else if (!args.length || (args.length === 1 && args[0] === '--check')) {
    const value = render('source');
    if (!args.length) fs.writeFileSync(path.join(dir,home),value,'utf8');
    else if (read(home) !== value) throw Error('Stale ' + home);
    console.log(home,Buffer.byteLength(value),'bytes');
} else {
    throw Error('Expected --check or --emit source|lite|full');
}
