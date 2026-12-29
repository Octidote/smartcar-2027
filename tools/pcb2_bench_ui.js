(() => {
  'use strict';
  const $=id=>document.getElementById(id);
  const all=q=>Array.from(document.querySelectorAll(q));
  const api=PCB2Bench, fmt=(v,n=1)=>Number.isFinite(v)?v.toFixed(n):'—';
  const pct=v=>fmt(v*100)+'%';
  const board=BOARD, byName=Object.fromEntries(board.pads.map(p=>[p.ref+'_'+p.pin,p]));
  const dims={
    diameter:['外径',240],wall:['壁厚',2],center:['球心高度',120],height:['光窗高度',266.9062],
    offset:['板心偏移',0],lamp:['发光点高',15],distance:['水平距离',300],error:['误差余量',5]
  };
  const sideFields=['sideRadius','sideDrop'];
  const fields=['kind','channel','sample','frequency','supply','floor','mode',...Object.keys(dims)];
  const instructions=[
    '检查板径约 76 mm、四个安装孔、八个侧窗，确认 D1 光窗朝外、无锡桥。',
    '断电测 J201-2 和 J1-2 连通，J1-1 与地无持续短路，J201-1 经 R201 到 J1-1 连通。',
    '断电测 D1-1 到 R1 上端连通、D1-2 到 J1-1 连通，R1 下端接地。',
    '确认电源输出关闭，独立限流稳压电源设为 3.3 V。先确认共地安全，再接探头地线到 J1-2。'
  ];
  const stageInfo=[
    ['只试一片 · 4 件','此批全部插座留空。J201 用固定绝缘线或夹具。U1、U9、C2 暂空。'],
    ['补参考源 · 新增 9 件','完成 A 后再焊。先测 C42 左端 REF165，检查偏置和纹波。'],
    ['补放大器 · 新增 8 件','完成 B 并确认基准后再焊。此时可用 J1-3 测 ADC0。'],
    ['J201 不装座 · 0 件','座体会碰到 R201 的焊盘和 J203。只查看两孔位置，断电固定测试线。']
  ];
  let group=0, ref='D1', pin=2, zoom=false;
  let rows=Array.from({length:3},()=>({details:{}}));
  let done=new Set(), dirty=false, busy=false;
  const rec=PCB2Records;
  let sources=new Map();
  const key=()=>ref+'_'+pin;
  const mk=(tag,text,cls)=>{const e=document.createElement(tag);if(text!==undefined)e.textContent=text;
    if(cls)e.className=cls;return e;};
  function dirtyNow(){
    dirty=true;
    $('saveInfo').textContent='有未保存的更改。换组或离开前请保存进度 JSON。';
    $('resultInfo').textContent='当前更改只保存在本页。';
  }
  function cfg(){
    const a=Object.fromEntries(fields.map(k=>[k,$(k).value]));
    if(a.kind==='side')for(const k of sideFields)a[k]=$(k).value;
    return {...a,seam:!['bare','side'].includes(a.kind)&&$('seam').checked,checked:$('checked').checked,measured:$('measured').checked};
  }
  const used=()=>rows.some(r=>api.allKeys.some(k=>String(r[k]??'').trim()!==''));
  const currentKeys=()=>api.rowsFor(cfg().seam,cfg().kind);
  const palette=['#017768','#276399','#6947aa','#008678'];
  function partList(){
    all('[data-stage]').forEach(b=>b.setAttribute('aria-pressed',String(+b.dataset.stage===group)));
    $('stageIntro').textContent=stageInfo[group][0];$('stageNote').textContent=stageInfo[group][1];
    $('parts').replaceChildren();
    const parts=board.parts.filter(p=>p.group===group);
    for (const item of parts) {
      const div=mk('div',undefined,'part'+(item.ref===ref?' selected':''));
      const btn=mk('button');
      btn.append(mk('strong',item.ref),mk('b',group===3?'只接线':item.value),mk('span',group===3?'此批不买插座':item.package+' · '+item.sku));
      btn.onclick=()=>focus(item.ref+(item.ref==='D1'?'_2':'_1'));
      const box=mk('input');box.type='checkbox';box.checked=done.has(item.ref);box.setAttribute('aria-label',item.ref+' 已焊好');
      box.onchange=()=>{if(box.checked)done.add(item.ref);else done.delete(item.ref);progress();dirtyNow();};
      div.append(btn);if (group!==3) div.append(box);$('parts').append(div);
    }
    function progress(){$('progress').textContent=group===3?'接线参考 · 不计入焊件':'本组已焊 '+parts.filter(p=>done.has(p.ref)).length+' / '+parts.length;}
    progress();
  }
  function focus(k){
    const p=byName[k];ref=p.ref;pin=p.pin;zoom=true;renderBoard();
  }
  function renderBoard(){
    partList();
    const el=$('board'), target=byName[key()];
    const picked=board.pads.filter(p=>p.ref===ref).sort((a,b)=>a.pin-b.pin);
    const item=board.parts.find(p=>p.ref===ref);
    $('focusTitle').textContent=ref+'　'+(ref==='J201'?'留空接线':item?item.value:'测量排孔')+
      (item&&item.group!==group?'　/ '+board.stages[item.group]:'');
    $('focusNote').textContent=board.notes[ref]||'按位号和规格装配。'+item.package+'　'+item.sku;
    $('pins').replaceChildren(...picked.map(p=>{
      const btn=mk('button',p.pin+' '+(p.ref==='D1'&&p.pin===3?'仅固定':p.net));
      btn.setAttribute('aria-pressed',String(p.pin===pin));
      btn.onclick=()=>focus(p.ref+'_'+p.pin);
      return btn;
    }));
    $('position').textContent='相对板心　X '+fmt(target.x,2)+'　Y '+fmt(target.y,2)+' mm　·　右正，上正';
    $('full').setAttribute('aria-pressed',String(!zoom));$('zoom').setAttribute('aria-pressed',String(zoom));
    const w=zoom?(ref==='J1'?35:15.5):102, h=w/1.23;
    const cx=zoom?target.x:0,cy=zoom?-(ref==='J1'?1.5:target.y):0;
    el.setAttribute('viewBox',[cx-w/2,cy-h/2,w,h].join(' '));
    const scale=w/102;
    let s='<polygon points="'+board.outline.map(([x,y])=>x+','+(-y)).join(' ')+'" fill="#fbfdfb" stroke="#688f83" stroke-width="'+(.22*scale)+'"/>';
    for(const [,x,y,d] of board.mounts) s+='<circle cx="'+x+'" cy="'+(-y)+'" r="'+d/2+'" fill="#d6e5de" stroke="#62877e" stroke-width="'+(.14*scale)+'"/>';
    const subset=new Set(board.parts.filter(p=>p.group===group).map(p=>p.ref));
    for (const p of board.pads) {
      const focusPin=p.ref===ref&&p.pin===pin;
      const fill=focusPin?'#b84327':p.ref===ref?'#dc8a37':subset.has(p.ref)?palette[0]:
         p.ref==='J201'||(p.ref==='J1'&&p.pin<=3)?'#3863ae':'#bacbc6';
      s+='<g transform="translate('+p.x+' '+(-p.y)+') rotate('+(-p.a)+')" fill="'+fill+'">'+
        '<rect x="'+(-p.w/2)+'" y="'+(-p.h/2)+'" width="'+p.w+'" height="'+p.h+'" rx="'+
        (p.shape==='R'?0:Math.min(p.w,p.h)/2)+'"/>'+
        (p.drill?'<circle r="'+p.drill/2+'" fill="white"/>':'')+'</g>';
    }
    const ring=Math.max(target.h,target.w)/2+(zoom?.20:1.15);
    s+='<circle cx="'+target.x+'" cy="'+(-target.y)+'" r="'+ring+'" fill="none" stroke="#b84327" stroke-width="'+(.46*scale)+'"/>';
    const label=(x,y,t,fg,anchor='middle',sz=3.0)=>'<text x="'+x+'" y="'+y+'" text-anchor="'+anchor+'" fill="'+fg+
      '" font-size="'+sz*scale+'" font-weight="700" stroke="#fbfdfb" stroke-width="'+.7*scale+'" paint-order="stroke">'+t+'</text>';
    if (zoom) {
      for(const p of picked) {
        if(p.ref==='J1'||p.ref==='J201'){
          const right=p.ref==='J1'||p.pin===1;
          s+=label(p.x+(right?1.42:-1.42),-p.y+.96*scale,p.pin+' '+p.net,p.pin===pin?'#a53624':'#224948',right?'start':'end',3.05);
        }else s+=label(p.x,-p.y+1.04*scale,p.pin,p.pin===pin?'#a53624':'#224948','middle',3.4);
      }
      const t=target.ref+'-'+target.pin+'  '+(target.ref==='D1'&&target.pin===3?'固定脚':target.net);
      s+=label(cx-w*.46,cy-h*.42,t,'#a53624','start',3.6);
      if(['D1','R1','C5'].includes(ref)) s+=label(cx+w*.46,cy+h*.45,'板外 →','#24524a','end',2.9);
    } else {
      const callouts=[['D1_2',44,-6,'D1'],['R1_1',43,10,'R1'],['C5_1',41,-16,'C5'],
        ['R201_1',-26,-32,'R201'],['J1_2',33,28,'J1'],['J201_1',16,-35,'J201']];
      if(!callouts.some(i=>byName[i[0]].ref===ref))callouts.push([key(),-37,24,ref]);
      for (const [k,X,Y,t] of callouts){
        const p=byName[k],a=p.ref===ref?'#b84327':'#244c46';
        s+='<path d="M'+p.x+' '+(-p.y)+' L'+X+' '+Y+'" stroke="'+a+'" stroke-width=".26" fill="none"/>';
        s+=label(X,Y+.92,t,a,'middle',3.2);
      }
    }
    el.innerHTML=s;
  }

  function setup(){
    for(const [k,[text,value]] of Object.entries(dims)){
      const label=mk('label',text),i=mk('input');i.id=k;i.inputMode='decimal';i.className='setting';i.value=value;
      label.append(i);$('dimensions').append(label);
    }
    instructions.forEach((t,index)=>{
      const l=mk('label',undefined,'tick'), c=mk('input');c.type='checkbox';c.id='check'+index;c.onchange=dirtyNow;
      l.append(c,mk('span',t));$('checks').append(l);
    });
    all('[data-stage]').forEach(b=>b.onclick=()=>{
      group=+b.dataset.stage;ref=['D1','U9','U1','J201'][group];pin=ref==='D1'?2:1;zoom=false;renderBoard();
    });
    all('[data-focus]').forEach(b=>b.onclick=()=>focus(b.dataset.focus));
    $('full').onclick=()=>{zoom=false;renderBoard();};$('zoom').onclick=()=>{zoom=true;renderBoard();};
    $('revision').textContent='本地核对件 SHA-256 前 16 位 '+board.revision.slice(0,16)+'　·　已对照 '+board.checked+' 个焊盘和 '+board.outline.length+' 个板框顶点。收货以实物复核。';
    all('[data-d]').forEach(b=>b.onclick=()=>{$('distance').value=b.dataset.d;settingsChanged();});
  }
  function drawRay(g){
    const low=Math.min(-g.R,g.P[0],g.S[0]), high=Math.max(g.R,g.P[0],g.S[0]);
    const top=Math.max(g.H+g.R,g.P[1],g.S[1]);
    const scale=Math.min(450/(high-low),234/top);
    const x=v=>52+(450-(high-low)*scale)/2+(v-low)*scale, y=v=>274-v*scale;
    const p=(v)=>x(v[0])+','+y(v[1]);
    const C=[0,g.H], col=g.code==='cross'?'#036859':g.code==='bypass'?'#2f529f':'#a85a13';
    const circle=(pt,r,fill,stroke)=>'<circle cx="'+x(pt[0])+'" cy="'+y(pt[1])+'" r="'+r+'" fill="'+fill+'" stroke="'+stroke+'"/>';
    const text=(X,Y,t,c,a)=>'<text x="'+X+'" y="'+Y+'" text-anchor="'+(a||'middle')+'" font-size="14" font-weight="700" fill="'+c+'">'+t+'</text>';
    let s='<path d="M18 274H522" stroke="#86a29a" stroke-width="1.5"/>';
    s+=circle(C,g.R*scale,'#b7d6cb','#4b8878')+circle(C,g.inner*scale,'#fcfdfc','#83afa2');
    s+='<path d="M'+p(C)+' L'+p(g.near)+' M'+p(C)+' V274 M'+p(g.S)+' V274" fill="none" stroke="#688d87" stroke-dasharray="5 3"/>';
    s+=circle(C,3,'#496c68','none')+text(x(0)-8,y(g.H)+4,'球心','#536f6a','end');
    s+='<path d="M'+p(g.P)+' L'+p(g.S)+'" fill="none" stroke="'+col+'" stroke-width="2.6"/>';
    s+=circle(g.P,4.2,'#124b73','white')+circle(g.S,5.3,'#b54628','white');
    s+=text(x(g.P[0]),y(g.P[1])-10,'D1','#124b73')+text(x(g.S[0]),y(g.S[1])-14,'发光点','#9f401d');
    if(g.code==='cross')g.spots.forEach((v,i)=>{s+=circle(v,4.2,col,'white')+text(x(v[0])+9,y(v[1])-4,i?'出':'入',col,'start');});
    s+='<path d="M'+x(0)+' 281v9m0 -4H'+x(g.S[0])+'m0 -5v9" stroke="#496c68" fill="none"/>';
    s+=text((x(0)+x(g.S[0]))/2,306,'水平 '+fmt(g.S[0])+' mm','#395851');
    $('ray').setAttribute('viewBox','0 0 540 321');$('ray').innerHTML=s;
  }
  function renderGeometry(c){
    const sphere=c.kind==='sphere',side=c.kind==='side';
    $('sidePair').hidden=!side;
    $('sphere').hidden=!sphere;$('side').hidden=!side;$('seamWrap').hidden=c.kind==='bare'||side;
    $('checkText').textContent=(side?'已按规定移动光源并回位，板与探头未动，':'已固定灯与板，')+
      '确认测点、载频、探头倍率及量程一致，供电稳定、无削顶，挡光有效。';
    if(side){
      $('method').textContent='撤去球壳。板面水平，D1 朝右。灯从 0° 移到 +45°、−45°，再回到 0°。每次让同一光源对准板心，保持电流、量程和高度差不变。';
      $('measureText').textContent='已量取板心到发光点的水平距离和高度差，核对三处灯位、光轴和支架遮挡。';
      const text=$('sideText');
      try{
        const g=api.sideLayout(c,board.window[1]);
        text.className='box mt';
        text.replaceChildren(mk('b','发光点位置　右为 X，上为 Y，单位 mm'),
          mk('p','0°　('+fmt(g.radius)+', 0)　到 D1 约 '+fmt(g.front)+' mm，偏离光轴 '+fmt(g.frontAngle)+'°。'),
          mk('p','+45°　('+fmt(g.x)+', +'+fmt(g.y)+')　−45°　('+fmt(g.x)+', −'+fmt(g.y)+')'),
          mk('p','两侧到 D1 各约 '+fmt(g.side)+' mm，偏离光轴 '+fmt(g.sideAngle)+'°。'));
      }catch(e){text.className='notice mt';text.textContent=e.message;}
      return null;
    }
    $('method').textContent=sphere?'先用 300 mm 查壳外直射，再用 150 mm 查穿壳杂光。示例只作定位，用实测值复核。穿壳弱无需换壳。':
      c.kind==='sheet'?'用固定支架让材料片截住直射光。板与灯的位置不变，记录材质、厚度、距离和入射角。不换算成整壳透过率。':
      '没有球壳也能做。先固定已知光源和 D1，同高正对，按关灯、开灯挡光和两次裸光检查能否稳定分辨载波。';
    $('measureText').textContent=sphere?'已替换示例值并核对灯位、空壳中心、壁厚、误差余量及实际遮挡。':
      '已核对实物布置，记录样品和测距，确认光路未被支架挡住。';
    if(!sphere)return null;
    try {
      const g=api.geometry(c,board.window[1]);
      drawRay(g);
      $('spots').textContent=g.code==='cross'?'按 D1 → 灯标记外壁交点（水平，高度）mm　'+g.spots.map((v,i)=>(i?'出':'入')+' ('+fmt(v[0])+', '+fmt(v[1])+')').join('　'):
        '直线最近处离球心 '+fmt(g.d,2)+' mm，外半径 '+fmt(g.R,2)+' mm。';
      $('decision').className='mt '+(g.usable?'good':'notice');
      const delta=g.d-g.R;
      const why=g.clearance<=g.err?'端点最小净距 '+fmt(g.clearance,2)+' mm':
        delta>=0?'离外壁 '+fmt(delta,2)+' mm':'相对内壁的穿入余量 '+fmt(g.margin,2)+' mm';
      $('decision').textContent=g.label+'　·　'+why+'，俯角 '+fmt(g.angle)+'°。'+
        (g.code==='cross'?'先查裸光，再加入空壳。':g.code==='bypass'?'只作绕壳对照。':'请调整位置后再测。')+
        (g.angle>75?' 入射角很大，先排查灵敏度。':'');
      return g;
    } catch(e) {
      $('ray').replaceChildren();$('spots').textContent='请核对尺寸，全部以 mm 输入。';
      $('decision').className='danger mt';$('decision').textContent=e.message;return null;
    }
  }
  function settingsChanged(){
    $('pairInfo').replaceChildren();
    scope.change();$('measured').checked=false;$('checked').checked=false;
    dirtyNow();render();
  }
  function syncLock(){
    const lock=used()||busy;
    all('.setting,[data-d]').forEach(x=>x.disabled=lock);
    $('lock').textContent=lock?'本组条件已锁定。保存 JSON 后再换组。':'填入第一笔读数后，锁定本组条件。';
    for(const id of ['trial','point','scopeFile','scopeTest','restore','export','save','backup','csvExport','rawLoad'])$(id).disabled=busy;
    $('rawSave').disabled=busy||!sources.size||!rec.supported();
    $('memo').disabled=busy;$('pairFiles').disabled=busy;
    all('#checks input,#checked,#measured').forEach(input=>{input.disabled=busy;});
    $('restart').disabled=busy;$('open').disabled=busy;$('traceFile').disabled=busy;
  }
  function eligible(c) {
    if (!(api.numeric(c.supply)>=3.2&&api.numeric(c.supply)<=3.4)) return '请先填写实测供电，检查 3.20–3.40 V。';
    if (!(api.numeric(c.floor)>0&&api.numeric(c.floor)<3500)) return '请先填写实际分辨下限（mV 峰值）。';
    if (!(api.numeric(c.frequency)>=38000&&api.numeric(c.frequency)<=42000)) return '请核实载频，范围 38000–42000 Hz。';
    if (c.kind==='side'){
      try{api.sideLayout(c,board.window[1]);}catch(e){return e.message;}
    }
    if (c.kind==='sphere'){
      try{if (!api.geometry(c,board.window[1]).usable) return '先调整灯位，临界或端点冲突时无法作整壳对照。';}
      catch(e){return e.message;}
    }
    return '';
  }
  function table(c){
    const cols=currentKeys();
    const tr=mk('tr');
    tr.append(mk('th','mV 峰值'),...cols.map(k=>mk('th',api.peakName(k,c.kind))));
    $('thead').replaceChildren(tr);$('tbody').replaceChildren();
    const old=$('point').value;
    $('point').replaceChildren(...cols.map(k=>{const op=mk('option',api.peakName(k,c.kind));op.value=k;return op;}));
    if (cols.includes(old))$('point').value=old;
    const wave=c.mode==='wave';
    $('wavePanel').hidden=!wave;$('manualInfo').hidden=wave;
    $('rawBox').hidden=!wave;
    const loaded=rows.reduce((n,r)=>n+Object.keys(r.details).length,0);
    $('rawSave').disabled=busy||!sources.size||!rec.supported()||loaded!==sources.size;
    $('rawCount').textContent=!rec.supported()?'此浏览器不能校验，请使用新版桌面 Edge 或 Chrome。':
      '已填 '+loaded+' / '+(3*cols.length)+' 格，原文件 '+sources.size+' 份。'+
      (loaded>sources.size?'只有统计的格子需要重新导入对应波形，或直接读取原始记录 ZIP。':'');
    $('headerFields').textContent=c.channel==='PD0'?'time_s,pd0_v （可加 supply_v）':'time_s,adc0_v,ref165_v,supply_v';
    $('sequence').textContent=cols.map(k=>api.peakName(k,c.kind)).join(' → ')+
      (c.kind==='side'?'。关灯、挡光均在 0°。每个位置单独采集。':c.kind==='bare'?'。两次裸光之间留出换样时间。':'。两次裸光都要撤去样品。');
    const message=eligible(c);
    $('traceFile').disabled=!!message||busy;
    if (message||!used()) $('fileInfo').textContent=message;
    rows.forEach((r,i)=>{
      const tr=mk('tr');tr.append(mk('th','第 '+(i+1)+' 轮'));
      for(const k of cols){
        const td=mk('td');td.dataset.label=api.peakName(k,c.kind)+' mV';
        const ip=mk('input');ip.inputMode='decimal';ip.maxLength=20;
        ip.setAttribute('aria-label','第 '+(i+1)+' 轮 '+api.peakName(k,c.kind)+' mV');
        ip.value=r[k]??'';ip.placeholder='—';ip.readOnly=wave;
        ip.disabled=!!message;
        if(wave){
          ip.title=r.details[k]?.file||'在上方导入对应波形';
          if(r.details[k]){
            const detail=mk('small',fmt(100*r.details[k].fraction,1)+'% 能量');
            td.append(ip,detail);
          } else td.append(ip);
        }else{
          ip.oninput=()=>{r[k]=ip.value;dirtyNow();syncLock();results();};
          td.append(ip);
        }
        tr.append(td);
      }
      $('tbody').append(tr);
    });
    if(!used())$('lock').textContent=message||'填入第一笔读数后，锁定本组条件。';
  }
  function results(){
    const c=cfg(), g=renderGeometry(c);
    const result=api.evaluate(rows,c,g),refName=c.kind==='side'?'0°':'裸光';
    $('rowResults').replaceChildren();
    result.rows.forEach((r,i)=>{
      if(r.code==='empty' && !used())return;
      const div=mk('div',undefined,'result '+(r.code==='ok'&&!r.warnings.length?'good':r.code==='empty'?'box':'notice'));
      div.append(mk('b','第 '+(i+1)+' 轮　'),mk('span',r.message));
      if(Number.isFinite(r.ref)){
        div.append(mk('span',refName+' '+fmt(r.ref,3)+' mV'),mk('span','噪声 '+fmt(r.noise,3)+' mV'),mk('span','漂移 '+pct(r.drift)));
      }
      for(const t of r.warnings||[]) div.append(mk('p',t));
      $('rowResults').append(div);
    });
    const out=$('output');out.replaceChildren();
    if(!used()){out.append(mk('p','本页没有预填实测值。','sub mt'));return result;}
    const cards=mk('div',undefined,'answer');
    if(result.referenceSpread!==undefined&&['bare','side'].includes(c.kind)){
      out.append(mk('p','三轮'+refName+' 参考极差 / 中位数　'+pct(result.referenceSpread),'sub mt'));
    }
    if(result.bare!==undefined){
      const box=mk('div');box.append(mk('b','裸光可重复分辨'),mk('strong',fmt(result.bare,3)+' mV'),mk('p','三轮参考中位数。可保存后另开一组测样品。'));cards.append(box);
    }
    for(const [k,v] of Object.entries(result.summary)){
      const box=mk('div',undefined,!v.repeat||v.above?'warn':'');
      box.append(mk('b',api.peakName(k,c.kind)+' / '+refName+' · 中位数'),mk('strong',pct(v.mid)),mk('span','范围 '+pct(v.min)+' – '+pct(v.max)));
      if (!v.repeat)box.append(mk('p','三轮波动较大，检查固定位置。'));
      if (v.above)box.append(mk('p',c.kind==='side'?'超过 100%，检查光轴和反射。':'超过 100%，检查聚光和偏移。'));
      cards.append(box);
    }
    if(result.relativeSeam!==undefined){
      const box=mk('div');box.append(mk('b','接缝 / 光滑面 · 中位数'),mk('strong',pct(result.relativeSeam)),mk('p','同轮对照，未扣除反射。'));cards.append(box);
    }
    if(cards.children.length)out.append(cards);
    if(c.kind==='side'&&cards.children.length)out.append(mk('p','以上是斜向与正向的实测比值，包含斜距和角度影响。请分别保存同高和低位两组。仍需八路实测验证方向。','sub mt'));
    if(result.reasons.length)out.append(mk('p',result.reasons.join(' '),'notice mt'));
    if(c.kind==='sphere'&&g?.code==='bypass'){
      const changes=result.rows.filter(r=>r.ratios?.clear!==undefined).map(r=>Math.abs(r.ratios.clear-1));
      if(changes.length)out.append(mk('p','绕壳对照最大变化 '+pct(Math.max(...changes))+'。变化大时检查支架、反射与光源稳定性。','sub mt'));
    }
    return result;
  }
  function render(){syncLock();table(cfg());results();}
  function clearMeasurements(){
    if(used()&&!confirm('这会清空本组读数和备注。若还没保存进度，请取消后先保存 JSON。'))return;
    rows=Array.from({length:3},()=>({details:{}}));
    sources.clear();scope.reset();$('memo').value='';$('supply').value='';$('floor').value='';$('traceFile').value='';$('fileInfo').textContent='';
    $('trial').value='0';$('point').selectedIndex=0;settingsChanged();
  }
  async function writeWave(file,d,samples,mapping=null,unchanged=()=>true){
    if(busy)throw Error('请等上一份记录写完。');
    const c=cfg(),i=Number($('trial').value),k=$('point').value;
    if(eligible(c))throw Error(eligible(c));
    if(c.mode!=='wave'||c.channel!==d.channel||api.numeric(c.frequency)!==d.f)throw Error('设置已变化，请重新导入。');
    if(c.channel==='PD0'&&d.max>=api.numeric(c.supply)-.10)throw Error('反偏余量不足，先检查环境光和电源。');
    if(rows[i].details[k]&&!confirm('替换当前波形的提取结果？'))return false;
    busy=true;syncLock();
    try{
      if(rec.supported())Object.assign(d,await rec.identify(file,samples));
      if(!unchanged()||$('trial').value!==String(i)||$('point').value!==k)
        throw Error('设置已改变，请重新预览。');
      d.file=file.name;
      if(mapping)d.mapping=mapping;
      sources.set(rec.rawName(i,k),file);
      rows[i].details[k]=d;
      rows[i][k]=String(+d.peak.toFixed(8));
      dirtyNow();$('fileInfo').textContent='第 '+(i+1)+' 轮 '+api.peakName(k,c.kind)+'　'+file.name+'　峰值 '+fmt(d.peak,4)+' mV，均值 '+fmt(d.bias,4)+' V，交流有效值 '+fmt(d.rms,4)+' mV。'+
        (d.windowId?'':'浏览器没有提供摘要功能，本组只记读数。用桌面 Edge 或 Chrome 重新导入后汇总。');
      const keys=currentKeys(),n=keys.indexOf(k)+1;
      if(n<keys.length)$('point').value=keys[n];else if(i<2){$('trial').value=String(i+1);$('point').value=keys[0];}
      return true;
    }finally{
      busy=false;const info=$('fileInfo').textContent;
      render();$('fileInfo').textContent=info;
    }
  }
  async function importTrace(){
    const file=$('traceFile').files[0];if(!file)return;
    const c=cfg();
    try{
      if(busy||eligible(c))throw Error(eligible(c)||'请稍候。');
      if(file.size>12*1024*1024)throw Error('请截取稳定的短记录，单文件最多 12 MiB。');
      let samples,text;
      busy=true;syncLock();scope.invalidate();
      try{text=await file.text();}finally{busy=false;syncLock();}
      const d=api.trace(text,c.channel,c.frequency,x=>{samples=x;});
      if(await writeWave(file,d,samples))scope.reset();
    }catch(e){$('fileInfo').textContent='未写入。'+e.message;}
    finally{$('traceFile').value='';}
  }
  function saveFile(text,ext,type){
    const link=mk('a'),stamp=new Date().toISOString().replace(/[-:.]/g,'').slice(0,15)+'Z';
    const name='PCB2-'+cfg().channel+'-'+cfg().kind+'-'+stamp+'.'+ext;
    link.href=URL.createObjectURL(new Blob([text],{type}));
    link.download=name;document.body.append(link);link.click();link.remove();
    setTimeout(()=>URL.revokeObjectURL(link.href),5000);
    return name;
  }
  function serialize(){
    const data={schema:'pcb2-lab-1',revision:board.revision,savedAt:new Date().toISOString(),
      done:[...done],checks:instructions.map((_,i)=>$('check'+i).checked),config:cfg(),rows,memo:$('memo').value};
    return JSON.stringify(data,null,2);
  }
  function saveSession(){
    const file=saveFile(serialize(),'json','application/json');
    dirty=false;$('saveInfo').textContent=$('resultInfo').textContent='已请求下载 '+file+'，请在下载目录确认。JSON 可恢复本组设置与读数。'+
      (sources.size?'要保留原始文件请另存 ZIP。':'');
  }
  async function loadSession(text){
    if(busy)return;
    const f=typeof text==='string'?{name:'备份文本',size:text.length,text:async()=>text}:$('load').files[0];if(!f)return;
    const zipped=/\.zip$/i.test(f.name);
    if(dirty&&!confirm('读取成功后会替换当前未保存记录，继续吗？')){$('load').value='';return;}
    busy=true;syncLock();
    try {
      if(!zipped&&f.size>1024*1024)throw new Error('请选择本页保存的 JSON 或原始记录 ZIP。');
      if(zipped)$('saveInfo').textContent=$('resultInfo').textContent='逐份复算波形中…';
      const restoredPack=zipped?await rec.restore(f,board.revision,api,ScopeCSV):null;
      const d=zipped?restoredPack.data:JSON.parse(await f.text());
      if(d.schema!=='pcb2-lab-1'||d.revision!==board.revision)throw new Error('文件版本或制板核对件不一致。');
      const c=d.config;
      if(!c||!fields.every(k=>typeof c[k]==='string'&&c[k].length<200)||
        !['bare','sphere','sheet','side'].includes(c.kind)||
        c.kind==='side'&&!sideFields.every(k=>typeof c[k]==='string'&&c[k].length<200)||!['PD0','ADC0'].includes(c.channel)||
        c.sample.length>72||['bare','side'].includes(c.kind)&&c.seam||!['manual','wave'].includes(c.mode)||!['seam','checked','measured'].every(k=>typeof c[k]==='boolean')||
        !Array.isArray(d.rows)||d.rows.length!==3||!Array.isArray(d.done)||!d.done.every(r=>board.parts.some(p=>r===p.ref))||
        !Array.isArray(d.checks)||d.checks.length!==instructions.length||!d.checks.every(x=>typeof x==='boolean')||
        typeof d.memo!=='string'||d.memo.length>2000)throw new Error('记录字段不完整。');
      const required=api.rowsFor(c.seam,c.kind);
      const restored=d.rows.map(r=>{
        if(!r||typeof r.details!=='object'||!r.details||Array.isArray(r.details)||
           Object.keys(r.details).some(k=>c.mode!=='wave'||!required.includes(k)||!String(r[k]??'').trim()))
          throw new Error('读数格式不正确。');
        const a={details:{}};
        for(const k of api.allKeys) {
          if(r[k]===''||r[k]===undefined)continue;
          if(typeof r[k]!=='string'||r[k].length>24||!required.includes(k))throw new Error('场景与记录不相符。');
          a[k]=r[k];
          if(c.mode==='wave'){
            const t=r.details[k];
            if(!t||t.channel!==c.channel||t.f!==api.numeric(c.frequency)||typeof t.file!=='string'||!t.file||
              [t.sha256,t.windowId].some(id=>id!==undefined&&(typeof id!=='string'||!/^[a-f0-9]{64}$/.test(id)))||
              ![t.rms,t.bias,t.max,t.min,t.peak,t.coherence,t.fraction,api.numeric(a[k])].every(Number.isFinite)||
              Math.abs(t.peak-api.numeric(a[k]))>1e-6)throw new Error('波形统计不完整，请重新提取。');
            a.details[k]=t;
          }
        }
        return a;
      });
      if(c.kind==='side'&&restored.some(r=>required.some(k=>r[k])))api.sideLayout(c,board.window[1]);
      sources=restoredPack?.sources||new Map();
      for(const k of sideFields)$(k).value=c.kind==='side'?c[k]:'';
      for(const k of fields)$(k).value=c[k];
      for(const k of ['seam','checked','measured'])$(k).checked=c[k];
      $('memo').value=d.memo;done=new Set(d.done);
      d.checks.forEach((x,i)=>$('check'+i).checked=x);
      $('pairInfo').replaceChildren();rows=restored;scope.reset();scope.change();$('fileInfo').textContent='';dirty=false;renderBoard();render();
      $('saveInfo').textContent=$('resultInfo').textContent='已从 '+f.name+' 恢复。'+
        (zipped?sources.size+' 份原始波形已复算。':c.mode==='wave'?'只读入统计，尚未复查原始文件。':'已按手填值重新汇总。')+'复接电源前请逐项复查。';
    }catch(e){$('saveInfo').textContent=$('resultInfo').textContent='未读取。'+e.message;}
    finally{busy=false;$('load').value='';render();}
  }
  function summaryCsv(){
    const c=cfg(), result=results();
    const head=['round','channel','sample','kind','frequency_hz','supply_v','floor_mv','mode',
      ...Object.keys(dims).map(k=>k+'_mm'),'geometry','measured','checked',...api.keys.map(k=>k+'_mv_peak'),
      'reference_mv','noise_mv','drift_pct','clear_pct','seam_pct','status','group_issues','notes',...api.keys.map(k=>k+'_file'),...api.keys.map(k=>k+'_sha256')];
    const side=c.kind==='side';
    if(side)head.push('side_radius_mm','side_drop_mm','plus_mv_peak','minus_mv_peak','plus_pct','minus_pct','plus_file','minus_file','plus_sha256','minus_sha256');
    let geo='';if(c.kind==='sphere'){try{geo=api.geometry(c,board.window[1]).code;}catch{geo='invalid';}}
    const duplicate=api.reused(rows,c)[0];
    const issue=result.reasons.join(' ');
    const data=rows.map((r,i)=>{
      const a=result.rows[i], ok=!duplicate&&!issue&&c.measured&&c.checked&&(c.kind==='sheet'||geo==='cross');
      const line=[i+1,c.channel,c.sample,c.kind,c.frequency,c.supply,c.floor,c.mode,...Object.keys(dims).map(k=>c.kind==='sphere'?c[k]:''),
        geo,c.measured,c.checked,...api.keys.map(k=>r[k]??''),a.ref,a.noise,Number.isFinite(a.drift)?100*a.drift:'',
        ok&&a.ratios?.clear!==undefined?100*a.ratios.clear:'',ok&&a.ratios?.seam!==undefined?100*a.ratios.seam:'',
        (duplicate?'波形重复，'+duplicate+'。':'')+a.message+' '+(a.warnings||[]).join(' '),issue,$('memo').value,...api.keys.map(k=>r.details[k]?.file||''),...api.keys.map(k=>r.details[k]?.sha256||'')];
      if(side)line.push(c.sideRadius,c.sideDrop,r.plus,r.minus,
        ...['plus','minus'].map(k=>result.summary[k]?100*a.ratios[k]:''),
        ...['plus','minus'].map(k=>r.details[k]?.file||''),...['plus','minus'].map(k=>r.details[k]?.sha256||''));
      return line;
    });
    const quote=v=>{let s=String(v??'');if(/^[\s]*[=+@-]/.test(s)&&!Number.isFinite(api.numeric(s)))s="'"+s;
      return '"'+s.replace(/"/g,'""')+'"';};
    return '\ufeff'+[head,...data].map(r=>r.map(quote).join(',')).join('\r\n')+'\r\n';
  }
  function exportCsv(){
    const file=saveFile(summaryCsv(),'csv','text/csv;charset=utf-8');
    $('resultInfo').textContent='已请求下载 '+file+'。此表供查看，继续测量请另存 JSON。';
  }
  async function compareRaw(){
    const files=Array.from($('pairFiles').files);
    if(busy||!files.length)return;
    busy=true;syncLock();
    const panel=$('pairInfo');
    panel.textContent='正在独立复算所选的两包波形…';
    try{
      if(files.length!==2)throw Error('一次选中两份 ZIP，分别为同高和低位。');
      const sessions=[];
      for(const file of files)sessions.push((await rec.restore(file,board.revision,api,ScopeCSV)).data);
      const v=api.compareSide(sessions);
      const card=mk('div',undefined,'answer');
      const describe=a=>!a?'未分辨':pct(a.mid)+(!a.repeat?'（波动大）':a.above?'（检查光轴）':'');
      for(const [k,item] of Object.entries(v.changes)){
        const ok=Number.isFinite(item.points),box=mk('div',undefined,ok?'':'warn');
        box.append(mk('b',api.peakName(k)+' / 0°　低位减同高'),
          mk('strong',ok?(item.points>0?'+':'')+fmt(item.points)+' 个百分点':'暂不算差值'),
          mk('p','同高 '+describe(item.first)+'　低位 '+describe(item.last)));
        card.append(box);
      }
      panel.replaceChildren(mk('b','所选两包 · '+v.sample+' · '+v.channel+' · 水平 '+fmt(v.same.layout.radius)+' mm，低位落差 '+fmt(v.low.layout.drop)+' mm'),
        mk('p',files.map(f=>f.name).join('、'),'sub'),card,
        mk('p','共复算 36 份原件。每组各自以 0° 为基准，结果受距离与角度共同影响。此处不作遮挡原因或整车定位判断。','sub mt'));
    }catch(e){panel.replaceChildren(mk('p','这两份记录暂不能比较。'+e.message,'notice mt'));}
    finally{busy=false;$('pairFiles').value='';syncLock();render();}
  }
  async function saveRaw(){
    if(busy||!sources.size)return;
    const session=JSON.parse(serialize()),summary=summaryCsv();
    busy=true;syncLock();scope.invalidate();
    try{
      $('resultInfo').textContent='核对原件并复算，请暂时保留 U 盘与原文件。';
      const blob=await rec.pack(session,sources,summary,api,ScopeCSV);
      const name=saveFile(blob,'zip','application/zip');
      $('resultInfo').textContent='已请求下载 '+name+'，含 '+sources.size+' 份原始文件。请确认下载成功后再关页。';
      const current=JSON.parse(serialize());
      if(JSON.stringify({...current,savedAt:session.savedAt})===JSON.stringify(session))dirty=false;
    }catch(e){$('resultInfo').textContent='未打包。'+e.message;}
    finally{busy=false;syncLock();render();}
  }
  setup();
  const scope=scopePanel({api,settings:cfg,canRead:eligible,write:writeWave,save:saveFile});
  renderBoard();render();
  all('.setting').forEach(e=>e.addEventListener(e.tagName==='SELECT'||e.type==='checkbox'?'change':'input',settingsChanged));
  for(const id of ['checked','measured'])$(id).onchange=()=>{dirtyNow();results();};
  $('memo').oninput=dirtyNow;$('traceFile').onchange=importTrace;$('restart').onclick=clearMeasurements;
  $('export').onclick=$('save').onclick=saveSession;$('csvExport').onclick=exportCsv;
  $('rawSave').onclick=saveRaw;$('pairFiles').onchange=compareRaw;
  $('open').onclick=$('rawLoad').onclick=()=>$('load').click();$('load').onchange=loadSession;$('print').onclick=()=>window.print();
  $('backup').onclick=()=>{$('backupText').value=serialize();$('backupText').select();$('resultInfo').textContent='已选中备份文本，请复制到记事本保存。';};
  $('restore').onclick=()=>loadSession($('backupText').value);
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue='';}});
})();
