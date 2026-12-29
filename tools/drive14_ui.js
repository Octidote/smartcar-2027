(()=>{
  'use strict';
  const by=id=>document.getElementById(id),all=s=>Array.from(document.querySelectorAll(s));
  const M=JSON.parse(by('modeldata').textContent),D=Drive14;
  let data=D.blank(),real=false,dirty=false,busy=false,action=null;
  const text=(id,x)=>{by(id).textContent=x};
  const fixed=(x,n=2)=>x==null?'—':(Math.abs(x)<.5*10**-n?'0':x.toFixed(n));
  const signed=(x,n=2)=>x>0?'+'+fixed(x,n):fixed(x,n);
  const set=(id,s)=>{by(id).innerHTML=s}; // markup contains constants and validated numbers only
  const get=id=>Number(by(id).value);
  const table=(heads,rows)=>`<table class="folds"><thead><tr>${heads.map(x=>'<th>'+x+'</th>').join('')}</tr></thead><tbody>${rows.map(row=>'<tr>'+
    row.map((v,i)=>`<td data-k="${heads[i]}"${v?.issue?' class="issue"':''}>${v?.issue||v}</td>`).join('')+'</tr>').join('')}</tbody></table>`;
  const stats=items=>items.map(([label,value])=>`<span>${label}<strong>${value}</strong></span>`).join('');
  function graph(c){
    const x0=260,y0=194,y=y0-c.e;
    const curve=p=>Array.from({length:341},(_,i)=>[90+i,454-D.height(p,i-170)*4.7].join(',')).join(' ');
    const color='#98e6ca',amber='#ffca73';
    set('graph',`<svg role="img" aria-label="偏移 ${c.e} 毫米，球心最高抬升 ${fixed(c.lift)} 毫米" viewBox="0 0 520 497" xmlns="http://www.w3.org/2000/svg" fill="#e7faf5" font-size="18">
      <text x="24" y="29" font-size="19" font-weight="650">球心路线</text><text x="495" y="29" text-anchor="end" fill="#bddbd4">俯视 · mm</text>
      <circle cx="260" cy="194" r="130" fill="#22545a" stroke="#639490"/>
      <circle cx="260" cy="194" r="${c.edge}" fill="none" stroke="#83ada5" stroke-dasharray="4 6"/>
      <path d="M40 194H480 M260 36V350" fill="none" stroke="#aecfc9" stroke-dasharray="6 5"/>
      <circle cx="260" cy="194" r="4" fill="#d4f5e8"/>
      <path d="M31 ${y} H485 l-11 -6 m11 6 l-11 6" stroke="${amber}" fill="none" stroke-width="3" stroke-linecap="round"/>
      <text x="32" y="${y<64?y+28:y-12}" fill="${amber}" font-weight="600">${c.e>0?'左 ':c.e<0?'右 ':''}${Math.abs(c.e)}</text>
      ${c.active?`<path d="M260 194 L${x0-c.X} ${y}" stroke="${color}" stroke-width="2"/>
      <circle cx="${x0-c.X}" cy="${y}" r="7" fill="${color}" stroke="#123c42" stroke-width="2"/>
      <circle cx="${x0+c.X}" cy="${y}" r="6" stroke="${color}" stroke-width="2" fill="#103841"/>`:''}
      <text x="24" y="380" font-size="18" font-weight="650">抬升</text><text x="495" y="380" text-anchor="end" fill="${amber}">${fixed(c.lift)} mm</text>
      <line x1="66" y1="454" x2="454" y2="454" stroke="#729995" stroke-width="2"/>
      <polyline points="${curve({...c,e:0})}" stroke-dasharray="5 6" fill="none" stroke="#b3d7cd" stroke-width="2"/>
      <polyline points="${curve(c)}" stroke="${amber}" fill="none" stroke-width="3"/>
      <text x="85" y="481" text-anchor="middle">−175</text><text x="260" y="481" text-anchor="middle">0</text><text x="435" y="481" text-anchor="middle">175</text>
    </svg>`);
    set('caps',stats([['球心抬升',fixed(c.lift)+' mm'],['克服重力',fixed(c.work,1)+' mJ'],
      ['俯仰力矩',fixed(Math.abs(c.pitch),1)+' N·mm'],['侧倾力矩',fixed(Math.abs(c.roll),1)+' N·mm']]));
    text('capNote',c.active?
      `入口沿路线坡角 ${fixed(c.slope)}°。越偏，抬升越小，侧倾负担越大。两方向合力矩仍为 ${fixed(c.torque,1)} N·mm。内外件对齐时，重力能提供的最大俯仰力矩约 ${fixed(c.aligned,1)} N·mm。这里只比较量级。`:
      '理想模型中球面不抬升，能否依次触发并灭灯仍要遵循任务细则，在实际信标上验证。');
    text('energy',`过正中、只克服重力需要 ${fixed(c.weight*c.h,1)} mJ。球心离灯心投影 ${fixed(c.edge)} mm 时进入球冠接触范围。${c.active?'单点支承至少需接触面静摩擦系数约 '+fixed(c.mu,3)+'。这是外壳与灯罩之间的要求。':''}`);
    set('samples',table(['对照 m/s','车轮 r/min','输出轴 r/min','动能 mJ'],c.speed.map(q=>[fixed(q.v),fixed(q.wheel,1),fixed(q.gear,1),fixed(q.ke,1)])));
  }
  function attempt(f){
    try{return {q:f()}}catch(error){return {error:error.message}}
  }
  function benches(){
    text('info',data.balance?'已载入称重批号 '+(data.balance.tag||'未填写')+'。实测模式使用这一套称重。':'还未载入称重。可先独立录入牵引或起滑。');
    const r=attempt(()=>D.rolling(data)),g=attempt(()=>D.grips(data));
    const ready=key=>data[key].flat().filter(x=>x.trim()).length;
    const label=peak=>D.names[peak.i]+(peak.k?'过缝':'平滑')+' 第 '+(peak.t+1)+' 对 '+fixed(peak.force,3)+' N';
    text('rollMsg',r.q?'计入误差后的最高读数。向前 '+label(r.q.peaks[0].top)+'，倒退 '+label(r.q.peaks[1].top)+'。':
      '已填 '+ready('roll')+' / 36。'+r.error);
    set('paired',r.q?table(['位置与方向','平滑上端 N','过缝上端 N','增量中位 N','最小增量扣误差 N'],
      r.q.peaks.flatMap(({rows},j)=>rows.map((row,i)=>[D.names[i]+(j?' 退':' 进'),fixed(row.smooth,3),fixed(row.seam,3),signed(row.delta,3),signed(row.least,3)]))):'');
    text('gripMsg',g.q?g.q.range.map(b=>b.dir+'，单轮 '+fixed(b.lo,3)+' 至 '+fixed(b.hi,3)+' N，起滑 μ 参考 '+fixed(b.mu,3)).join('。'):
      '已填 '+ready('grip')+' / 48。'+g.error);
    return {r,g};
  }
  function refresh(){
    const {r,g}=benches(),dir=get('way');
    for(const [btn,b] of [['useReal',real],['useDemo',!real]])by(btn).setAttribute('aria-pressed',String(b));
    by('params').hidden=by('simDrag').hidden=real;
    text('mode',real?'称重记录 + 预设磁场':'估重模型');
    text('eLabel',signed(get('offset'),0));text('gLabel',fixed(get('grams')));text('xLabel',signed(get('at'),0));
    text('extraLabel',fixed(get('extra'),0));text('dLabel',fixed(get('drag')));
    const tried=attempt(()=>real?D.sample(data,M):D.nominal(M,get('grams'),get('extra'),get('at'),by('station').value));
    for(const id of ['graph','caps','capNote','samples','energy','table','points','motor','memos','compareMode'])set(id,'');
    by('memos').hidden=true;
    if(!tried.q){
      text('mass',tried.error+'。未显示模型值。');text('hint','缺失有效的称重与测力记录，先补全或切回模型。');return;
    }
    const p=tried.q;
    graph(D.cap(p,M,get('offset')));
    text('mass',(real?'批号 '+(p.tag||'未填写')+'。':'模型估算。')+`内车 ${fixed(p.inside.g,1)} g，外头 ${fixed(p.head.g,1)} g，壳 ${fixed(p.shell,1)} g。合计 ${fixed(p.shell+p.head.g+p.inside.g,1)} g。内车重心 X ${signed(p.inside.mx/p.inside.g)}，Z ${signed(p.inside.mz/p.inside.g)} mm。`);
    const warnings=p.warnings.slice();
    if(real){
      if(!data.checks.every(Boolean))warnings.push('测量条件尚未逐项确认');
      if(!r.q)warnings.push('没有完整的正反向牵引数据');
      if(!g.q)warnings.push('未做完整轮胎起滑比较');
    }
    if(warnings.length){
      text('memos',warnings.join('\n')+'\n只供排查，不做通过判断。');by('memos').hidden=false;
    }
    if(real&&!r.q){text('hint','需要全部 9 对及误差。'+r.error+'。不使用模型阻力填空。');return}
    const peak=real?r.q.peaks[dir>0?0:1].top.force:get('drag'),grip=real?g.q:null;
    const rows=D.compare(p,M,dir,peak,grip);
    text('compareMode',(real?'实测极值 + 误差':'假设值')+' · '+fixed(peak,3)+' N');
    const positive=rows.find(q=>q.a>0&&q.reasons.length),negative=rows.find(q=>q.a<0&&q.reasons.length);
    const line=(label,s)=>s?label+signed(s.a)+' m/s² 出现'+s.reasons.join('、')+'。':label+'各档未触发已检查的异常。';
    text('hint',(rows[0].reasons.length?'匀速档已出现'+rows[0].reasons.join('、')+'。':line('加速方向 ',positive)+line('制动方向 ',negative))+
      '这是全部离散采样中的提示，不能当成界限。'+(grip?'':'未对比轮胎起滑。'));
    set('table',table(['a  m/s²','单轮最低 N','后珠最低 N','μ 需','余量 N','检查'],rows.filter(q=>
      by('detail').value==='all'||[0,.1,.2,.4,.8,-.1,-.2,-.7].includes(q.a)).map(row=>[
      signed(row.a),fixed(row.wheel,3),fixed(row.rear,3),fixed(row.mu,3),fixed(row.margin,3),
      row.reasons.length?{issue:row.reasons.join('、')}:warnings.length?'待复核':grip?'未见超界':'仅看模型反力'])));
    const chosen=rows.find(q=>q.a===get('pick'));
    const cases=peak?[chosen.freeline,chosen.loaded]:[chosen.freeline];
    set('points',table(['磁场 / 阻力','俯仰 °','头偏 °','轮 N','后珠 N','头前 N','头后各 N','需切向 N'],
      cases.flatMap(z=>z.results.map((s,i)=>[['近','中','远'][i]+(z===chosen.freeline?' / 零':' / 上端'),fixed(s?.pitch),fixed(s?.slip,3),
        ...['wheel','rear','front','back'].map(k=>fixed(s?.[k],3)),fixed(z.req.traction,3)]))));
    text('motor',`两端点最大单轮切向力幅值 ${fixed(Math.max(...cases.map(z=>Math.abs(z.req.traction))),3)} N。假设传动效率 80%，按驱动方向折算的减速箱输出轴力矩幅值约 ${fixed(chosen.gear,3)} N·mm。制动回拖效率另测，失去接触时该需求无法按原模型兑现。`);
  }
  function cells(key,titles,head){
    const id=(i,j)=>key+'-'+i+'-'+j;
    const rows=data[key].map((row,i)=>[head(i),...row.map((v,j)=>
      `<input aria-label="${head(i)} ${titles[j+1]}" type="text" inputmode="decimal" maxlength="32" id="${id(i,j)}">`)]);
    set(key,table(titles,rows));
    data[key].forEach((row,i)=>row.forEach((v,j)=>{
      by(id(i,j)).value=v;
      by(id(i,j)).oninput=e=>{data[key][i][j]=e.target.value;mark()};
    }));
  }
  function populate(){
    cells('roll',['位置 / 对','进平滑 N','进过缝 N','退平滑 N','退过缝 N'],i=>D.names[Math.floor(i/3)]+' · '+(i%3+1));
    cells('grip',['轮 / 力向 / 载荷 / 次','法向 N','起滑切向净值 N'],i=>{
      const t=D.gripGroups[Math.floor(i/3)];
      return [t.site,t.dir,t.load,i%3+1].join(' · ');
    });
    for(const k of ['tag','notes','normalError','gripError','forceError']){
      by(k).value=data[k];by(k).oninput=e=>{data[k]=e.target.value;mark()};
    }
    set('checks',D.checks.map((s,i)=>`<label><input type="checkbox" id="c${i}">${s}</label>`).join(''));
    data.checks.forEach((v,i)=>{by('c'+i).checked=v;by('c'+i).onchange=e=>{data.checks[i]=e.target.checked;mark()}});
  }
  function mark(){dirty=true;text('status','已修改，记得导出实测 JSON。');refresh()}
  function save(name,body,type){
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([body],{type}));a.download=name;a.click();
    setTimeout(()=>URL.revokeObjectURL(a.href),30000);
  }
  by('backup').onclick=()=>{
    if(!D.valid(data)){text('status','记录结构不完整，未导出。');return}
    save('手推与抓地.json',JSON.stringify(data,null,2),'application/json');
    dirty=false;text('status','已请求导出，请检查下载。模型滑块和结果不写入原始记录。');
  };
  by('saveRoll').onclick=()=>{
    try{save('过缝牵引配对.csv','\uFEFF'+D.csv(data),'text/csv;charset=utf-8');text('status','CSV 只含配对读数。误差和夹具信息请另存 JSON。')}
    catch(e){text('status',e.message)}
  };
  all('[data-load]').forEach(el=>el.onclick=()=>{
    if(busy)return;
    action=el.dataset.load;const f=by('file');f.value='';f.accept=action==='roll'?'.csv':'.json';f.click();
  });
  by('file').onchange=async e=>{
    const f=e.target.files?.[0],what=action;
    if(!f||busy)return;
    busy=true;
    try{
      if(f.size>250000)throw Error('文件超过 250 kB');
      const s=await f.text();
      if(what==='record'){
        const next=JSON.parse(s);
        if(!D.valid(next))throw Error('需要本页导出的实测 JSON');
        if(dirty&&!confirm('恢复会替换尚未导出的记录。继续吗？'))return;
        data=next;dirty=false;real=!!data.balance;
      }else if(what==='balance'){
        const b=JSON.parse(s);
        if(!Balance.valid(b))throw Error('需要磁力与轮压页导出的 JSON');
        if(data.balance&&!confirm('替换原称重数据，牵引与起滑记录保留，需重新核实同一批次。继续吗？'))return;
        data.balance=b;dirty=true;real=true;data.checks[0]=false;
      }else{
        const next=D.readRoll(s);
        if(data.roll.flat().some(q=>q)&&!confirm('覆盖已有的 9 对读数并重新核实误差。继续吗？'))return;
        data.roll=next;data.forceError='';data.checks[0]=data.checks[1]=false;dirty=true;
      }
      populate();refresh();text('status','已读取 '+f.name+(dirty?'。请核对条件后导出 JSON。':'。'));
    }catch(err){text('status','未替换记录。'+err.message)}
    finally{busy=false}
  };
  by('useReal').onclick=()=>{real=true;refresh()};
  by('useDemo').onclick=()=>{real=false;refresh()};
  all('[data-offset]').forEach(el=>el.onclick=()=>{by('offset').value=el.dataset.offset;refresh()});
  by('grams').max=M.max_steel_g;
  all('[data-weight]').forEach(el=>el.onclick=()=>{by('grams').value=el.dataset.weight==='full'?M.max_steel_g:el.dataset.weight;refresh()});
  set('pick',D.grid.map(a=>`<option value="${a}">${signed(a)}</option>`).join(''));
  by('pick').value='0.2';
  for(const k of ['offset','station','grams','extra','at','way','drag','detail','pick'])by(k).oninput=refresh;
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=''}});
  populate();refresh();
})();
