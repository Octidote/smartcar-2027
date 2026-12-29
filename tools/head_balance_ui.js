(()=>{
  'use strict';
  const $=id=>document.getElementById(id),B=Balance,M=JSON.parse($('model').textContent);
  const set=(k,v)=>$(k).textContent=v;
  const escape=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'})[c]);
  const f=(q,p=2)=>Number.isFinite(q)?q.toFixed(p):'—';
  const force=x=>`<span class="${x<=0?'bad':''}">${f(x)}</span>`;
  const group={tight:'较强 · 7.5 mm',nominal:'标称 · 8.0 mm',wide:'较弱 · 8.5 mm'};
  const note=(s,ok=false)=>`<div class="${ok?'help':'warn'}">${escape(s)}</div>`;
  const metric=(label,txt)=>`<span>${label}<strong>${txt}</strong></span>`;
  const table=(head,rows)=>`<div class="data"><table class="folds"><thead><tr>${head.map(t=>'<th>'+t+'</th>').join('')}</tr></thead><tbody>${rows.map(row=>'<tr>'+row.map((v,j)=>'<td data-k="'+escape(head[j])+'">'+v+'</td>').join('')+'</tr>').join('')}</tbody></table></div>`;
  const condition=req=>req.grade?'球冠入口':req.acc?(req.acc>0?'+':'')+req.acc.toFixed(1):'匀速';
  function motionRows(rows){
    return table(['加速度 m/s²','力矩 N·mm','低头 °','单轮 N','后珠 N','所需 μ','三组磁场'],
      rows.map(({req,nominal:q,contacts,worstMu,issues})=>[condition(req),f(req.torque,1),f(q?.pitch,1),
        force(q?.wheel),force(q?.rear),f(worstMu,3),
        issues.length?'<span class="bad">'+contacts+'/3<br>'+issues.join('，')+'</span>':'3/3 · 未验抓地']));
  }
  function motionView(m){
    const notes='<p class="tip">只取重心中值和三个磁场样例。六点反力均为正才计入跨档结果。角度和力列为标称场，μ 列为三组都维持接触时的最大纵向摩擦需求。“—” 表示没有可用的估算。前进时负加速度表示减速。</p>';
    return '<h3>不计滚阻 · 壳重 '+f(m.shell,1)+' g</h3>'+motionRows(m.free)+
      (m.loaded?'<h3>计入 '+f(m.drag,3)+' N 等效阻力</h3>'+motionRows(m.loaded):'')+notes;
  }
  function motionCSV(rows){
    return rows.map(({req:r,nominal:q,contacts,worstMu,issues})=>[r.grade?'球冠入口':'平地',r.acc,r.drag,
      r.torque,q?.pitch??'',q?.slip??'',q?.wheel??'',q?.rear??'',q?.front??'',q?.back??'',contacts,
      worstMu??'',issues.join('，')]);
  }
  function curve(mass,extra,x,station){
    const data=Array.from({length:61},(_,i)=>B.demo(M,i===60?M.max_steel_g:i*M.max_steel_g/60,extra,x,station).load.nominal);
    if(data.some(q=>!q))return '';
    const y=data.flatMap(q=>[q.wheel,q.rear]),lo=Math.floor(Math.min(-.01,...y)),hi=Math.ceil(Math.max(2.4,...y));
    const W=$('plot').clientWidth<470?326:720,H=220,left=34,right=W-30,top=26,bottom=191;
    const X=q=>left+(right-left)*q/M.max_steel_g,Y=q=>top+(hi-q)*(bottom-top)/(hi-lo);
    const lines=Array.from({length:hi-lo+1},(_,i)=>{const v=lo+i;
      return `<path d="M${left} ${Y(v)}H${right}" stroke="${v===0?'#9c4c27':'#d8e4e1'}"/><text x="${left-8}" y="${Y(v)+4}" text-anchor="end">${v}</text>`}).join('');
    const labels=[0,25,50,75,95.33].map(x=>`<text x="${X(x)}" y="211" text-anchor="middle">${Math.round(x)}</text>`).join('');
    const paths=['wheel','rear'].map((key,j)=>{
      const color=j?'#a74710':'#086858';
      return `<polyline fill="none" stroke="${color}" stroke-width="2.6" points="${data.map((q,i)=>f(X(i*M.max_steel_g/60))+','+f(Y(q[key]))).join(' ')}"/><circle cx="${X(mass)}" cy="${Y(B.demo(M,mass,extra,x,station).load.nominal[key])}" r="4" fill="${color}"/>`;
    }).join('');
    return `<svg class="chart" viewBox="0 0 ${W} ${H}" role="img" aria-label="单轮和后滚珠反力随配重变化，横轴单位克，纵轴牛顿"><g fill="#324f55" font-size="12">
      <rect x="${left}" y="${Y(0)}" width="${right-left}" height="${bottom-Y(0)}" fill="#fff3ea"/>
      ${lines}${labels}<text x="9" y="15">N</text><text x="${right+12}" y="211">g</text>
      <text x="${left}" y="15" fill="#086858">━━ 单轮</text><text x="${left+83}" y="15" fill="#a74710">━━ 后滚珠</text>
      <path stroke="#435764" stroke-dasharray="3 3" d="M${X(mass)} ${top}V${bottom}"/>${paths}</g></svg>`;
  }
  function showDemo(){
    const mass=+$('mass').value,x=+$('at').value,extra=+$('extra').value,station=$('station').value;
    set('massOut',f(mass,1)+' g');set('extraOut',extra+' g');set('atOut',x+' mm');
    const {inside,head,load}=B.demo(M,mass,extra,x,station);
    const s=load.nominal;
    const pos=(id,k,v)=>$(id).setAttribute(k,v);
    pos('attitude','transform','rotate('+(s?.pitch||0)+' 236 186)');
    pos('cap','transform','rotate('+(s?.slip||0)+' 236 186)');
    pos('steel','x',station==='rear'?200:208);
    pos('steel','opacity',mass>0 ? .40+.60*mass/M.max_steel_g : .08);
    pos('cg','cx',236+1.18*(inside.mx+head.mx)/(inside.g+head.g));
    pos('cg','cy',186-1.18*(inside.mz+head.mz)/(inside.g+head.g));
    for(const [id,key] of [['rear','rear'],['wheel','wheel']]){
      const val=s?.[key];
      set(id+'Force',f(val)+' N');
      pos(id+'Force','fill',val>0?'#a0e9cf':'#ffcb72');
      pos(id+'Arrow','visibility',val>0?'visible':'hidden');
    }
    set('magForce',f(-M.pitch.nominal[0].fz)+' N');
    set('posture',!s?'近中线无解':!s.possible?'接触假设失效':s.pitch>0?'估计低头 '+f(s.pitch)+'°':'估计抬头 '+f(-s.pitch)+'°');
    $('demoOut').innerHTML=metric('内车估重',f(inside.g,1)+' g')+metric('外头估重',f(head.g,1)+' g')+
      metric('前后质量矩',f(inside.mx+head.mx,0)+' g·mm');
    const failed=Object.values(load).filter(q=>!q||!q.possible).length;
    $('demoNote').innerHTML=failed?note(failed+' 组磁场的六点接触假设无法维持。负数表示需要拉住球壳才能平衡，请查重心和轮压。'):
      note('三个算例的法向力都为正。用无电假件复核六个接触点，再查轮胎打滑、过缝、掉头和外头回正。',true);
    $('loadTable').innerHTML=table(['磁片组合','车架低头 °','单轮 N','后滚珠 N','外头前珠 N','外头单后珠 N'],
      Object.entries(load).map(([k,q])=>[group[k],f(q?.pitch),...['wheel','rear','front','back'].map(u=>force(q?.[u]))]));
    const shell=M.drive.shell_g;
    $('driveDemo').innerHTML=motionView({shell,free:B.motion(inside,head,M,shell)});
    $('plot').innerHTML=curve(mass,extra,x,station);
  }
  $('mass').max=M.max_steel_g;
  for(const k of ['mass','station','extra','at'])$(k).oninput=showDemo;
  for(const [id,n] of [['light',0],['mid',45],['heavy',M.max_steel_g]])$(id).onclick=()=>{
    $('mass').value=n;showDemo();
  };
  const names=['26° 空槽','26° 后档装满','14° 空槽','14° 后档 45 g','14° 后档装满','14° 中档装满'];
  $('comparison').innerHTML=table(['布置','车架低头 °','单轮 N','后滚珠 N','接触假设'],M.cases.slice(0,names.length).map((q,i)=>{
    const s=q.cases.nominal;
    return [names[i],f(s.pitch_deg),force(s.each_wheel_n),force(s.rear_n),s.contact_set_possible?'需实测':'失效'];
  }));
  set('barForce',f(M.old_pull_n)+' N');
  $('polar').innerHTML=table(['滑移角','轴向吸力 N','力矩 N·mm'],M.pitch.nominal.filter(q=>[0,1,3,5,6].includes(q.deg))
    .map(q=>[q.deg+'°',f(-q.fz),f(q.my)]));
  $('yaw').innerHTML=table(['姿态','吸力 N','力矩 N·mm'],[['nominal',0,0],['nominal',10,0],['nominal',20,1],['wide',20,1]].map(([id,deg,dy])=>{
    const sample=M.angles.find(q=>q.corner===id&&q.deg===deg&&q.dy_mm===dy);
    return [deg+'° · '+(id==='wide'?'弱':'标称'),f(-sample.fz),f(sample.mz)];
  }));
  showDemo();
  window.addEventListener('resize',()=>{if(!$('demo').hidden)showDemo()});
  function tab(test){
    $('demo').hidden=test;$('test').hidden=!test;
    $('showDemo').setAttribute('aria-pressed',!test);$('showTest').setAttribute('aria-pressed',test);
    set('modeTip',test?'本地记录，保存后可继续填写':'只看假设，数据不会带进实测表');
    if(!test)showDemo();
  }
  $('showDemo').onclick=()=>tab(false);$('showTest').onclick=()=>tab(true);
  let d=B.blank(),dirty=false,last=null;
  const scalar=['tag','notes','unit','werr','serr','ferr','gerr','inside','head','shell','drag','station','gap','gapTol'];
  const key=k=>k==='station'?'stationReal':k;
  function number(k,i,j,caption){
    return `<input maxlength="32" autocomplete="off" aria-label="${caption}" id="${k}-${i}-${j}" inputmode="decimal">`;
  }
  const fields=['A 坐标','B 坐标','A 空','A 装','B 空','B 装'];
  $('weighLog').innerHTML=B.supports.map(([body,axis],i)=>{
    const head=B.labels[body]+' · '+B.labels[axis];
    return '<h3>'+head+'</h3>'+table(['架设',...fields],Array.from({length:3},(_,j)=>
      [j+1,...fields.map((t,c)=>number('weigh',i*3+j,c,head+' '+(j+1)+' '+t))]));
  }).join('');
  const peakNames=['实测面距 mm','上托盘自重','分离峰值'];
  $('pullLog').innerHTML=table(['姿态','面距档 / mm',...peakNames],B.groups.flatMap(([,title,target,angle,y],i)=>
    Array.from({length:3},(_,j)=>[title+' '+(j+1),f(target,1)+' · '+angle+'° · '+y+' mm',
      ...peakNames.map((t,c)=>number('pull',i*3+j,c,title+' '+(j+1)+' '+t))])));
  $('touchLog').innerHTML=table(['接触点','向前','向后'],B.contacts.map((t,i)=>[t,...[0,1].map(j=>
    `<select id="touch-${i}-${j}" aria-label="${t} ${j?'向后':'向前'}"><option value="">待测</option><option value="contact">持续接触</option><option value="free">离壳</option><option value="unknown">看不清</option></select>`)]));
  $('checkLog').innerHTML=B.checks.map((txt,i)=>`<label><input type="checkbox" id="ck${i}">${txt}</label>`).join('');
  function update(){
    last=null;$('csv').disabled=true;
    $('unit').disabled=d.pull.some(row=>row[1]||row[2])||!!d.ferr;
    if(d.weigh.flat().every(q=>!q.trim()))$('weightAnswer').innerHTML=note('等待两次独立称重和 12 组支点记录。',true);
    else try{
      const m=B.weigh(d);
      $('weightAnswer').innerHTML=table(['对象','重心 / mm','三次交集 / mm'],B.supports.map(([t,k])=>{
        const v=m[t][k];return [B.labels[t]+' '+B.labels[k],f(v.mid),f(v.lo)+' 至 '+f(v.hi)];
      }));
    }catch(e){$('weightAnswer').innerHTML=note(e.message)}
    if(d.pull.flat().every(q=>!q.trim()))$('pullAnswer').innerHTML=note('等待 15 次分离记录。',true);
    else try{
      const t=B.pull(d);
      $('pullAnswer').innerHTML=table(['姿态','净力中位 N','含误差下限 N','含误差上限 N'],t.rows.map(q=>[q.title,f(q.median),force(q.min),f(q.max)]))+t.warnings.map(x=>note(x)).join('');
    }catch(e){$('pullAnswer').innerHTML=note(e.message)}
    let screen=null;
    if(!d.shell.trim()&&!d.drag.trim())$('driveReal').innerHTML=note('补齐球壳质量和重心读数后，可单独试算六点受力。',true);
    else try{
      screen=B.driving(d,M);
      $('driveReal').innerHTML=motionView(screen);
    }catch(e){$('driveReal').innerHTML=note(e.message)}
    try{
      const result=B.run(d,M);
      result.screen=screen;
      if(!screen&&(d.shell.trim()||d.drag.trim()))result.warnings.push('请检查球壳质量与滚阻，受力附表将留空');
      const {limits:q,warnings:w}=result;
      const corners=result.validCorners+' / '+result.corners;
      const values=[['单个驱动轮 N','wheel'],['后滚珠 N','rear'],['外头前珠 N','front'],['外头单个后珠 N','back'],['低头角 °','pitch']];
      $('actual').innerHTML='<div class="summary gap">'+metric('水平剩余竖向载荷下界估计',force(result.left)+' N')+
        metric('误差端点求解',corners)+metric('反力异常组合',result.impossible)+'</div>'+
        (result.validCorners?table(['模型抽查','最小','最大'],values.map(([t,k])=>[t,k==='pitch'?f(q[k].lo):force(q[k].lo),f(q[k].hi)])):'')+
        (w.length?w.map(s=>note(s)).join(''):note('本页记录齐全。保留原始记录，继续做独立滚阻、回正与接缝复核。',true));
      last=result;$('csv').disabled=false;
    }catch(e){
      $('actual').innerHTML=note('需要完整的称重和拉力数据才能计算。'+e.message);
    }
  }
  function bind(element,assign){
    element.oninput=()=>{assign();update();dirty=true;set('status','修改尚未保存。关闭页面前，请点“保存原始记录”。')};
  }
  function render(){
    for(const k of scalar){
      const el=$(key(k));el.value=d[k];bind(el,()=>{d[k]=el.value});
    }
    for(const k of ['weigh','pull','touch'])d[k].forEach((row,i)=>row.forEach((v,j)=>{
      const el=$(k+'-'+i+'-'+j);el.value=v;bind(el,()=>{d[k][i][j]=el.value});
    }));
    d.checks.forEach((v,i)=>{const el=$('ck'+i);el.checked=v;bind(el,()=>{d.checks[i]=el.checked})});
    update();dirty=false;
  }
  const discard=()=>!dirty||confirm('当前记录尚未保存。确定用另一份记录替换吗？');
  function download(name,content,type){
    const url=URL.createObjectURL(new Blob([content],{type}));
    const a=document.createElement('a');a.href=url;a.download=name;
    a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);
  }
  $('save').onclick=()=>{
    if(!B.valid(d)){set('status','有字段过长，请先缩短');return}
    download('硅基彼岸-磁力轮压-原始记录.json',JSON.stringify(d,null,2)+'\n','application/json');
    set('status','已请求保存 JSON，请确认文件已下载。实测数据保存在你的电脑。');dirty=false;
  };
  $('load').onclick=()=>$('file').click();
  $('file').onchange=async e=>{
    const file=e.target.files[0];e.target.value='';if(!file)return;
    try{
      if(file.size>80000)throw Error('文件超过 80 kB');
      const v=JSON.parse(await file.text());
      if(!B.valid(v))throw Error('不是本页记录，或字段不完整');
      if(!discard())return;
      d=v;render();set('status','已从文件恢复原始记录并重新计算。');
    }catch(err){set('status','没有替换当前内容。'+err.message)}
  };
  $('reset').onclick=()=>{if(!confirm('确定清空本页？已经下载的文件不受影响。'))return;
    d=B.blank();render();set('status','已清空，可开始另一轮。')};
  $('csv').onclick=()=>{
    if(!last)return;
    const safe=t=>{
      let s=String(t);
      if(typeof t!=='number'&&/^[\s\u0000-\u001f]*[=+\-@＝＋－＠]/.test(s))s="'"+s;
      return '"'+s.replaceAll('"','""')+'"';
    };
    const lines=[['编号',d.tag],['有配重时的位置',d.station],['范围','断电记录与模型估算，不能据此上电'],
      ['车架 g',+d.inside],['外头 g',+d.head],['秤误差 g',+d.werr],['坐标误差 mm',+d.serr],
      ['测力误差 N',+d.ferr*(d.unit==='gf' ? .00980665 : 1)],['装配面距 mm',+d.gap],['装配误差 mm',+d.gapTol],['夹具误差 mm',+d.gerr],
      ['对象','重心 mm','下端 mm','上端 mm']];
    for(const [body,k] of B.supports){
      const c=last.measurements[body][k];lines.push([B.labels[body]+' '+k,c.mid,c.lo,c.hi]);
    }
    lines.push(['姿态','重复','面距 mm','自重 N','峰值 N','净力 N','组下限 N','组上限 N']);
    for(const row of last.p.rows)row.records.forEach((v,i)=>lines.push([row.title,i+1,v.face,v.weight,v.weight+v.force,v.force,row.min,row.max]));
    lines.push(['水平剩余载荷 N',last.left],['模型抽查量','最小','最大']);
    for(const [k,v] of Object.entries(last.limits))lines.push([k,v.lo,v.hi]);
    lines.push(['模型求解数',last.validCorners],['抽查总数',last.corners],['反力异常组合',last.impossible],['接触点','正向','反向']);
    d.touch.forEach((r,i)=>lines.push([B.contacts[i],...r]));
    d.checks.forEach((x,i)=>lines.push([B.checks[i],x?'已核实':'待核实']));
    if(last.screen){
      const m=last.screen;
      lines.push(['准静态试算','零偏航，以重心中值和三个假设磁场估算，不作通电依据'],['球壳 g',m.shell],
        ['条件','加速度 m/s²','前进阻力 N','壳力矩 N·mm','俯仰 °','滑移 °','单轮 N','后珠 N','头前珠 N',
         '头单后珠 N','反力全正数 /3','摩擦需求 μ','提醒'],...motionCSV(m.free),...motionCSV(m.loaded||[]));
    }
    lines.push(...last.warnings.map(t=>['提醒',t]),['备注',d.notes]);
    download('硅基彼岸-静态复核.csv','\ufeff'+lines.map(row=>row.map(safe).join(',')).join('\r\n')+'\r\n','text/csv;charset=utf-8');
    set('status','已请求导出摘要。完整读数请另外保存 JSON。');
  };
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=true}});
  render();
  if(location.hash==='#record')tab(true);
})();
