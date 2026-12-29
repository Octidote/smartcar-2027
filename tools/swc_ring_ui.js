(()=>{
  'use strict';
  const $=id=>document.getElementById(id),write=(id,s)=>$(id).textContent=s;
  const R=SWCRing,{samples,crc}=JSON.parse($('data').textContent);
  const esc=s=>String(s).replace(/[<>&"']/g,c=>({'<':'&lt;','>':'&gt;','&':'&amp;','"':'&quot;',"'":'&#39;'})[c]);
  const fmt=(n,k=2)=>Number.isFinite(n)?n.toFixed(k):'—';
  const sign=n=>n===null?'关灯':(n>0?'+':'')+n+'°';
  const item=(t,s)=>'<div>'+esc(t)+'<strong>'+esc(s)+'</strong></div>';
  const note=(s,caution=false)=>{$('note').className=caution?'warn':'help';write('note',s)};
  const total=()=>d.front?21:17;
  const state=q=>!q||q.problem?'waiting':q.issues.length?'bad':'good';
  const covers=['board','kind','mount','margin','condition','notes','front','confirmed'];
  let d=R.blank(),index=0,training=true,active=false,dirty=false,running=false,report;
  function plot(data){
    const colors={waiting:'#9eb2b1',bad:'#b64815',good:'#08705f'};
    let html='<svg viewBox="0 0 388 384" role="img" aria-label="顶视图，车头向右。绿色实心为达标，橙色有叉为需复核，灰色为空。">';
    const xy=(a,r)=>[194+r*Math.cos(a*Math.PI/180),180-r*Math.sin(a*Math.PI/180)];
    const label=(x,y,s,c='#25455a',size=12)=>
      `<text x="${x}" y="${y}" fill="${c}" font-size="${size}" text-anchor="middle">${esc(s)}</text>`;
    const line=(p,q,c,w=1)=>`<path d="M${p[0]} ${p[1]}L${q[0]} ${q[1]}" stroke="${c}" stroke-width="${w}"/>`;
    for(const radius of [74,124])html+=`<circle cx="194" cy="180" r="${radius}" fill="none" stroke="#b7c9c5"/>`;
    html+=line([64,180],[324,180],'#aac9c5')+line([194,54],[194,304],'#aac9c5');
    for(let i=0;i<8;i++){
      const a=(data.mount_deg||0)+45*i,p=xy(a,74),t=xy(a,87);
      html+=line(xy(a,60),p,'#3d5e70',2)+label(t[0],t[1]+4,'D'+(i+1),'#27464d',12);
    }
    for(let i=0;i<=16;i++){
      const q=data.rows[i],a=R.grid[i],s=state(q);
      const [x,y]=i?xy(a,124):[194,180],t=xy(a,154);
      const shape=s==='bad'?line([x-4,y-4],[x+4,y+4],'white',2)+line([x+4,y-4],[x-4,y+4],'white',2):
        s==='waiting'?`<circle cx="${x}" cy="${y}" r="5" fill="#f2f5f4"/>`:'';
      html+=`<circle cx="${x}" cy="${y}" r="10" fill="${colors[s]}"/>`+shape;
      html+=i?label(t[0],t[1]+4,sign(a)):label(x,y+29,'关灯',colors[s]);
    }
    html+=label(194,145,'车头向右 →','#183c48',13)+label(194,357,'俯视 · 16 档与关灯','#123c42',14);
    html+=label(194,379,'实心  达标　　  ×  复核　　 ○  待测','#455f65',13);
    return html+'</svg>';
  }
  function show(data){
    const rows=data.rows;
    const light=rows.slice(1).filter(q=>!q.problem);
    const dark=rows[0];
    const qualified=rows.slice(1,17).filter(q=>state(q)==='good').length;
    const focus=rows.slice(1).filter(q=>Math.abs(q.bearing_deg)<=10).sort((a,b)=>a.bearing_deg-b.bearing_deg);
    const judged=focus.filter(q=>state(q)==='good').length;
    const marked=data.flagged;
    const pending=rows.length-data.valid;
    write('step',training?'02　/　判读':'03　/　判读');
    const darkText=dark.problem?'未录':dark.hits+' / 250';
    const header=training?'合成示例':data.status==='incomplete'?'记录未完成':marked?'静态结果有异常':'已记录各档达到静态目标';
    write('title',header+' · '+data.kind);
    write('conditionInfo',data.board+'　'+data.condition+'　安装角 '+fmt(data.mount_deg)+'°'+(!training?'\n'+d.notes:''));
    $('plot').innerHTML=plot(data);
    $('kpi').innerHTML=item('全圈达标',qualified+' / 16')+item('正前附近',judged+' / '+focus.length)+
      item('关灯检出',darkText)+item('还需复核',pending?pending+' 档缺读数':data.status==='incomplete'?'核对条件':marked+' 档异常');
    const describe=q=>q.problem?esc(q.problem):q.issues.length?q.issues.map(k=>esc(R.messages[k])).join('、'):'达标';
    const failed=light.filter(q=>q.issues.length),missed=failed.filter(q=>!q.usable);
    const worst=light.filter(q=>q.p95!==null).sort((a,b)=>b.p95-a.p95)[0];
    const text=[];
    if(!dark.problem&&dark.hits)text.push('关灯出现检出，先检查遮光和背景源。最长连续 '+dark.longest_chain+' 窗。');
    if(missed.length)text.push('整档没有可用方向的角度有 '+missed.map(q=>sign(q.bearing_deg)).join('、')+'。先查光窗和相邻两路。');
    if(worst)text.push('可用窗中，'+sign(worst.bearing_deg)+' 这一档的 P95 最大，约 '+fmt(worst.p95)+'°。请结合可用率看。');
    if(pending)text.push('还有 '+pending+' 档待补。请核对原始 BIN、档位和误差依据。');
    if(!training&&!pending&&data.status==='incomplete')text.push('补齐证据说明，检查原始记录并勾选条件后才能导出整组。');
    const interference=rows.reduce((s,q)=>s+(q.interference||0),0);
    if(interference)text.push('共 '+interference+' 个窗口标为干扰。信号被拦下时可能没有方位报告。');
    const details=focus.map(q=>'<p><b>'+sign(q.bearing_deg)+'</b>　'+(q.problem?'待测':
      q.usable+' 窗　'+(q.p95===null?'无可用角':'P95 '+fmt(q.p95)+'°')+'　'+(q.issues.length?'复核':'达标'))+'</p>').join('');
    $('advice').innerHTML='<h3>车头附近</h3>'+details+text.map(s=>'<p class="helper">'+esc(s)+'</p>').join('');
    const headers=['方向','检出','可用','最长空窗','最长连续','偏差 °','P95 °','最大 °','干扰','结论'];
    $('report').innerHTML='<table class="folds"><thead><tr>'+headers.map(q=>'<th>'+q+'</th>').join('')+'</tr></thead><tbody>'+
      rows.map(q=>{
        const cells=q.problem?[sign(q.bearing_deg),...Array(8).fill('—'),describe(q)]:
          [sign(q.bearing_deg),q.hits,q.usable,q.longest_gap??'—',q.longest_chain,fmt(q.median_error),fmt(q.p95),fmt(q.worst),q.interference,describe(q)];
        return '<tr class="'+(state(q)==='bad'?'problem':'')+'">'+cells.map((v,j)=>'<td data-k="'+headers[j]+'"><span>'+v+'</span></td>').join('')+'</tr>';
      }).join('')+'</tbody></table>';
  }

  function targets(){
    $('labels').replaceChildren();
    for(let i=0;i<total();i++){
      const b=document.createElement('button');
      b.type='button';
      b.dataset.slot=String(i);
      const r=d.rows[i],q=report?.rows[i];
      b.className=state(q);
      b.setAttribute('aria-pressed',String(i===index));
      b.innerHTML='<b>'+sign(R.grid[i])+'</b><small>'+R.labels[i]+'</small><small>'+
        (q&&!q.problem?(q.issues.length?'复核':'达标'):r.hex?'补条件':'待测')+'</small>';
      b.onclick=()=>{index=i;syncSlot();targets()};
      $('labels').append(b);
    }
  }
  function syncSlot(){
    const r=d.rows[index],q=report?.rows[index];
    const tail=q&&!q.problem?(q.gap_windows?'　最长空窗在 '+q.gap_windows.join(' 到 '):'')+
      (q.worst_window?'　最大误差第 '+q.worst_window+' 窗':''):'';
    write('position',sign(R.grid[index])+'　'+R.labels[index]+'.bin');
    write('name',(r.hex?r.name+'　摘要前 12 位 '+r.sha.slice(0,12):'还没有原件')+tail);
    $('specific').disabled=index===0;
    $('specific').value=r.margin;
    $('clear').disabled=!r.hex;
  }
  function update(){
    $('work').hidden=training;
    $('sample').hidden=!training;
    $('back').hidden=!training||!active;
    $('training').hidden=training;
    $('export').disabled=true;
    $('exportNote').hidden=training;
    write('badge',training?'回放 · 合成数据':'静止记录 · 本地');
    report=null;
    if(training){
      show(samples[$('scenario').value]);
      return;
    }
    $('fitBox').hidden=d.kind!=='SWF1';
    const any=d.rows.some(r=>r.hex);
    $('kind').disabled=any||!!d.calibration;
    $('board').disabled=any||!!d.calibration;
    $('readFit').disabled=any;
    $('front').disabled=d.rows.slice(17).some(q=>q.hex);
    const ready=d.kind==='SWC1'||d.calibration!==null;
    $('take').disabled=$('many').disabled=!ready||!/^[A-Za-z0-9][A-Za-z0-9_-]{1,31}$/.test(d.board);
    const fit=d.calibration?.calibration;
    write('fitNote',fit?'板号 '+fit.board+'　'+fit.estimate_ppm+' ppm　CRC '+fit.profile_crc:'先填板号，再选镜像 JSON。');
    try{report=R.evaluate(d,crc)}
    catch(e){
      for(const id of ['kpi','advice','conditionInfo','plot','report'])write(id,'');
      write('title',e.message);
    }
    if(report){
      show(report);
      $('export').disabled=running||report.status==='incomplete';
    }
    targets();syncSlot();
  }
  function change(confirmed=false){
    dirty=true;
    if(!confirmed){d.confirmed=false;$('confirmed').checked=false}
    write('uploadNote','');note('已更新，记得保存进度。');
    update();
  }
  function fresh(q){
    write('uploadNote','');training=false;dirty=false;active=true;index=0;d=q;
    for(const k of covers){
      const p=$(k);p[p.type==='checkbox'?'checked':'value']=d[k];
    }
    update();
  }
  for(const k of covers)$(k).oninput=()=>{
    const el=$(k);
    d[k]=el[el.type==='checkbox'?'checked':'value'];
    if(index>=total())index=0;
    change(k==='confirmed');
  };
  $('specific').oninput=()=>{
    d.rows[index].margin=$('specific').value;
    change();
  };
  const discard=()=>!dirty||confirm('这组记录还没有保存。确定替换？');
  $('reset').onclick=()=>{if(discard()){fresh(R.blank());note('填板号、采样程序、工况和实测角度。先选关灯格。')}};
  $('training').onclick=()=>{training=true;update();note('电脑回放。原始进度仍保留在本页。')};
  $('scenario').onchange=update;
  $('back').onclick=()=>{training=false;update();note('已回到刚才的记录。')};
  $('next').onclick=()=>{
    for(let j=1;j<=total();j++){
      const i=(index+j)%total();if(!d.rows[i].hex){index=i;syncSlot();targets();return}
    }
    note('每档已有原件。检查误差、日志和判读结果。');
  };
  $('clear').onclick=()=>{
    if(!confirm('从当前进度移除这份记录？磁盘上的原件会保留。'))return;
    d.rows[index]=R.blank().rows[index];change();
  };
  function lock(on){
    running=on;$('editBlock').disabled=on;
    for(const id of ['training','load','back','reset','print'])$(id).disabled=on;
    $('export').disabled=on||training||!report||report.status==='incomplete';
  }
  const job=fn=>async(...args)=>{
    if(running)return;
    lock(true);
    try{await fn(...args)}catch(e){note('操作没有完成。'+e.message,true)}
    finally{lock(false)}
  };
  async function json(file){
    if(file.size>400000)throw Error('文件超过 400 kB');
    return JSON.parse(await file.text());
  }
  for(const [btn,field,op] of [
    ['load','json',async([file])=>{
      const q=await R.restore(await json(file),crc);
      if(discard()){fresh(q);note('已重新核对原始数据。请保留各份 BIN 和实物记录。')}
    }],
    ['readFit','fit',async([file])=>{
      if(file.size>40000)throw Error('镜像描述过大');
      const meta=await json(file);
      R.metadata(meta,d.board);
      d.calibration=meta;change();
    }],
    ['take','one',async([file])=>{await addFiles([file],false)}],
    ['many','group',async files=>{await addFiles(files,true)}],
  ]){
    $(btn).onclick=()=>$(field).click();
    $(field).onchange=job(async()=>{
      const files=Array.from($(field).files);$(field).value='';
      if(files.length)await op(files);
    });
  }
  async function addFiles(files,batch){
    if(files.length>42)throw Error('一次只选本组的原件');
    const slots=files.map(f=>batch?R.labels.findIndex(n=>n+'.bin'===f.name.toLowerCase()):index);
    let added=0;
    const errors=[];
    for(const [i,file] of files.entries()){
      const slot=slots[i];
      try{
        if(slot===-1||slot>=total())throw Error('文件名不在本组清单中');
        if(slots.indexOf(slot)!==slots.lastIndexOf(slot))throw Error('存在同名的多份记录，均未导入');
        if(batch&&d.rows[slot].hex)throw Error('已有记录，需单格手动替换');
        if(!batch&&d.rows[slot].hex&&!confirm('确认替换这一档的原始数据？'))return;
        if(file.size!==5096)throw Error('需要调试器读出的 5,096 字节');
        const other=R.labels.findIndex(n=>n+'.bin'===file.name.toLowerCase());
        if(other>=0&&other!==slot)throw Error('文件名表示另一档，请先核实');
        await R.insert(d,slot,file.name,new Uint8Array(await file.arrayBuffer()),crc);
        added++;
      }catch(e){errors.push(file.name+'　'+e.message)}
    }
    if(added)change();
    note(['新读取 '+added+' 份。原件请另行保留。',...errors].join('\n'),!!errors.length);
    write('uploadNote',$('note').textContent);$('uploadNote').className=$('note').className;
  }
  function download(blob,name){
    const a=document.createElement('a'),url=URL.createObjectURL(blob);
    a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),5000);
    note('已请求保存 '+name+'，请在下载文件夹确认。');
  }
  $('inputs').onclick=job(()=>download(new Blob([R.manifest(d)],{type:'text/csv;charset=utf-8'}),'inputs.csv'));
  $('save').onclick=job(async()=>{
    R.validate(d);
    download(new Blob([JSON.stringify(d)+'\n'],{type:'application/json'}),'硅基彼岸-八路进度.json');
    dirty=false;
  });
  $('export').onclick=job(async()=>{
    if(!training&&report&&report.status!=='incomplete'){
      download(await R.pack(d,crc),d.board+'-'+d.kind+'-八路方位.zip');dirty=false;
    }
  });
  $('print').onclick=()=>window.print();
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=''}});
  update();
})();
