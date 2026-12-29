(()=>{
  'use strict';
  const $=id=>document.getElementById(id),set=(id,value)=>$(id).textContent=value;
  const M=JSON.parse($('model').textContent),L=LampPath(geom,Gap,Balance,M);
  const V=$('video'),C=$('canvas'),ctx=C.getContext('2d'),Z=$('detail'),z=Z.getContext('2d');
  const fmt=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'—';
  const esc=t=>String(t).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'})[c]);
  const note=(t,good=false)=>'<div class="'+(good?'help':'warn')+'">'+esc(t)+'</div>';
  const table=(labels,items,klass='folds')=>'<div class="data"><table class="'+klass+'"><thead><tr>'+
    labels.map(t=>'<th>'+esc(t)+'</th>').join('')+'</tr></thead><tbody>'+items.map(row=>'<tr>'+
      row.map((v,i)=>'<td data-k="'+esc(labels[i])+'">'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>';
  const msg=(t,g=false)=>{set('msg',t);$('msg').className=g?'help':'warn'};
  let d=L.demo(),active=0,time=0,cal=null,answer=null,aim=null,ready=false,changing=false,dirty=false;
  let current='',pending=null,attachDraft=false,added={},last=null;
  const clearAdded=()=>{added={};$('matched').checked=false};
  const marks=()=>d.slots[active].points;
  const okToLeave=()=>!dirty||confirm('取点或设置还没有导出。确认替换这份进度？');
  const safe=fn=>(...args)=>{try{fn(...args)}catch(e){msg(e.message);set('status',e.message);set('readout',e.message)}};
  const dirtyNow=()=>{dirty=true;set('status','有修改，请保存取点进度。')};
  let fitted;
  const clearFit=()=>{fitted=null;set('rimresult','')};
  const clearCursor=()=>{aim=null;clearFit();Z.hidden=true;set('readout','')};
  const arrows={left:[-1,0],right:[1,0],up:[0,-1],down:[0,1]};
  const letters='ABCDEF';
  for(const [id,names] of [
    ['dims',['左边 X','右边 X','底边 Z','顶边 Z','E 的 X','E 的 Z','F 的 X','F 的 Z'].map(q=>q+' / mm')],
    ['errors',['像素误差 / px','平面误差 / mm','步长上限 / mm','帧间坡角余量 / °']],
    ['names',['第 1 轮原始编号','第 2 轮原始编号','第 3 轮原始编号']]]){
    $(id).insertAdjacentHTML('beforeend',names.map((v,i)=>'<label>'+v+'<input id="'+id+i+
      (id==='names'?'" maxlength="80">':'" inputmode="decimal" maxlength="24">')+'</label>').join(''));
  }
  const fields=['tag','basis','confirmed',...d.dimensions.map((_,i)=>'dims'+i),...d.errors.map((_,i)=>'errors'+i),
    ...d.slots.map((_,i)=>'names'+i)];
  function sync(inward){
    for(const id of fields){
      const kind=id.slice(0,-1),i=Number(id.at(-1));
      let obj=d,key=id;
      if(kind==='dims'){obj=d.dimensions;key=i}
      if(kind==='errors'){obj=d.errors;key=i}
      if(kind==='names'){obj=d.slots[i];key='name'}
      const el=$(id),prop=el.type==='checkbox'?'checked':'value';
      if(inward)obj[key]=el[prop];else el[prop]=obj[key];
      el.disabled=d.practice;
    }
  }
  for(const id of fields)$(id).oninput=safe(()=>{sync(true);clearAdded();clearFit();dirtyNow();refresh()});
  function plot(r){
    const W=$('summary').clientWidth<560?342:890,H=252,left=44,end=W-19,base=206;
    const colors=['#14755f','#956421','#325890'];
    const all=r.tracks.flatMap(t=>t.points);
    const lo=Math.min(...all.map(p=>p.lo)),hi=Math.max(...all.map(p=>p.hi));
    const floor=Math.floor(Math.min(...all.map(p=>p.bottom)))-1,roof=Math.ceil(Math.max(...all.map(p=>p.top)))+1;
    const x=q=>left+(end-left)*(q-lo)/(hi-lo),z=q=>base-(base-31)*(q-floor)/(roof-floor);
    let svg='<svg class="graph" viewBox="0 0 '+W+' '+H+'" role="img" aria-label="标尺范围内三组球心高度和各自最陡一段"><g fill="#25424c" font-size="12">';
    for(let i=0;i<=4;i++){
      const h=floor+(roof-floor)*i/4;
      svg+=`<path d="M${left} ${z(h)}H${end}" stroke="#d3e5df"/><text x="${left-6}" y="${z(h)+4}" text-anchor="end">${fmt(h,1)}</text>`;
    }
    for(const v of [-130,0,130]){
      svg+=`<path d="M${x(v)} 30V${base}" stroke="#84a8a5" stroke-dasharray="4 4"/><text x="${x(v)}" y="223" text-anchor="middle">${v===0?'灯心':v}</text>`;
    }
    svg+='<text x="7" y="17">Z mm</text><text x="'+end+'" text-anchor="end" y="245">X mm</text>';
    r.tracks.forEach((t,k)=>{
      const list=v=>v.map(p=>fmt(x(p.x))+','+fmt(z(p.z))).join(' '),peak=t.points.slice(t.peak-1,t.peak+1);
      svg+=`<polyline points="${list(t.points)}" fill="none" stroke="${colors[k]}" stroke-width="1.8" stroke-dasharray="${['none','8 2','3 5'][k]}"/>
      <polyline points="${list(peak)}" fill="none" stroke="#bd4b19" stroke-width="4"/><text x="${W-224+k*73}" y="17" fill="${colors[k]}">━ 第 ${k+1} 轮</text>`;
    });
    return svg+'</g></svg>';
  }
  function extra(){
    const enables=answer&&!d.practice&&$('matched').checked;
    $('matched').disabled=d.practice||!answer;
    $('loadGap').disabled=$('loadBalance').disabled=!enables;
    $('drop').disabled=!added.gap&&!added.mass;
    set('events','');set('forces','');
    if(!enables)return;
    if(added.gap)try{
      const rows=L.compareGap(d,answer,added.gap);
      $('events').innerHTML='<h3>同一路径的三次触发</h3>'+table(['轮次','抬升样点 X','灭灯 X 范围','失锁距离上界','已采抬升上界','事件先后'],
        rows.map(t=>[esc(t.trial),fmt(t.sample,1),fmt(t.xMin,1)+' 至 '+fmt(t.xMax,1),
          fmt(t.gap,1),fmt(t.climb),esc(t.state)+'<br>'+esc(t.when)]))+
        '<p class="tip">以上单位均为 mm。位置 X 按灯心前为负。失锁距离上界取最后锁定到首次确认熄灭的跨度，计入两端误差。抬升只统计在最迟可能灭灯位置之前或与它重叠的样点。</p>';
    }catch(e){$('events').innerHTML=note('压灯记录未合并。'+e.message)}
    if(added.mass)try{
      const m=L.compareLoad(answer,added.mass);
      $('forces').innerHTML='<h3>以本组坡角上界试算 · '+esc(m.tag)+'</h3>'+
        (!m.ready?note('轮压页仍有未确认条件或接触异常。这里只比较称重和坡角，先解决实物问题。'):'')+
        table(['阻力 N','所需力矩 N·mm','六点反力全正','估算摩擦需求 μ','抬升与阻力做功 mJ'],
          m.result.map(({row:r,drag,energy})=>[fmt(drag,3),fmt(r.req.torque,1),r.contacts+'/3',
            fmt(r.worstMu,3),energy.map(t=>fmt(t.work*1000,1)).join(' / ')]))+
        note('按输入质量，0.18 和 0.30 m/s 的理想动能约为 '+m.result[0].reference.map(x=>fmt(1000*x,1)).join('、')+
          ' mJ。上表末列依次是三轮不加驱动力时已采样点的最大能量需求估计，起点为各轮第一点。未计打滑、变形和传动损耗。不能从这里推算冲灯速度。')+
        '<p class="tip">使用称重中值与三档假设磁场，坡角与质量误差不能互相抵消。0/3 表示没有算例同时支持稳态姿势和六点接触。只检查直线接触，未验证电机或地面抓地。</p>';
    }catch(e){$('forces').innerHTML=note('轮压记录未合并。'+e.message)}
  }
  function summary(){
    answer=null;set('graph','');
    try{
      const r=L.review(d);
      $('summary').innerHTML='<div class="summary gap">'+[['含帧间余量的最大坡角',fmt(r.grade)+'°'],
        ['标尺最大偏差',fmt(r.c.err,3)+' mm'],['已采集球心',r.tracks.reduce((s,t)=>s+t.points.length,0)+' 个']]
        .map(([k,v])=>'<span>'+k+'<strong>'+v+'</strong></span>').join('')+'</div>'+
        table(['轮次','抬升区间 mm','上坡割线 °','最陡点对','时段 ms','抬升样点 X / mm'],
          r.tracks.map(t=>[esc(t.trial),t.rise.map(x=>fmt(x)).join(' 至 '),fmt(t.angle),t.peak+' → '+(t.peak+1),
            t.points[t.peak-1].time+' – '+t.points[t.peak].time,fmt(t.points[t.above].x,1)]))+
        note((d.practice?'练习 · 纯合成，不能导出实测。':'三轮取点齐全。')+'橙色标出各轮最大的上坡割线，横轴是位置。蓝、绿和棕线重合时可展开点表核对。',true);
      $('graph').innerHTML=plot(r);answer=r;
    }catch(e){$('summary').innerHTML=note(e.message)}
    for(const key of ['refCsv','trackCsv','gradeJson'])$(key).disabled=!answer||d.practice;
    extra();
  }
  function controls(){
    const drawing=d.ref.length<6,selecting=ready&&!changing&&!d.practice;
    $('seek').max=d.duration;$('seek').value=time;
    const fixed=drawing&&d.ref.length;
    for(const id of ['seek','forward','back'])$(id).disabled=!selecting||!!fixed;
    $('od').disabled=!selecting||drawing||!cal;
    $('outline').disabled=$('od').disabled||(!aim&&!marks().length)||time<=d.refMs;
    for(const key of Object.keys(arrows))$(key).disabled=!aim||!selecting;
    $('insert').disabled=!aim||!selecting||!drawing&&!cal;
    $('insert').textContent=drawing?'确认 '+letters[d.ref.length]+' 点':'确认球心';
    $('edit').disabled=d.practice||changing||!d.ref.length;
    $('undo').disabled=d.practice||changing||!d.ref.length||
      (!marks().length&&d.slots.some(q=>q.points.length));
    $('undo').textContent=drawing||!marks().length?'撤销标定点':'撤销本轮上一点';
    for(let i=0;i<3;i++){
      const b=$('slot'+i);
      b.disabled=drawing;
      b.setAttribute('aria-pressed',i===active?'true':'false');
      b.textContent='第 '+(i+1)+' 轮 · '+d.slots[i].points.length;
    }
    $('save').disabled=d.practice;
    set('prompt',d.practice?'练习示例，横向坐标已校准':drawing?'选 '+letters[d.ref.length]+' · '+['左下','右下','右上','左上','内部核对点','内部核对点'][d.ref.length]:
      '第 '+(active+1)+' 轮 · 标记球心');
    set('stamp',changing?'正在定位…':time+' / '+d.duration+' ms');
    set('nudge',d.practice?'真实录像中，在画面上点选球心。':!ready?'仅查看记录，选原视频可继续。':
      drawing?'标尺六点用同一画面':'X 向右增加，先取距灯心 170 mm 以外的平地。');
    $('attach').textContent=!d.practice&&!ready?'重连原视频':'打开本地视频';
    $('example').textContent=d.practice?'恢复练习示例':'另看练习结果';
    set('filename',d.practice?'以宽 260 mm、高 15 mm 的理想球冠练习，三轮各 45 点。':
      d.file+'　'+d.width+' × '+d.height+'　'+fmt(d.duration/1000,2)+' s');
    set('mode',d.practice?'练习 · 合成数据':'本机视频 · 断电记录');
  }
  function showLog(){
    set('logtip','第 '+(active+1)+' 轮 · 查看 '+marks().length+' 个已保存点');
    $('log').innerHTML=marks().length?table(['序号','时刻 ms','X mm','Z mm','操作'],
      marks().map(([stamp,u,v],i)=>{
        let xy;
        try{xy=L.project(cal,[stamp,u,v])}catch{}
        return [i+1,stamp,fmt(xy?.x),fmt(xy?.z),d.practice?'示例':
          '<button class="mini" data-go="'+i+'">看</button> <button class="mini" data-del="'+i+'">删</button>'];
      }),''):'还没有球心读数。';
  }
  function circle(x,y,r,color,width=2){
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.arc(x,y,r,0,2*Math.PI);ctx.stroke();
  }
  function paint(){
    if(C.width!==d.width||C.height!==d.height){C.width=d.width;C.height=d.height}
    const scale=d.width/980;
    if(d.practice){
      ctx.fillStyle='#123943';ctx.fillRect(0,0,d.width,d.height);
      ctx.strokeStyle='#618890';ctx.lineWidth=1;
      for(let x=20;x<C.width;x+=100){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,550);ctx.stroke()}
      ctx.fillStyle='#95aeb1';ctx.fillRect(0,550,1440,4);
      ctx.fillStyle='#ffcd76';ctx.beginPath();ctx.moveTo(460,550);ctx.quadraticCurveTo(720,489,980,550);ctx.closePath();ctx.fill();
      const [t,u,v]=marks()[12];
      circle(u,v,240,'#a0e9cf',4);circle(u,v,11,'#ffca60',5);
      ctx.fillStyle='#f1fbf7';ctx.font='bold 26px system-ui';ctx.fillText('示意 · 球心',u-62,v-30);
      ctx.font='24px system-ui';ctx.fillText('向右推进　→',920,236);
      ctx.fillText('灯心',692,588);
    }else if(ready)ctx.drawImage(V,0,0,C.width,C.height);
    else{
      ctx.fillStyle='#153c41';ctx.fillRect(0,0,C.width,C.height);
      ctx.font='bold '+21*scale+'px system-ui';ctx.fillStyle='#ffffff';ctx.fillText('选择原录像，继续取点',C.width*.38,C.height*.4);
    }
    if(!d.practice&&ready&&!d.ref.length&&!aim)return;
    for(const [,u,v] of marks())circle(u,v,3.7*scale,'#f7c569',2*scale);
    if(!cal||time===d.refMs||d.practice){
      d.ref.forEach(([u,v],i)=>{
        ctx.fillStyle='#ffecb0';ctx.font='bold '+19*scale+'px system-ui';
        ctx.fillText(letters[i],u+8*scale,v+8*scale);circle(u,v,5*scale,'#ffecb0',2*scale);
      });
    }
    if(!aim||d.practice||!ready||changing)return;
    const [u,v]=aim;
    if(fitted){
      const stroke=Math.max(1.5,scale*1.65,C.width/Math.max(120,C.clientWidth));
      circle(u,v,fitted.r,'#00393a',stroke*2.6);
      circle(u,v,fitted.r,'#1affdf',stroke);
      for(const p of fitted.inliers)circle(p.x,p.y,1.6*scale,'#063c37',2.5*scale);
      for(const p of fitted.inliers)circle(p.x,p.y,1.6*scale,'#bbfff4',scale);
    }
    const side=60;
    z.fillStyle='#163f46';z.fillRect(0,0,192,192);
    z.imageSmoothingEnabled=false;
    z.drawImage(V,u-side/2,v-side/2,side,side,0,0,192,192);
    Z.hidden=!!fitted;
    Z.style.left=u>d.width*.6?'9px':'auto';Z.style.right=u>d.width*.6?'auto':'9px';
    for(const [gc,x,y,r] of [[ctx,u,v,18*scale],[z,96,96,52]]){
      gc.lineWidth=r/17;gc.strokeStyle='#fecc4f';gc.beginPath();
      gc.moveTo(x-r,y);gc.lineTo(x+r,y);gc.moveTo(x,y-r);gc.lineTo(x,y+r);gc.stroke();
      gc.strokeStyle='#142729';gc.beginPath();gc.arc(x,y,r/2,0,2*Math.PI);gc.stroke();
    }
    let title='像素 '+fmt(u,1)+'，'+fmt(v,1);
    if(cal)try{const r=L.project(cal,[time,u,v]);title+='　X '+fmt(r.x)+'　Z '+fmt(r.z)+' mm'}catch(e){title+='　'+e.message}
    set('readout',title);
  }
  function refresh(){
    cal=null;
    try{
      cal=L.calibrate(d);
      set('calibration','标尺独立核对误差 '+fmt(cal.err,3)+' mm。X 沿前进方向增加，压灯页的距离等于 −X。');
    }catch(e){set('calibration',e.message)}
    controls();showLog();summary();paint();
  }
  function move(t){
    if(!ready||d.practice||changing||d.ref.length>0&&d.ref.length<6)return;
    if(!Number.isFinite(t))throw Error('检查跳转时刻');
    const value=Math.min(d.duration,Math.max(0,Math.round(t)));
    if(time===value)return;
    clearCursor();changing=true;controls();V.currentTime=value/1000;
  }
  function add(){
    if(!ready||changing||!aim||d.practice)return;
    if(d.ref.length<6){
      if(!d.ref.length)d.refMs=time;
      d.ref.push(aim);last=null;
    }else{
      if(!cal)throw Error($('calibration').textContent);
      if(time<=d.refMs)throw Error('先定位到移走标尺之后的画面，再取球心。');
      const p=[time,...aim],now=L.project(cal,p);
      if(marks().length>=1000)throw Error('每轮最多 1000 个点');
      const next=marks().findIndex(q=>q[0]>=time),i=next<0?marks().length:next;
      if(marks()[i]?.[0]===time)throw Error('同一时刻只能取一个球心');
      if(i>0&&L.project(cal,marks()[i-1]).hi>=now.lo||
         i<marks().length&&L.project(cal,marks()[i]).lo<=now.hi)
        throw Error('位置未向右前进，或读数之间无法区分。请移动录像或检查标记。');
      marks().splice(i,0,p);last=p;
    }
    dirtyNow();clearAdded();clearCursor();refresh();
    if(d.ref.length===6&&!cal)set('readout',$('calibration').textContent);
    if(cal)$('dimensions').open=false;
  }
  function locate(x,y){
    clearFit();
    aim=[x,y].map((n,i)=>Math.min((i?d.height:d.width)-1,Math.max(0,n)));
    controls();paint();
  }
  $('od').oninput=()=>{clearFit();paint()};
  const buffer=document.createElement('canvas'),reader=buffer.getContext('2d',{willReadFrequently:true});
  $('outline').onclick=safe(()=>{
    clearFit();
    if(!cal||!ready||changing||d.practice)return;
    const previous=marks().reduce((best,p)=>!best||Math.abs(time-p[0])<Math.abs(time-best[0])?p:best,null);
    const start=aim||previous?.slice(1);
    if(!start)return;
    try{
      const diameter=$('od').value.trim();
      const r0=LampOutline.radius(cal,start,/^\d+(?:\.\d*)?$/.test(diameter)?Number(diameter):NaN);
      // Read a local crop, not a second full 4K or 8K frame.
      const pad=Math.ceil(1.55*r0)+10;
      const x=Math.max(0,Math.floor(start[0]-pad)),y=Math.max(0,Math.floor(start[1]-pad));
      const w=Math.min(C.width-x,2*pad),h=Math.min(C.height-y,2*pad);
      if(w*h>18000000||r0>2200)throw Error('球的像素尺寸过大，请手动取点。');
      buffer.width=w;buffer.height=h;
      reader.drawImage(V,x,y,w,h,0,0,w,h);
      const found=LampOutline.suggest(reader.getImageData(0,0,w,h),[start[0]-x,start[1]-y],r0);
      const xy=[found.x+x,found.y+y];
      L.project(cal,[time,...xy]);
      aim=xy;
      for(const p of found.inliers){p.x+=x;p.y+=y}
      fitted=found;
      set('rimresult','外缘候选 · '+found.count+'/'+found.total+' 个方向贴合，中位残差 '+fmt(found.med)+' px。请肉眼确认。');
    }catch(e){set('rimresult',e.message+'。未替换原选点。')}
    controls();paint();
  });
  C.onclick=safe(e=>{
    if(d.practice||changing||!ready)return;
    const r=C.getBoundingClientRect();
    locate((e.clientX-r.left)*C.width/r.width,(e.clientY-r.top)*C.height/r.height);
  });
  for(const [key,[x,y]] of Object.entries(arrows))$(key).onclick=safe(()=>{
    if(aim&&ready&&!changing&&!d.practice)locate(aim[0]+x,aim[1]+y);
  });
  C.onkeydown=safe(e=>{
    if(d.practice||!ready||changing)return;
    if(e.key==='Enter'){e.preventDefault();add();return}
    if(e.key==='Escape'){clearCursor();controls();paint();return}
    const step=e.key.startsWith('Arrow')?arrows[e.key.slice(5).toLowerCase()]:null;
    if(!step)return;
    e.preventDefault();
    const start=aim||[C.width/2,C.height/2];
    locate(...start.map((q,i)=>q+step[i]*(e.shiftKey?5:1)));
  });
  $('insert').onclick=safe(add);
  $('seek').oninput=()=>set('stamp','定位 '+$('seek').value+' ms');
  $('seek').onchange=safe(()=>move(+$('seek').value));
  for(const [id,sign] of [['back',-1],['forward',1]])$(id).onclick=safe(()=>{
    const step=+$('jump').value;
    if(!Number.isSafeInteger(step)||step<1||step>120000)throw Error('步长填 1 到 120000 的整数');
    move(time+sign*step);
  });
  $('log').onclick=safe(e=>{
    const {go,del}=e.target.dataset;
    if(d.practice)return;
    if(go!==undefined)move(marks()[+go][0]);
    if(del!==undefined){
      marks().splice(+del,1);last=null;clearAdded();dirtyNow();refresh();
    }
  });
  $('undo').onclick=safe(()=>{
    if(d.practice)return;
    if(marks().length)marks().splice(last&&marks().includes(last)?marks().indexOf(last):marks().length-1,1);
    else if(!d.slots.some(q=>q.points.length)){
      if(d.ref.length===6&&ready)move(d.refMs);
      d.ref.pop();if(!d.ref.length)d.refMs=null;
    }
    last=null;clearAdded();clearCursor();dirtyNow();refresh();
  });
  $('edit').onclick=safe(()=>{
    if(d.practice||!confirm('重新标定会清除本页六个标记和三个轮次的球心坐标。确定继续？'))return;
    d.ref=[];d.refMs=null;
    for(const q of d.slots)q.points=[];
    d.confirmed=false;$('confirmed').checked=false;
    active=0;last=null;clearAdded();clearCursor();dirtyNow();refresh();$('dimensions').open=true;
  });
  for(let j=0;j<3;j++)$('slot'+j).onclick=safe(()=>{
    active=j;last=null;clearCursor();refresh();
    if(d.practice){time=marks()[12][0];controls()}
  });
  function detach(){
    ready=false;changing=false;
    if(current){V.removeAttribute('src');V.load();URL.revokeObjectURL(current);current=''}
  }
  function init(q){
    d=q;dirty=false;last=null;active=0;time=d.practice?d.slots[0].points[12][0]:0;
    $('od').value='';clearAdded();clearCursor();sync(false);refresh();
    $('dimensions').open=!d.practice&&!cal;
    set('status',d.practice?'练习数据不可导出。真实录像可保存取点进度。':'只有全部三轮有效时才可导出坡度。草稿随时能存。');
  }
  $('example').onclick=safe(()=>{
    if(!okToLeave())return;
    detach();init(L.demo());msg('这是合成示例。先看三轮曲线，再选自己的录像。');
  });
  const localJSON=(id,button,operation)=>{
    const el=$(id);
    $(button).onclick=()=>el.click();
    el.onchange=async()=>{
      const f=el.files[0];el.value='';if(!f)return;
      try{
        if(f.size>500000)throw Error('文件超过 500 kB');
        const q=JSON.parse(await f.text());operation(q);
      }catch(e){msg('没有载入。'+e.message);set('status','没有载入。'+e.message)}
    };
  };
  localJSON('json','restore',q=>{
    L.validate(q);if(q.practice)throw Error('不能恢复练习数据为实测');
    if(!okToLeave())return;
    detach();init(q);msg('进度已恢复。选同名、同尺寸、同长度的原视频继续。若需要另开一次，先切到练习。',true);
  });
  $('attach').onclick=()=>$('file').click();
  $('file').onchange=safe(e=>{
    const file=e.target.files[0];e.target.value='';if(!file)return;
    attachDraft=!d.practice&&!ready&&!!d.file;
    if(attachDraft&&file.name!==d.file)throw Error('请选择进度对应的原视频。换新录像时先切到练习示例。');
    if(!attachDraft&&!okToLeave())return;
    // Test decoding off screen before replacing a live source.
    if(pending){URL.revokeObjectURL(pending.url);pending=null}
    const test=document.createElement('video'),url=URL.createObjectURL(file);
    pending={url,test};test.muted=true;test.playsInline=true;
    const reset=message=>{if(pending?.url===url){URL.revokeObjectURL(url);pending=null;msg(message)}};
    test.onerror=()=>reset('无法解码，换浏览器支持的原速视频。');
    const origin=d;
    test.onloadeddata=()=>{
      if(pending?.url!==url)return;
      try{
        if(origin!==d)throw Error('已切换记录，请重选视频');
        const common={file:file.name,width:test.videoWidth,height:test.videoHeight,duration:Math.round(test.duration*1000)};
        if(attachDraft&&Object.entries(common).some(([k,v])=>d[k]!==v))throw Error('画面或时长不符，进度未变');
        const q=attachDraft?d:{...L.blank(),...common};
        L.validate(q);
        test.removeAttribute('src');test.load();pending=null;detach();current=url;
        const prev=dirty;
        init(q);dirty=attachDraft&&prev;
        V.src=url;V.load();
        msg(attachDraft?'已匹配名称、画面和时长，请复查确为原录像。':'先拖到标尺画面，核对实际尺寸，依次点击 A 到 F。',true);
      }catch(e){reset(e.message)}
    };
    test.src=url;test.load();
  });
  V.onloadeddata=safe(()=>{
    if(!current||V.currentSrc!==current)return;
    ready=true;time=Math.round(V.currentTime*1000);changing=false;
    if(d.ref.length&&d.refMs!==time){
      changing=true;V.currentTime=d.refMs/1000;
    }
    refresh();
  });
  V.onseeked=safe(()=>{
    if(!ready||V.currentSrc!==current)return;
    changing=false;time=Math.round(V.currentTime*1000);controls();paint();
  });
  V.onerror=()=>{if(current){detach();controls();msg('解码暂停。可另存进度并重试原视频。')}};
  $('matched').onchange=()=>{if(!$('matched').checked)clearAdded();extra()};
  localJSON('gapFile','loadGap',q=>{
    if(!answer||!$('matched').checked)throw Error('请先核对同一试件');
    added.gap=q;extra();
  });
  localJSON('forceFile','loadBalance',q=>{
    if(!answer||!$('matched').checked)throw Error('请先核对同一试件');
    added.mass=q;extra();
  });
  $('drop').onclick=()=>{clearAdded();extra()};
  function download(name,value,type='application/json'){
    const a=document.createElement('a'),url=URL.createObjectURL(new Blob([value],{type}));
    a.href=url;a.download=name;a.click();
    setTimeout(()=>URL.revokeObjectURL(url),5000);
    set('status','已请求保存 '+name+'，请在下载文件夹确认。');
  }
  $('save').onclick=safe(()=>{
    if(d.practice)return;
    L.validate(d);
    download('硅基彼岸-过灯侧拍-取点.json',JSON.stringify(d)+'\n');dirty=false;
  });
  for(const [k,id] of ['refCsv','trackCsv'].entries())$(id).onclick=safe(()=>{
    const pair=L.exportsCSV(d,answer);
    download('过灯侧拍-'+(k?'球心':'标尺')+'.csv',pair[k],'text/csv;charset=utf-8');
  });
  $('gradeJson').onclick=safe(()=>{
    if(answer&&!d.practice)download('过灯侧拍-坡度.json',JSON.stringify(answer.report,null,2)+'\n');
  });
  $('print').onclick=()=>window.print();
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=''}});
  window.addEventListener('resize',()=>{if(answer)$('graph').innerHTML=plot(answer)});
  init(d);msg('练习数据，未使用实车。固定手机拍一段含标尺和三次慢推的录像，再点“打开本地视频”。');
})();
