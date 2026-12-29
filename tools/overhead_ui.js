(()=>{
  'use strict';
  const O=Overhead(geom),$=id=>document.getElementById(id),all=s=>[...document.querySelectorAll(s)];
  const set=(id,s)=>{$(id).textContent=s},html=(id,s)=>{$(id).innerHTML=s};
  const fmt=(v,n=2)=>Math.abs(v)<.5*10**-n?'0':v.toFixed(n);
  const deg=v=>fmt(v/O.rad,1)+'°';
  const meters=data=>data.map(([s,v])=>`<div><span>${s}</span><b>${v}</b></div>`).join('');
  let slip=1;
  function geometry(){
    const theta=+$('turn').value*O.rad,angle=+$('pitch').value*O.rad,k=+$('spin').value,dp=+$('dp').value*O.rad;
    const o=O.pivot(theta,angle,k,slip,dp);
    set('turnOut',deg(theta));set('pitchOut',deg(angle));set('spinOut',fmt(k));set('dpOut',deg(dp));
    $('pivotStill').setAttribute('aria-pressed',String(!slip));$('pivotRoll').setAttribute('aria-pressed',String(!!slip));
    const path=Array.from({length:41},(_,i)=>O.pivot(theta*i/40,angle,k,slip));
    const scale=Math.min(4,126/Math.max(.1,...path.map(q=>Math.hypot(q.dx,q.dy))));
    const x=230+o.dx*scale,y=184-o.dy*scale;
    html('pivot',`<svg viewBox="0 0 460 368" role="img" aria-label="车架转角 ${deg(theta)}，球心直线位移 ${fmt(Math.hypot(o.dx,o.dy))} 毫米" xmlns="http://www.w3.org/2000/svg">
      <defs><pattern id="dot" width="20" height="20" patternUnits="userSpaceOnUse"><circle cx="10" cy="4" r="1.3" fill="#42737b"/></pattern></defs>
      <rect x="15" y="35" width="430" height="292" fill="url(#dot)"/>
      <path d="M16 184H444M230 38V327" stroke="#648e93" stroke-dasharray="5 6"/>
      <text x="18" y="23" fill="#c9e2da" font-size="16">俯视 · X 向右，Y 向上</text>
      <text x="440" y="23" fill="#ffcb72" font-size="19" text-anchor="end">${deg(theta)}</text>
      <path d="M230 184h51l-9 -5m9 5l-9 5" stroke="#9db7d0" stroke-width="3.5" fill="none"/>
      <polyline points="${path.map(q=>[230+q.dx*scale,184-q.dy*scale].join(',')).join(' ')}" fill="none" stroke="#a0e9cf" stroke-width="5"/>
      <circle cx="230" cy="184" r="6" stroke="#9db7d0" fill="#133745" stroke-width="3"/>
      <g transform="translate(${x} ${y})rotate(${-theta/O.rad})">
        <path d="M0 -26V26 M0 0H46l-9 -6m9 6l-9 6" fill="none" stroke="#ffcb72" stroke-width="4" stroke-linecap="round"/>
        <path d="M-8 -27h16M-8 27h16" stroke="#ffcb72" stroke-width="7" stroke-linecap="round"/>
        <circle cx="0" cy="0" r="5" fill="#a0e9cf" stroke="#103841" stroke-width="1.5"/>
      </g>
      <path d="M22 345v6m0 -3h${scale*20}v-3" stroke="#bbdbdf" stroke-width="3"/>
      <text x="${33+scale*20}" y="354" fill="#cce7dc" font-size="16">20 mm</text>
      <text x="440" y="354" fill="#a0e9cf" font-size="16" text-anchor="end">${slip?'轮胎不侧滑':'球心不动'}</text>
    </svg>`);
    html('pstats',meters([['球心路径',fmt(Math.abs(o.left))+' mm'],['首尾直线距离',fmt(Math.hypot(o.dx,o.dy))+' mm'],
      ['单轮轴向相对位移',fmt(Math.abs(o.drag))+' mm'],['右轮减左轮的一半',fmt(o.halfDiff)+' mm']]));
    set('pcomment',`假设壳与地面不滑。球壳绕竖轴自转 ${deg(theta*k)}，相对转角 ${deg(theta*(1-k))}。两个按钮只改变轮胎与壳的约束。实际姿态、侧滑和地面阻力都需另测。`);
    set('pitchNote',`单看编码器的球心位移误差约 ${fmt(o.pitchError)} mm。正数为多算向前。`);
  }
  $('pivotStill').onclick=()=>{slip=0;geometry()};$('pivotRoll').onclick=()=>{slip=1;geometry()};
  for(const k of ['turn','pitch','spin','dp'])$(k).oninput=geometry;
  geometry();

  const C=$('stage'),ctx=C.getContext('2d'),L=$('loupe'),zoom=L.getContext('2d');
  const buffer=document.createElement('canvas'),reader=buffer.getContext('2d',{willReadFrequently:true});
  let d=O.example(),play=null,url=null,pending=null,loading=false,time=100,dirty=false;
  let aim=null,rim=[],marks=[],done=false,cal=null,calError='',draft=null;
  const msg=(s,good=false)=>{set('message',s);$('message').className=good?'help':'warn'};
  const problem=s=>{msg(s);set('status',s)};
  const safe=fn=>(...args)=>{try{fn(...args)}catch(e){problem(e.message)}};
  const live=()=>!d.practice&&play&&!loading;
  const incomplete=()=>!!(rim.length||marks.length||aim);
  const leave=()=>!dirty&&!incomplete()||confirm('未保存的取点会丢失。继续吗？');
  const change=(review=true)=>{
    dirty=true;if(review){d.verified=false;$('verified').checked=false}
    set('status','已修改。切换录像或关闭前先保存进度。');
  };
  const clean=()=>{aim=null;rim=[];marks=[];done=false;draft=null};
  function stop(){
    if(pending){pending.video.removeAttribute('src');URL.revokeObjectURL(pending.url);pending=null}
    if(play){play.onseeked=play.onerror=null;play.removeAttribute('src');play.load();play=null}
    if(url)URL.revokeObjectURL(url);
    url=null;loading=false;
  }
  const stageNames=['车架右','车架左','头部后','头部前'],letters='ABCDEF';
  const inputs=['condition','run','source','notes'];
  const intro=[[0,'矩形与复核点 · A 用场地坐标，E、F 从 A 量'],[8,'镜头、球径与误差 · 垂足用场地坐标'],
    [14,'标志 · 按实测的离地高度与两点距离'],[19,'总余量与静态偏角 · 包含透视偏差']];
  html('cal',intro.map(([j,title],i)=>`<h3 class="headroom">${title}</h3><div class="grid">${O.dims.slice(j,intro[i+1]?.[0]).map(([k,t])=>`<label>${t}<input id="i-${k}" type="text" inputmode="decimal" maxlength="32"></label>`).join('')}</div>`).join(''));
  html('condition',O.conditions.map((q,i)=>`<option value="${q}">${O.names[i]}</option>`).join(''));
  function sync(){
    for(const k of O.keys){$('i-'+k).value=d.cal[k];$('i-'+k).disabled=d.practice}
    for(const k of inputs){$(k).value=d[k];$(k).disabled=d.practice}
    $('verified').checked=d.verified;$('verified').disabled=d.practice;
    $('seek').max=d.duration;$('when').max=d.duration;
    $('save').disabled=d.practice;
    set('tagline',d.practice?'练习页使用合成点。打开自己的录像后，所有测量栏清空。':
      d.file+' · '+d.width+' × '+d.height+' · '+d.duration+' ms'+(play?'':' · 已恢复进度，请重新打开原视频'));
  }
  function fit(){
    cal=null;calError='';
    if(d.ref.length===6)try{cal=O.fit(d)}catch(e){calError=e.message}
  }
  function controls(){
    const calibrated=!!cal,on=!!live(),editing=!!draft;
    for(const id of ['next','prev','go','when','seek'])$(id).disabled=!d.practice&&!on||
      !d.practice&&(d.ref.length>0&&d.ref.length<6||editing);
    if(editing||incomplete())$('pose').disabled=$('head').disabled=true;
    $('put').disabled=$('enter').disabled=!on||!aim||d.ref.length===6&&(!cal||marks.length===4||!done&&rim.length>=96);
    $('undo').disabled=!on||(!incomplete()&&(!d.ref.length||d.frames.length>0||time!==d.refTime)&&!done);
    $('clear').disabled=!on||!incomplete()&&!done&&!editing;
    $('refreset').disabled=!on||!d.ref.length;
    $('find').disabled=!on||!calibrated||!aim||rim.length>0||done;
    $('done').disabled=!on||!calibrated||done||rim.length<8;
    $('commit').disabled=!on||!calibrated||marks.length!==4;
    for(const b of all('[data-dir]'))b.disabled=!on||!aim;
    set('tag',d.practice?'合成练习':editing?'编辑中':loading?'正在定位':'实测 · '+d.frames.length+' 帧');
    set('put',d.ref.length<6?'确认 '+letters[d.ref.length]:!done?'添加外缘点':marks.length<4?'确认'+stageNames[marks.length]:'方向已选');
    set('coord',aim?'u '+fmt(aim[0],1)+' · v '+fmt(aim[1],1):'点画面粗选，十字键微调');
    set('stamp',time+' ms');$('when').value=$('seek').value=time;
  }
  function paint(){
    if(C.width!==d.width||C.height!==d.height){C.width=d.width;C.height=d.height}
    const s=C.width/900;
    ctx.fillStyle='#163940';ctx.fillRect(0,0,d.width,d.height);
    const disk=([x,y],r,c)=>{ctx.fillStyle=c;ctx.beginPath();ctx.arc(x,y,r*s,0,Math.PI*2);ctx.fill()};
    const line=(a,b,c,w=2)=>{
      ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.lineWidth=w*s;ctx.strokeStyle=c;ctx.stroke();
    };
    const label=(p,t,c)=>{ctx.font='bold '+15*s+'px system-ui';ctx.fillStyle=c;ctx.fillText(t,p[0]+7*s,p[1]-6*s)};
    if(d.practice){
      for(let i=0;i<=10;i++)line([60+i*100,60],[60+i*100,700],'#35585f',1);
      for(let i=0;i<=6;i++)line([60,700-i*100],[1060,700-i*100],'#35585f',1);
      label([113,130],'合成练习 · 俯视','#f8d286');
      for(let i=0;i<4;i++)line(d.ref[i],d.ref[(i+1)%4],'#819b9b');
    }else if(play&&!loading)ctx.drawImage(play,0,0,C.width,C.height);
    else label([C.width*.31,C.height*.5],loading?'视频定位中':'选取同一个原视频继续','#faebd5');
    let saved=d.frames.find(p=>p.ms===time);
    if(d.practice&&!saved)saved=d.frames.reduce((a,b)=>Math.abs(b.ms-time)<Math.abs(a.ms-time)?b:a);
    if(d.practice&&saved){
      const points=saved.rim;ctx.fillStyle='#234c55';ctx.beginPath();
      for(const p of points)ctx.lineTo(...p);ctx.closePath();ctx.fill();
      for(let i=0;i<points.length;i++)line(points[i],points[(i+1)%points.length],'#a3d7da',1);
      const xs=saved.marks.slice(0,2);
      for(const p of xs){disk(p,17,'#0e2835');disk(p,11,'#377388')}
      const [a,b]=saved.marks.slice(2);
      disk([(a[0]+b[0])/2,(a[1]+b[1])/2],36,'#166e63');
      const x=692;
      label([x,240],'1   左右标志线','#85daff');label([x,275],'2   头部 D5 → D1','#ffcf78');
      label([x,310],'3   球壳外缘','#93ebc6');
      label([x,396],'拖动时间条看转动','#f2faf7');
    }
    if(d.practice||time===d.refTime)for(const [i,p] of d.ref.entries()){
      disk(p,4,'#ffc767');label(p,letters[i],'#ffcf78');
    }
    const points=saved&&!draft&&!rim.length?saved:{rim,marks};
    for(const p of points.rim)disk(p,2.7,'#64f4bb');
    for(let i=0;i<points.marks.length;i++){
      const p=points.marks[i],color=i<2?'#8be6ff':'#ffc463';
      if(i%2===1)line(points.marks[i-1],p,color,3);
      disk(p,5,color);label(p,['右','左','后','前'][i],color);
    }
    zoom.fillStyle='#0d3037';zoom.fillRect(0,0,L.width,L.height);
    if(aim&&live()){
      const [x,y]=aim;
      zoom.imageSmoothingEnabled=false;
      zoom.drawImage(play,x-15,y-15,30,30,0,0,L.width,L.height);
      zoom.strokeStyle='#ff5e52';zoom.lineWidth=2;zoom.beginPath();zoom.moveTo(90,32);zoom.lineTo(90,148);
      zoom.moveTo(32,90);zoom.lineTo(148,90);zoom.stroke();
      line([x-s*15,y],[x+s*15,y],'#ff4d4d');line([x,y-s*15],[x,y+s*15],'#ff4d4d');
    }
    controls();
  }
  function track(rows){
    const x=rows.map(q=>q.x),y=rows.map(q=>q.y),min=Math.min,max=Math.max;
    const xc=(max(...x)+min(...x))/2,yc=(max(...y)+min(...y))/2;
    const s=Math.min(9,335/Math.max(1,max(...x)-min(...x)),166/Math.max(1,max(...y)-min(...y)));
    const point=q=>[235+(q.x-xc)*s,143-(q.y-yc)*s],scale=([1,2,5,10,20,50,100,200,500,1000,2000].filter(n=>n*s<=100)).at(-1)||1;
    return `<svg viewBox="0 0 470 295" role="img" aria-label="按地面坐标显示球心轨迹和朝向">
      <text x="15" y="24" font-size="15" fill="#22576a">车架</text><text x="65" y="24" font-size="15" fill="#ac470d">外头</text>
      <text x="450" y="24" font-size="15" fill="#176e58" text-anchor="end">起点 ○　终点 ●</text>
      <polyline points="${rows.map(q=>point(q).join(',')).join(' ')}" stroke="#117461" fill="none" stroke-width="2.5"/>
      ${rows.map((q,i)=>{
        const [u,v]=point(q);
        return (i%Math.ceil(rows.length/10)===0||i===rows.length-1?[[q.body,'#22576a',34],[q.head,'#d9691b',23]].map(([a,c,l])=>
          `<path d="M${u} ${v}l${l*Math.cos(a)} ${-l*Math.sin(a)}" stroke="${c}" stroke-width="3" stroke-linecap="round"/>`).join(''):'')+
          `<circle cx="${u}" cy="${v}" r="${!i||i===rows.length-1?5:1.8}" fill="${i?'#12775d':'white'}" stroke="#12775d" stroke-width="1.5"/>`;
      }).join('')}
      <path d="M22 268v7m0 -3h${scale*s}v-4" stroke="#405c5b" stroke-width="2.5"/>
      <text x="${32+scale*s}" y="277" font-size="15" fill="#103841">${scale} mm</text>
    </svg>`;
  }
  function refresh(){
    fit();paint();
    html('stats','');html('trace','');set('terms','');
    let result=null,rows=[],reason='';
    try{result=O.review(d);rows=result.rows}catch(e){reason=e.message}
    if(result){
      const r=result;
      html('trace',track(r.rows));
      html('stats',meters([['首尾距离',fmt(r.separation)+' mm'],['车架净转角',deg(r.yaw)],
        ['累计左移',fmt(r.left)+' mm'],['最大头偏',fmt(r.tracking,1)+'°']]));
      set('terms','侧移分段余量合计 '+fmt(r.leftErr)+' mm。最大采样间隔 '+fmt(r.maxGap*1000,0)+' ms。仅含采样帧，不估算帧间峰值。左右来回可能抵消，另看分段记录。');
      set('report','共 '+rows.length+' 帧。E、F 复核最大 '+fmt(cal.err)+' mm，外缘最大残差 '+fmt(r.peak)+' mm。'+
        (r.timeOverlap?'相邻帧时间区间有重叠。':'')+(d.practice?'合成练习，不能导出实测。':''));
    }else set('report',d.ref.length<6?'请先完成地面六点定标。':reason);
    let error='';
    try{O.exportsCSV(d)}catch(e){error=e.message}
    $('pose').disabled=$('head').disabled=!!error||d.practice||!!draft||incomplete();
    set('outputNote',d.practice?'练习只演示数学关系，不生成实测文件。':error||'轨迹表给 align_odometry_video.py。头部表按试次合并，含静态和另测的过灯记录后再做全项验收。');
    const labels=['时间 ms','X mm','Y mm','车架 °','头部 °','偏差 °','左移 mm','操作'];
    html('log',d.frames.length?`<table class="folds"><thead><tr>${labels.map(s=>'<th>'+s+'</th>').join('')}</tr></thead><tbody>${d.frames.map((q,i)=>{
      let p=rows[i];
      if(!p&&cal)try{p=O.frame(cal,q)}catch{}
      const ops=d.practice?`<button data-goto="${i}">看</button>`:`<button data-goto="${i}">看</button> <button data-edit="${i}">改</button> <button data-del="${i}">删</button>`;
      const items=[q.ms,...(p?[fmt(p.x),fmt(p.y),deg(p.body),deg(p.head),deg(p.error)]:['待查','—','—','—','—']),
        result&&i?fmt(result.steps[i-1].left):'—',ops];
      return '<tr>'+items.map((v,j)=>`<td data-k="${labels[j]}">${v}</td>`).join('')+'</tr>';
    }).join('')}</tbody></table>`:'');
  }
  function hint(){
    if(d.practice){msg('练习示例。车架左转 90°，球心偏右，外头中途落后约 7°。可拖时间条，或打开真实视频重新取点。',true);return}
    if(!play){msg('已恢复数据。需要继续取点请打开同名原录像。');return}
    if(d.ref.length<6){msg('定标中。请在同一帧依次选择 '+letters.slice(d.ref.length).split('').join('、')+'，点画面后按确认或回车。',true);return}
    if(!cal){msg('定标未完成。'+calError+'。请检查上面的尺寸和误差。');return}
    if(!draft&&d.frames.some(q=>q.ms===time)){msg('此时刻已有记录。如需修改，请在下面记录表里点“改”。',true);return}
    if(!done)msg(rim.length?'已取 '+rim.length+' 个轮廓点。确认贴合后点“轮廓已核，选方向”。':'点画面中的大致球心，再找外缘。或逐点确认手选的轮廓。',true);
    else msg(marks.length<4?'请选 '+stageNames[marks.length]+' 标志，确认后继续。':'核对两条方向线，点击“保存这一帧”。',true);
  }
  function aimAt(p){
    if(!live()||!draft&&d.frames.some(q=>q.ms===time)||marks.length===4)return;
    aim=[Math.max(0,Math.min(d.width-.001,p[0])),Math.max(0,Math.min(d.height-.001,p[1]))];
    paint();
  }
  C.onclick=safe(e=>{
    const box=C.getBoundingClientRect();
    aimAt([(e.clientX-box.left)*C.width/box.width,(e.clientY-box.top)*C.height/box.height]);
  });
  function adjust(v){if(aim)aimAt([aim[0]+v[0],aim[1]+v[1]])}
  all('[data-dir]').forEach(b=>b.onclick=()=>adjust(b.dataset.dir.split(',').map(Number)));
  function put(){
    if(!aim||!live()||$('put').disabled)return;
    if(d.ref.length<6){
      if(!d.ref.length)d.refTime=time;
      d.ref.push(aim);change();aim=null;refresh();hint();return;
    }
    if(!cal)return;
    if(done)marks.push(aim);else rim.push(aim);
    aim=null;paint();hint();
  }
  $('put').onclick=$('enter').onclick=safe(put);
  C.onkeydown=safe(e=>{
    const map={ArrowUp:[0,-1],ArrowRight:[1,0],ArrowDown:[0,1],ArrowLeft:[-1,0]};
    if(map[e.key]){adjust(map[e.key]);e.preventDefault()}
    if(e.key==='Enter'){e.preventDefault();put()}
  });
  $('find').onclick=safe(()=>{
    if(!live()||!aim||!cal||done||rim.length)return;
    const r0=LampOutline.radius({project:(u,v)=>cal.at([u,v],cal.R)},aim,cal.D);
    const pad=Math.ceil(1.55*r0)+8,x=Math.max(0,Math.floor(aim[0]-pad)),y=Math.max(0,Math.floor(aim[1]-pad));
    const w=Math.min(C.width-x,2*pad),h=Math.min(C.height-y,2*pad);
    if(w*h>18000000||r0>2200)throw Error('球体在画面中过大，请手选外缘');
    buffer.width=w;buffer.height=h;reader.drawImage(play,x,y,w,h,0,0,w,h);
    const q=LampOutline.suggest(reader.getImageData(0,0,w,h),[aim[0]-x,aim[1]-y],r0);
    const pts=q.inliers.map(p=>[p.x+x,p.y+y]);
    const candidate=O.centre(cal,pts);
    rim=pts;aim=null;paint();
    msg('找到 '+rim.length+' 点，球面最大残差 '+fmt(candidate.peak)+' mm。逐段看绿点是否贴合外缘，确认后才取方向。',true);
  });
  $('done').onclick=safe(()=>{
    const pos=O.centre(cal,rim);
    done=true;aim=null;paint();
    msg('球心 ('+fmt(pos.x)+', '+fmt(pos.y)+') mm。请选车架右侧标记。',true);
  });
  $('undo').onclick=safe(()=>{
    if(!live())return;
    if(aim)aim=null;
    else if(marks.length)marks.pop();
    else if(done)done=false;
    else if(rim.length)rim.pop();
    else if(!d.frames.length&&d.ref.length){d.ref.pop();if(!d.ref.length)d.refTime=null;change();refresh()}
    paint();hint();
  });
  $('clear').onclick=safe(()=>{clean();refresh();hint()});
  $('refreset').onclick=safe(()=>{
    if(!confirm('将清掉六个定标点及已有的全部帧，保留尺寸栏。继续吗？'))return;
    d.ref=[];d.refTime=null;d.frames=[];clean();change();refresh();hint();
  });
  $('commit').onclick=safe(()=>{
    if(!live()||!cal||marks.length!==4||!done)return;
    const q={ms:time,rim,marks},result=O.frame(cal,q);
    if(!draft&&d.frames.some(p=>p.ms===time))throw Error('该时刻已存在，返回记录表修改');
    const frames=d.frames.filter(p=>p!==draft).concat(q).sort((a,b)=>a.ms-b.ms);
    O.validate({...d,frames});
    const i=frames.indexOf(q);
    if(i>0)O.between(O.frame(cal,frames[i-1]),result,cal);
    if(i+1<frames.length)O.between(result,O.frame(cal,frames[i+1]),cal);
    d.frames=frames;clean();change();refresh();
    msg('已记录 '+time+' ms。车架 '+deg(result.body)+'，头部 '+deg(result.head)+'。换下一个时刻。',true);
  });
  function move(t,edit=null){
    if(!Number.isFinite(t)||!Number.isSafeInteger(t))throw Error('填写整数毫秒');
    if(!d.practice&&(!live()||d.ref.length>0&&d.ref.length<6))throw Error('先在同一帧完成定标');
    if((incomplete()||draft)&&!confirm('离开这一帧会丢弃尚未保存的取点。继续吗？')){controls();return}
    clean();time=Math.max(0,Math.min(t,d.duration-1));
    if(edit){draft=edit;done=true;marks=edit.marks.slice();rim=edit.rim.slice()}
    if(d.practice){
      time=d.frames.reduce((v,q)=>Math.abs(q.ms-time)<Math.abs(v-time)?q.ms:v,d.frames[0].ms);
      paint();hint();return;
    }
    if(Math.abs(play.currentTime*1000-time)<.01&&play.readyState>=2){paint();hint();return}
    loading=true;play.currentTime=time/1000;paint();msg('正在定位，等待画面更新。',true);
  }
  for(const [id,n] of [['prev',-1],['next',1]])$(id).onclick=safe(()=>{
    const step=+$('jump').value;
    if(!Number.isSafeInteger(step)||step<1||step>60000)throw Error('步长填 1 到 60000 的整数');
    move(time+n*step);
  });
  $('go').onclick=safe(()=>move($('when').valueAsNumber));
  $('seek').oninput=()=>set('stamp',$('seek').value+' ms');
  $('seek').onchange=safe(()=>move(+$('seek').value));
  $('log').onclick=safe(e=>{
    const t=e.target.dataset;
    if(t.del!==undefined){
      if(d.practice||loading||draft||incomplete())throw Error('先处理当前帧再删除');
      if(!confirm('删除此帧吗？'))return;
      d.frames.splice(+t.del,1);change();refresh();hint();return;
    }
    const i=t.goto??t.edit;
    if(i===undefined)return;
    const q=d.frames[+i];move(q.ms,t.edit!==undefined?q:null);$('film').scrollIntoView();
  });
  for(const k of O.keys)$('i-'+k).oninput=()=>{
    d.cal[k]=$('i-'+k).value;change();refresh();hint();
  };
  for(const k of inputs)$(k).oninput=()=>{d[k]=$(k).value;change(k==='condition');refresh()};
  $('verified').onchange=()=>{d.verified=$('verified').checked;change(false);refresh()};
  function init(o){
    d=o;dirty=false;clean();time=d.practice?100:(d.frames[0]?.ms??d.refTime??0);
    sync();refresh();hint();set('status',d.practice?'练习不会混入实测。':'进度不含视频，请保留原件。');
  }
  $('example').onclick=safe(()=>{if(leave()){stop();init(O.example())}});
  $('open').onclick=()=>$('videoFile').click();
  $('videoFile').onchange=safe(e=>{
    const file=e.target.files[0];e.target.value='';if(!file)return;
    const attach=!d.practice&&!play;
    if(attach&&file.name!==d.file)throw Error('请选择对应原录像。另开新录像可先切换至练习。');
    if(!attach&&!leave())return;
    if(pending)URL.revokeObjectURL(pending.url);
    const src=URL.createObjectURL(file),v=document.createElement('video'),origin=d;
    pending={url:src,video:v};v.muted=true;v.playsInline=true;v.preload='auto';
    const fail=s=>{if(pending?.url===src){URL.revokeObjectURL(src);pending=null;problem(s)}};
    v.onerror=()=>fail('浏览器不能读取这份视频。请用可解码的原速本地文件。');
    v.onloadeddata=()=>{
      if(pending?.url!==src)return;
      try{
        if(origin!==d)throw Error('记录已改变，请重新选视频');
        const meta={file:file.name,width:v.videoWidth,height:v.videoHeight,duration:Math.round(v.duration*1000)};
        if(attach&&Object.keys(meta).some(k=>meta[k]!==d[k]))throw Error('视频尺寸、文件名或时长不同');
        const next=attach?d:{...O.blank(),...meta};
        O.validate(next);
        pending=null;stop();url=src;play=v;v.onloadeddata=null;
        v.onseeked=()=>{if(play===v){loading=false;paint();hint()}};
        v.onerror=()=>{if(play===v){stop();refresh();problem('解码失败，保存进度后重新载入原视频')}};
        init(next);
        if(time>0){
          loading=true;v.currentTime=time/1000;paint();
        }
        $('setupDetails').open=!attach;set('status','已打开 '+file.name+'。仅在本页读取。');
      }catch(error){fail(error.message)}
    };
    v.src=src;
  });
  $('restore').onclick=()=>$('jsonFile').click();
  $('jsonFile').onchange=async e=>{
    const file=e.target.files[0];e.target.value='';if(!file)return;
    try{
      if(file.size>9000000)throw Error('文件大于 9 MB');
      const q=JSON.parse(await file.text());O.validate(q);
      if(q.practice)throw Error('不能把练习恢复为实测');
      if(!leave())return;
      stop();init(q);
    }catch(err){problem('未恢复。'+err.message)}
  };
  function save(filename,body,type){
    const url=URL.createObjectURL(new Blob([body],{type})),a=document.createElement('a');
    a.href=url;a.download=filename;a.click();
    setTimeout(()=>URL.revokeObjectURL(url),30000);
    set('status','已请求下载 '+filename+'，请核对文件。');
  }
  $('save').onclick=safe(()=>{
    if(d.practice)return;
    if((draft||incomplete())&&!confirm('未按保存这一帧的取点不会写入文件。只保存已确认的帧吗？'))return;
    O.validate(d);save('俯拍转向进度.json',JSON.stringify(d),'application/json');dirty=false;
  });
  for(const [key,id,name] of [['video','pose','俯拍轨迹.csv'],['head','head','头部跟随单次.csv']])$(id).onclick=safe(()=>{
    if(draft||incomplete())throw Error('先处理未保存的帧');
    save(name,'\uFEFF'+O.exportsCSV(d)[key],'text/csv;charset=utf-8');
  });
  window.addEventListener('beforeunload',e=>{if(dirty||draft||incomplete()){e.returnValue='';e.preventDefault()}});
  init(d);
})();
