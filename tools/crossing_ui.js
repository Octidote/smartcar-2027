(()=>{
  'use strict';
  const $=id=>document.getElementById(id), R=CrossingRecord,C=CrossingReview,L=DriveBudget;
  const {current,trial}=INPUTS,reader=LampPath(geom,Gap,null,null);
  let base={...L.q0},source='默认估重',result=null,profile=null,uploaded=null,extra=null;
  const fmt=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'—';
  const signed=(x,n=2)=>(x>0?'+':'')+fmt(x,n);
  const pair=(a,n=2)=>a.map(x=>fmt(x,n)).join(' 至 ');
  const txt=(id,text)=>{$(id).textContent=text};
  const message=(id,s,bad=false)=>{txt(id,s);$(id).classList.toggle('invalid',bad)};
  const choices=(el,list)=>{for(const [value,title] of Object.entries(list))el.add(new Option(title,value))};
  const fields=Object.keys(R.fields);
  function setFields(obj){
    for(const [id,val] of Object.entries(obj))$(id).value=val;
  }
  const read=()=>Object.fromEntries(fields.map(k=>[k,$(k).value]));
  const entries=()=>Array.from({length:3},(_,i)=>Object.fromEntries(['ref','stage','lamp'].map(k=>[k,$(k+i).value])));
  const d=(el,x)=>el.insertCell().textContent=x;
  function table(id,lines){
    const body=$(id);body.replaceChildren();
    for(const [selected,...line] of lines){
      const tr=body.insertRow();tr.classList.toggle('selected',!!selected);
      for(const cell of line)d(tr,cell);
    }
  }
  function setRows(rows){
    rows.forEach((row,i)=>{for(const k of ['ref','stage','lamp'])$(k+i).value=row[k]});
  }
  function setup(){
    for(const [id,list] of Object.entries(R.choices))choices($(id),list);
    for(let i=0;i<3;i++){
      const a=document.createElement('article');
      a.innerHTML='<b>第 '+(i+1)+' 轮</b><label>视频和时段<input id="ref'+i+'" maxlength="90"></label>'+
        '<label>机械结果<select id="stage'+i+'"></select></label><label>灯端结果<select id="lamp'+i+'"></select></label>'+
        '<output class="result" id="note'+i+'"></output>';
      $('attempts').append(a);
      choices($('stage'+i),R.stages);choices($('lamp'+i),R.lamps);
    }
    setFields(R.fields);
  }
  const svgText=(x,y,t,color='#173744',size=14,anchor='start')=>
    '<text x="'+x+'" y="'+y+'" fill="'+color+'" font-size="'+size+'" text-anchor="'+anchor+'">'+t+'</text>';
  const path=(points,stroke,width=1,dash='',fill='none')=>
    '<polyline points="'+points.map(p=>p.map(a=>a.toFixed(3)).join(',')).join(' ')+'" fill="'+fill+
    '" stroke="'+stroke+'" stroke-width="'+width+'" stroke-dasharray="'+dash+'" stroke-linejoin="round"/>';
  const line=(a,b,c,e,color='#b8c9ca',w=1,dash='')=>path([[a,b],[c,e]],color,w,dash);
  const rect=(x,y,w,h,fill,stroke='none')=>'<rect x="'+x+'" y="'+y+'" width="'+w+'" height="'+h+'" fill="'+fill+'" stroke="'+stroke+'"/>';
  const circle=(x,y,r,fill,stroke)=>'<circle cx="'+x+'" cy="'+y+'" r="'+r+'" fill="'+fill+'" stroke="'+stroke+'" stroke-width="1.5"/>';
  function currentPanel(f){
    const sel=Number(f.resistor),row=current.candidates.find(r=>r.resistor_ohm===sel);
    try{
      const {rows,band}=C.windowRange(current,f.peak,f.limit);
      table('limits',rows.map(r=>[r.resistor_ohm===sel,r.resistor_ohm/1000+' kΩ'+(r.as_drawn?' 原图':''),
        r.sku,fmt(r.nominal_trip_a,3),pair(r.static_trip_range_a,3),signed(r.lowMargin,3),signed(r.highMargin,3),r.state]));
      const hits=rows.filter(r=>!r.as_drawn&&r.state==='仅静态相容');
      message('range',!band?'峰值和允许门槛没有同时给出，所有档位都待核实。':
        !band.possible?'即使用连续可调电阻，给定的静态窗口也容不下这组误差。请复核电机和实际需求。':
        '按未取整值复核。约 '+fmt(band.min/1000,3)+' ≤ R / kΩ '+(band.exclusive?' < ':' ≤ ')+fmt(band.max/1000,3)+
        '。'+(hits.length?'静态相容的替换档有 '+hits.map(r=>r.resistor_ohm/1000+' kΩ').join('、')+'，仍需测动态。':'共用料里没有相容的替换档。'),!!band&&!hits.length);
    }catch(e){table('limits',[]);message('range',e.message,true)}
    try{
      const lead=row.sku+' 在 PCB3 的位数从 '+row.driver_count+' 到 '+(row.driver_count+row.change)+
        '，C 版四板合计从 '+row.all_count+' 到 '+(row.all_count+row.change)+'（含预留）。';
      let s='请先确认是否有两只同料号余料。';
      if(row.as_drawn)s='原图档无替换，仍有调流门槛过高的风险。';
      else if(f.free.trim()){
        const spare=L.asNum(f.free);
        const a=C.stock(spare,f.pack.trim()?L.asNum(f.pack):1,f.price.trim()?L.asNum(f.price):0);
        s=!a.shortage?'已确认有余料，新增电阻费 0 元。':!f.pack.trim()||!f.price.trim()?
          '还差 '+a.shortage+' 只。填实际包装和单价后再核算。':'差 '+a.shortage+' 只，按 '+a.packs+' 包计 '+fmt(a.yuan)+' 元，未含运费。';
      }
      message('cost',lead+s,row.as_drawn);
    }catch(e){message('cost',e.message,true)}
    try{
      const a=C.filter(row,10,L.asNum(f.duty)/100,current);
      const X=t=>126+9.45*t,y1=55,y2=101;
      let svg=svgText(16,23,'单个 PWM 周期 · 时间 / µs','#365859',14);
      for(let t=0;t<=50;t+=10)svg+=line(X(t),32,X(t),141)+svgText(X(t),162,String(t),'#465f68',13,'middle');
      svg+=svgText(16,55,'指令为高')+rect(X(0),37,X(a.on)-X(0),27,'#187c6c')+
        svgText(X(a.on)+8,55,fmt(a.on,1)+' µs')+
        svgText(16,105,'典型关断')+rect(X(0),87,X(25)-X(0),26,'#e4a47d')+
        svgText(X(25)+8,105,'25 µs')+line(X(a.on),31,X(a.on),135,'#763716',1.7,'4 3')+
        svgText(126,135,'两段按最早时刻对齐，真正的关断还会更晚开始。','#7e3b1d',12);
      $('pulse').innerHTML=svg;
      txt('pulseCap','20 kHz 台架每周期 '+fmt(a.period,0)+' µs。本档高电平最多 '+fmt(a.on,2)+' µs，短于典型关断时间。这里不生成任何控制指令。');
      message('rc','C412 / C417 留空时没有外加 10 nF 的时间常数。假设补焊，当前阻值下 RC 为 '+fmt(a.tau,1)+
        ' µs。零初值、镜像电流理想阶跃对应 1 A 时，首个脉冲只达稳态的 '+fmt(100*a.first,1)+'%。'+
        (a.cross!==null?'单次持续阶跃达到名义门槛约需 '+fmt(a.cross,1)+' µs。':'1 A 理想阶跃达不到名义门槛。')+
        '示意不含寄生、钳位及内部延时，不能据此判断实际峰值。');
    }catch(e){$('pulse').replaceChildren();txt('pulseCap','');message('rc',e.message,true)}
    try{
      const w=C.firstPulse(current,row,L.asNum(f.duty)/100,L.asNum(f.terminal),L.asNum(f.coilR),L.asNum(f.coilL));
      const [lo,hi]=row.static_trip_range_a;
      const tag=w.end<lo?'未达到静态下边界':w.end<hi?'落在静态误差带内':'理想曲线已达到静态上边界';
      const cut=w.markers[1];
      message('winding','忽略调流时，电气时间常数 '+fmt(w.tau,2)+' µs，首个高脉冲结束处推算 '+fmt(w.end,3)+' A，'+tag+
        '。'+(cut.time===null?'即使延长理想阶跃也达不到名义门槛。':'该假设下到名义门槛需 '+fmt(cut.time,2)+
        ' µs，给定脉宽对应的电感分界约 '+fmt(cut.maxL,1)+' µH。')+'这项推算无法判定芯片实际是否调流。');
    }catch(e){message('winding',e.message,true)}
  }
  function drawCurve(z){
    const {e,path:curve}=z.focus,X=x=>400+2.02*x,Y=y=>228-y*11;
    let svg=svgText(17,24,'相对平地升高 / mm','#31525b',15)+svgText(760,24,'球从左向右 →','#31525b',15,'end');
    for(const h of [0,5,10,15])svg+=line(X(-170),Y(h),X(170),Y(h))+svgText(X(-170)-11,Y(h)+5,h,'#435b65',14,'end');
    for(const x of [-150,-100,-50,0,50,100,150])svg+=line(X(x),45,X(x),Y(0),'#dce6e5')+svgText(X(x),248,x,'#435b65',14,'middle');
    const zAt=r=>{
      const i=z.nodes.findIndex(p=>p[0]>=r);
      if(i<0)return 0;
      if(!i)return z.nodes[0][1];
      const [a,y]=z.nodes[i-1],[b,h]=z.nodes[i];return y+(h-y)*(r-a)/(b-a);
    };
    const xx=Array.from({length:681},(_,i)=>i/2-170);
    const edge=Math.sqrt(130**2-e**2);
    const middle=xx.filter(x=>Math.abs(x)<edge).map(x=>[X(x),Y(zAt(Math.hypot(e,x)))]);
    svg+=path([[X(-edge),Y(0)],[X(-edge),Y(1.8)],...middle,[X(edge),Y(1.8)],[X(edge),Y(0)]],'#8b9ea6',1.5,'','#dde6e6');
    svg+=path(xx.map(x=>[X(x),Y(Drive14.height(z.smooth,x))]),'#ba4811',2.4,'7 4');
    const half=curve.samples.filter((p,i)=>i%3===0||i===curve.samples.length-1);
    svg+=path([[X(-170),Y(0)],...half.map(p=>[X(-p.x),Y(p.h)]),...half.slice().reverse().map(p=>[X(p.x),Y(p.h)]),[X(170),Y(0)]],'#00695d',3.2);
    svg+=circle(X(-curve.entry),Y(0),4.5,'#00695d','white')+line(X(-curve.entry),Y(0)-6,X(-curve.entry),Y(0)-37,'#00695d',1.3)+
      svgText(X(-curve.entry)-1,Y(0)-43,'初触','#00695d',13,'middle');
    svg+=svgText(400,265,'沿线球心位置 / mm','#465f68',13,'middle');
    $('plot').innerHTML=svg;
  }
  function portPlot(f){
    if(!profile)return;
    const {offset,clock,tol}=profile,position=Number($('position').value);
    const strip=C.projected(trial[f.view],profile.bodyPitch);
    const {rows,g}=C.ports(strip,offset,clock,tol);
    const X=x=>207+x,Y=y=>170-y;
    let svg=circle(207,170,130,'#f2f6f6','#718d96')+circle(207,170,54,'none','#a6bbbf');
    svg+=rect(X(-155),Y(offset+strip.dy/2),310,strip.dy,'#d6f0e6')+
      line(X(-165),Y(0),X(165),Y(0),'#668186',1,'4 4')+line(207,35,207,308,'#708488',1,'5 4')+
      line(X(-155),Y(offset),X(155),Y(offset),'#167c6e',1.5)+
      rect(X(position+strip.x-strip.dx/2),Y(offset+strip.dy/2),strip.dx,strip.dy,'#479788','#0c6359');
    const covered=[];
    for(const p of rows){
      const now=p.hit&&p.start<=position+1e-8&&p.end>=position-1e-8;
      const color=now?'#084c47':p.withError?'#187e70':p.hit?'#b44c15':'#6d7c84';
      if(now)covered.push(p.id);
      svg+=circle(X(p.x),Y(p.y),8,now?'#ffdda6':'#fff',color)+svgText(X(p.x),Y(p.y)+4,p.id,color,11,'middle');
    }
    svg+=circle(X(position),Y(offset),5,'#f5b866','#603611')+
      line(X(position)-10,Y(offset),X(position)+10,Y(offset),'#62300b',1.7)+line(X(position),Y(offset)-10,X(position),Y(offset)+10,'#62300b',1.7);
    svg+=svgText(16,22,'三孔俯视  /  mm','#254453',14)+svgText(397,22,'行进方向 →','#254453',14,'end')+svgText(207,331,'深绿为底托白片，浅绿为经过区域','#315360',14,'middle');
    $('map').innerHTML=svg;
    message('look','球心 X = '+position+' mm，横偏 '+offset+' mm。此刻'+(covered.length?'覆盖 '+covered.join('、')+' 号孔心。':'没有覆盖孔心。'));
    message('axis','对任意三孔转角，最近孔心离名义路线至多 '+fmt(g.bound,1)+' mm。计入 '+tol+' mm 合计误差，半宽余量 '+signed(g.leeway,1)+
      ' mm。'+(g.leeway<0?'不能保证同一孔心覆盖整个误差范围，可能扫到其他孔。':'此结论只涉及投影位置，仍须验证实际灭灯。'),g.leeway<0);
    table('windows',rows.map(r=>[r.hit&&r.start<=position+1e-8&&r.end>=position-1e-8,r.id,fmt(r.y,1),signed(r.margin,1),
      r.hit?pair([r.start,r.end],1):'扫不到',r.withError?'几何重叠':'无保证']));
  }
  function viewPanel(z,opts){
    const {q,headPitch,v,bodyPitch,offset,tol}=opts;
    const direct=C.lossCase(INPUTS,z,q,v,headPitch);
    const reserve=C.lossCase(INPUTS,z,q,v,headPitch,5);
    const info=(obj,key,title)=>{
      const pt=obj[key];
      if(!pt)return title+'到顶前未找到完全遮挡的截面。';
      return title+'在约 X = '+signed(-pt.x,1)+' mm 处已无直达路径，到顶还需 '+
        fmt(pt.work,1)+' mJ，能量差 '+signed(pt.diff,1)+' mJ。';
    };
    txt('visibility',info(direct,'flat','按整片高位圆盘，')+info(direct,'surface','按罩面，')+
      (reserve.flat?'若要求离球面至少 5 mm，高位圆盘也在约 X = '+signed(-reserve.flat.x,1)+' mm 处失去这份间隙。':''));
    const {balance:b}=z.focus.budget;
    txt('crossingMark','录像重点看哪里？在当前的固定姿态、平动和壳体转动模型里，'+
      (b.atEntry?'从入坡点算，动能已不低于到顶需功。':'取沿线不同位置比较，同速动能首次够到顶的样点约在 X = '+
        signed(-b.x,1)+' mm，已升高 '+fmt(b.h,1)+' mm。')+
      '同时拍到坡脚、失锁、撤输出、灭灯和下坡，不能用这个位置设控制阈值。');
    const mounts=C.mountReview(INPUTS.optics,z,q,v,offset,headPitch);
    const mark=pt=>pt?signed(-pt.x,1):'—';
    table('pairLines',mounts.map(({label,nominal:n,reserve:r},i)=>
      [i===0,label,mark(n),n?signed(n.diff,1):'—',mark(r)]));
    const [straight,half]=mounts.map(t=>t.nominal);
    const delta=straight&&half?straight.x-half.x:null;
    txt('pairNote',(delta==null?'两档界线无法直接比较。':
      Math.abs(delta)<.2?'两档在这条路线上的差别小于 0.2 mm。':
      '半档的界线比直装'+(delta>0?'更靠近':'更远离')+'灯心截面约 '+fmt(Math.abs(delta),1)+' mm。')+
      (straight&&half&&Math.max(straight.diff,half.diff)<0?'两档从界线按所填速度滑行都缺能量。':'仍须核对实际失锁、滑行和下坡离开。')+
      '先在桌上转板，再用 ±25 和 ±50 mm 比较。先不打印第二根横梁。');
    const scan=(trialKey,title)=>{
      const strip=C.projected(trial[trialKey],bodyPitch),c=C.clockScan(strip,offset,tol);
      return title+'有 '+c.count+' / 1200 个转角满足'+(c.count?'，第一次扫到的 X 约在 '+
        pair([c.earliest,c.latest],1)+' mm。':'。');
    };
    const extra=40.5+tol;
    txt('spanNote','在 −50 到 +50 mm 各条直线、各个三孔转角下，每次各选一孔。若要求该孔覆盖整段横向误差，' +
      '白面全宽至少 '+fmt(2*extra,1)+' mm。A 最差单边余量 '+signed(trial.strip.dy/2-extra,1)+
      ' mm，B 为 '+signed(trial.front.dy/2-extra,1)+' mm。只适用于三孔等分、固定朝向和纯横向误差。');
    txt('earliest','按 0.1° 步长转一组 120°，每个角度都要求同一孔心在整个横偏误差内可达。'+
      scan('strip','A 后置')+scan('front','B 前置')+'所选试片仅用于图示。实测试片请在记录区单独填写。');
  }
  function modelPanel(f){
    result=null;profile=null;
    try{
      const opts=R.settings(f,base),{q,key,shoulder,offset,flat,v}=opts;
      const z=C.analyze(INPUTS,q,key,shoulder,offset,flat,v);
      const {path:curve,budget:budget}=z.focus,sel=z.rows[key];
      const stats=[['整车估重',fmt(sel.p.total/1000,3)+' kg'],['到顶升高',fmt(curve.lift)+' mm'],
        ['到顶需功',fmt(budget.need,1)+' mJ'],['能量差',signed(budget.margin,1)+' mJ']];
      $('stats').innerHTML=stats.map(([k,x])=>'<div><span>'+k+'</span><strong>'+x+'</strong></div>').join('');
      drawCurve(z);
      txt('coastNote','按外沿模型，球心在距灯心截面 '+fmt(curve.entry,1)+' mm 处抬升，走到最高点共 '+fmt(curve.arc,1)+
        ' mm。最陡样点约 '+fmt(curve.maxAngle,1)+'°，光滑球冠约 '+fmt(z.smooth.slope,1)+'°。两者能量差分别为 '+
        signed(budget.margin)+' 和 '+signed(z.smooth.margin)+' mJ。'+(budget.margin<0?'这组被动滑行算例到不了最高点。':'仍须检查实际损耗、下坡离开及灯端反馈。'));
      table('lanes',z.paths.map(({e,path:p,budget:a})=>[Math.abs(offset)===e,e,fmt(p.entry),fmt(p.lift),
        fmt(p.maxAngle),fmt(a.sideTorque,1),fmt(a.need,1),signed(a.margin)]));
      table('energy',z.compare.map(r=>[v===r.v,fmt(r.v,3),fmt(r.K),signed(r.margin),fmt(r.requiredMass,2),fmt(r.shortBy,1),r.phase]));
      table('support',Object.entries(z.rows).map(([k,t])=>[k===key,R.choices.key[k],fmt(t.p.total,1),fmt(t.point.wheel,3),
        fmt(t.point.mu,3),fmt(t.spread,3),t.first?fmt(t.first.degrees,1)+'°':'大于 12°',t.first?.reason??'仍需实测']));
      txt('grade','只要罩面没有超过 15 mm、半径不超 130 mm、中心确实抬高 15 mm，正中过灯的抬升段就不会长过 '+
        fmt(sel.reach,1)+' mm 水平距离，至少有一段达到 '+fmt(sel.floor,2)+'°。选中档在这一坡角的计算结果为“'+
        sel.checkAtFloor.reason+'”。这项判断不能外推为偏心或动态能力。');
      const t=z.stress;
      const {dual20:fixed,center20:moved}=z.rows;
      txt('relocate','同一块钢片和一块共用上垫。在 1.5° 匀速坡面，单轮最低反力从 '+fmt(fixed.point.wheel,3)+' 变为 '+
        fmt(moved.point.wheel,3)+' N，所需摩擦系数从 '+fmt(fixed.point.mu,3)+' 变为 '+fmt(moved.point.mu,3)+
        '。另算平地起停（加速度 ±'+fmt(q.acc)+' m/s²），含重量变化的最低支承从 '+fmt(fixed.spread,3)+
        ' 变为 '+fmt(moved.spread,3)+' N。先试后档，中档用来排查轮子减载。');
      txt('placementBound','只看中心线最陡样点。假定其他零件不动，钢片的全部质量能挪到内球面任一点，重力矩上界也只有 '+
        fmt(t.steelAnywhere,1)+' mN·m。连电池的全部质量也任意摆放，上界为 '+fmt(t.steelCellAnywhere,1)+
        ' mN·m。当前整球需 '+fmt(t.shell,1)+' mN·m。'+
        (t.steelCellAnywhere<t.shell?'两种极端假设都不够。':'仍需排查轮压、安装和实际轮廓。')+
        '这是为排除无效改动所算的理论上界。电池保持原位置，不能照此摆放。');
      txt('torque','单独核对中心线最陡样点。取皮带效率 '+fmt(t.assumedEfficiency*100,0)+'%、左右均分，每侧减速箱输出轴约需 '+
        fmt(t.perSide,1)+' mN·m。'+t.motor+' 的 12 V 标称负载点为 '+fmt(t.sampleLoad,1)+
        ' mN·m。整球需平衡 '+fmt(t.shell,1)+' mN·m，内车和外头相对俯仰不超过 1.5° 时，重力矩至多 '+
        fmt(t.upper,1)+' mN·m。'+(t.upper<t.shell?'在这组假设下，换更大电机也补不上静态缺口。':'仍需复核支承、轮胎和机械损耗。')+
        '这里没有把转矩换算成电流。');
      const rpm=Drive14.rate(INPUTS.m,1).gear;
      const k=rpm*2*Math.PI*21.3/60,eq=2e-7*k*k;
      const gap=v?Math.max(0,-budget.margin)/(500*eq*v*v):null;
      txt('rotor','按 1285 的 21.3∶1 与现有皮带比，若每台电机转子惯量各增加 1 g·cm²，纯滚动时两台合计折算约 '+
        fmt(eq,3)+' kg 动能等效质量。'+(v>0&&gap>0?'仅靠补回当前算例的缺口，两边各要有约 '+fmt(gap,2)+
        ' g·cm² 的额外等效惯量，且能量全部可用。':'')+'原厂规格没有给出实物反拖损耗。这里用现有轮系做断电对照，无需增配飞轮或改速比。');
      viewPanel(z,opts);
      result=z;profile=opts;
      portPlot(f);
      $('model').hidden=false;message('shapeError','');
    }catch(e){
      $('model').hidden=true;txt('rotor','过障参数不全，请先复核。');message('shapeError',e.message,true);$('map').replaceChildren();table('windows',[]);
      result=null;profile=null;
      message('axis','请先检查过障区的试算参数。',true);message('look','');
      txt('visibility','');txt('earliest','');txt('spanNote','');txt('crossingMark','');
      table('pairLines',[]);txt('pairNote','');
    }
  }
  function records(f){
    try{
      const a=R.evaluate(f,entries());
      a.notes.forEach((s,i)=>message('note'+i,s));
      message('recordNote','已填 '+a.count+' 轮，完整离开灯罩 '+a.cleared+' 轮。'+
        (a.both===null?'缺少有效的真灯对照。':'离开且确认灭灯 '+a.both+' 轮。')+'记录不授权上电。');
    }catch(e){
      for(let i=0;i<3;i++)message('note'+i,'');
      message('recordNote',e.message,true);
    }
    try{
      if(!result)throw Error('先核对过障参数。');
      const a=R.pair(f,result.rows[result.key],result.focus.budget.rotation);
      if(!a)message('coastPair','等待同一段视频的四个过线时刻。');
      else message('coastPair','前段 '+pair(a.before,3)+' m/s，后段 '+pair(a.after,3)+' m/s。估计损耗 '+pair(a.loss)+
        ' mJ，等效阻力 '+pair(a.drag,3)+' N。'+(a.drag[0]<=0?'读数包含零或负值，先排查误差、地面坡度和受力。':'只可与相同配置的平地阻力对照。'),a.drag[0]<=0);
    }catch(e){message('coastPair',e.message,true)}
  }
  function evidence(){
    $('evidence').replaceChildren();
    if(!uploaded){message('readout','还没有导入侧拍原始记录。');return}
    if(!$('pathConfirm').checked){message('readout','请核对当前试件和沿中心拍摄条件。');return}
    try{
      if(!result||profile.offset!==0)throw Error('只合并沿中心线的资料，请先核对参数并选择中心线。');
      const a=C.comparePaths(reader,Gap,uploaded,extra,result.rows[result.key],profile.q.drag);
      const state={no_record:'仅侧拍',unknown:'有轮次资料不全',failed:'有轮次未灭灯',unresolved:'未分清先后',bounded:'有事件区间'};
      message('readout',a.tag+' · 三轮坡度上界 '+fmt(a.grade)+'°。'+state[a.status]+'。抬升功下界和样点需功均从录像首个平地点起算，不推算动态极限。');
      const box=document.createElement('div');box.className='scroll';box.tabIndex=0;
      box.innerHTML='<table><thead><tr><th>视频</th><th>抬升 / mm</th><th>抬升功下界 / mJ</th><th>样点需功 / mJ</th><th>灯端</th><th>失锁</th></tr></thead><tbody id="traces"></tbody></table>';
      $('evidence').append(box);
      table('traces',a.out.map(t=>[false,t.trial,pair([t.lo,t.hi],1),fmt(t.workLow),fmt(t.workScenario),t.when??(t.mode?Gap.modes[t.mode]:'—'),t.state??'—']));
    }catch(e){message('readout',e.message,true)}
  }
  const discard=()=>{uploaded=extra=null;$('pathConfirm').checked=false;evidence()};
  const P=RollPair,rampLabels={length:'沿板总长 / mm',rise:'端点高差 / mm',spacing:'相邻线距 / mm',
    dh:'高差误差 / mm',dl:'板长误差 / mm',dx:'单线位置误差 / mm',dt:'单点计时误差 / ms',weight:'整车实重 / g',dw:'称重误差 / g',
    tag:'整车、轮系、配重、地面和壳缝配置',basis:'仪器和误差依据，记录异常和停住情况'};
  function initRamp(){
    for(const [k,s] of Object.entries(rampLabels)){
      const label=document.createElement('label'),i=document.createElement('input');
      i.id='rp_'+k;label.textContent=s;
      if(['tag','basis'].includes(k)){label.className='wide';i.maxLength=180}
      else{i.inputMode='decimal';i.maxLength=24}
      label.append(i);$('rampInputs').append(label);
    }
    for(let i=0;i<6;i++){
      const row=$('rampTimes').insertRow(),name=(1+Math.floor(i/2))+' · '+(i%2?'上':'下');
      d(row,name);
      for(let j=0;j<4;j++){
        const inp=document.createElement('input');inp.id='rp'+i+'_'+j;inp.maxLength=j?24:90;
        if(j)inp.inputMode='decimal';
        inp.setAttribute('aria-label',name+(j?' 第 '+j+' 线':' 视频'));
        row.insertCell().append(inp);
      }
    }
    writeRamp(P.blank());
    $('rampForm').oninput=e=>{
      if(e.target.id!=='rampLink')$('rampLink').checked=false;
      message('rampIO','');rampReview();
    };
  }
  function readRamp(){
    const d=P.blank();d.confirmed=$('rampConfirmed').checked;
    for(const k in d.setup)d.setup[k]=$('rp_'+k).value;
    d.rows.forEach((r,i)=>{
      r.ref=$('rp'+i+'_0').value;
      r.t=r.t.map((v,j)=>$('rp'+i+'_'+(j+1)).value);
    });
    return d;
  }
  function writeRamp(v){
    const d=P.checkedFile(v);
    $('rampConfirmed').checked=d.confirmed;$('rampLink').checked=false;
    for(const k in d.setup)$('rp_'+k).value=d.setup[k];
    d.rows.forEach((r,i)=>[r.ref,...r.t].forEach((s,j)=>{$('rp'+i+'_'+j).value=s}));
  }
  function rampReview(){
    const raw=readRamp();
    $('rampWrap').hidden=true;table('rampResults',[]);message('rampCalc','');
    if(!raw.confirmed){message('rampNote','未确认录像条件。先记原始值，资料不全可存草稿。');return}
    let a;
    try{
      a=P.analyze(raw);
      table('rampResults',a.pairs.map(r=>[false,r.index,pair(r.down.acc,3),pair(r.up.acc,3),pair(r.effective,3),pair(r.drag,3)]));
      $('rampWrap').hidden=false;
      const s={partial:'还需三对完整记录。',spread:'三对读数互不相容，检查壳缝、温度和滑动。',speed:'六段速度差较大，请重新配对。',
        uncertain:'损耗符号或等效质量没有分清，先复核计时和标线。'};
      message('rampNote',s[a.status]??('六段速度 '+pair(a.speeds,3)+' m/s，等效质量 '+pair(a.effective,3)+' kg，阻力 '+pair(a.drag,3)+' N。'),
        a.status!=='bounded');
    }catch(e){message('rampNote',e.message,true);return}
    if(!$('rampLink').checked)return;
    try{
      if(!result)throw Error('请先核对过障参数。');
      const light=C.lossCase(INPUTS,result,profile.q,profile.v,profile.headPitch);
      const [straight,half]=C.mountReview(INPUTS.optics,result,profile.q,profile.v,profile.offset,profile.headPitch);
      light.straight=straight.nominal;light.half=half.nominal;
      const z=P.compare(a,result.rows[result.key],result,profile.flat,profile.v,light);
      const from=(key,name)=>z.later[key]?'若在'+name+'的界线仍保持所填速度，再从该处滑行，能量差 '+
        pair(z.later[key].margin)+' mJ。':'';
      message('rampCalc','按过障区当前路线，动能 '+pair(z.kinetic)+' mJ，到顶需功 '+pair(z.needed)+
        ' mJ，差值 '+pair(z.margin)+' mJ。'+z.result+'。'+from('flat','高位圆盘')+from('surface','估算罩面')+
        from('straight','直装失去相邻直达')+from('half','半档失去相邻直达')+
        '未计冲击、低速阻力变化与俯仰，不能作动力放行依据。');
    }catch(e){message('rampCalc',e.message,true)}
  }
  function render(){
    const f=read();currentPanel(f);modelPanel(f);records(f);evidence();
    $('rampLink').checked=false;rampReview();
    txt('priorLabel',source+'。左、右电机 '+base.left+' / '+base.right+' g，电池替身 '+base.battery+' g，头部 '+fmt(base.head,1)+' g，球壳 '+fmt(base.shell,1)+' g。');
  }
  const clear=()=>{message('io','');message('priorError','')};
  function upload(btn,inp,readData,err){
    $(btn).onclick=()=>$(inp).click();
    $(inp).onchange=async()=>{
      const file=$(inp).files[0];$(inp).value='';if(!file)return;
      try{
        if(file.size>2e6)throw Error('请选择不超过 2 MB 的 JSON 数据文件。');
        const obj=JSON.parse(await file.text());
        readData(obj);
      }catch(e){err(e.message)}
    };
  }
  function download(data,name='硅基彼岸-断电过灯与限流试算.json'){
    const a=document.createElement('a'),url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));
    a.href=url;a.download=name;document.body.append(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(url),1500);
  }
  setup();initRamp();
  upload('loadRamp','rampFile',obj=>{
    writeRamp(obj);rampReview();message('rampIO','往返记录已读回，请核实配置后再与过障区比较。');
  },s=>message('rampIO',s,true));
  $('saveRamp').onclick=()=>{
    try{
      const raw=P.checkedFile(readRamp());download(raw,'硅基彼岸-往返原始记录.json');
      message('rampIO','已生成独立的往返原始记录，包含尚未验证的读数。');
    }catch(e){message('rampIO',e.message,true)}
  };
  for(const k of fields){
    if($(k).tagName==='INPUT'&&$(k).maxLength<0)$(k).maxLength=24;
    $(k).oninput=()=>{
      clear();
      if(k==='resistor')setFields({free:'',pack:'',price:''});
      if(['key','drag','offset','kind','surface','strip','specimen','method','headPitch','bodyPitch','view'].includes(k))discard();
      if(['key','drag','flat','velocity','shoulder','offset','clock','tol','headPitch','bodyPitch','view'].includes(k))render();
      else if(['peak','limit','resistor','duty','coilL','coilR','terminal','free','pack','price'].includes(k))currentPanel(read());
      else records(read());
    };
  }
  $('attempts').oninput=()=>{clear();records(read())};
  document.querySelectorAll('[data-lane]').forEach(el=>el.onclick=()=>{
    $('offset').value=el.dataset.lane;clear();discard();render();
  });
  $('flatTest').onclick=()=>{
    try{
      const x=L.asNum($('flat').value);
      if(x<0||x>1900)throw Error('增加 100 mm 后超出范围');
      $('flat').value=String(+((x+100).toFixed(6)));clear();render();
    }catch(e){message('shapeError',e.message,true)}
  };
  $('position').oninput=()=>portPlot(read());
  const [nom,wide]=trial.envelope_checks;
  const front=trial.front_checks[1];
  txt('gapInfo',trial.object_count+' 件静态模型中，A 距内壳 '+fmt(nom.inner_shell_mm)+' mm。把前后、左右各扩大 1 mm 复核，内壳余 '+
    fmt(wide.inner_shell_mm)+' mm，轮胎余 '+fmt(wide.tire_mm)+' mm，后珠支架余 '+fmt(wide.rear_mount_mm)+
    ' mm，绑带仅余 '+fmt(wide.straps_mm)+' mm。B 按三向各扩 1 mm、固定处止于底托面复核，距壳 '+
    fmt(front.inner_shell_mm)+' mm，轮胎余 '+fmt(front.tire_mm)+' mm，螺母余 '+fmt(front.nut_mm)+
    ' mm。均未计下垂、变形和相对运动。');
  $('save').onclick=()=>{
    try{
      if(!result)throw Error('请先核对过障参数。');
      const content=R.pack(base,read(),entries(),current);
      const pair=R.pair(content.fields,result.rows[result.key],result.focus.budget.rotation);
      if(pair)content.passive_estimate=pair;
      download(content);message('io','已生成本页记录。实测视频和导入的原始文件请单独保留。');
    }catch(e){message('io',e.message,true)}
  };
  upload('load','savedFile',obj=>{
    const v=R.load(obj,current),o=R.settings(v.fields,v.base);
    const z=C.analyze(INPUTS,o.q,o.key,o.shoulder,o.offset,o.flat,o.v);
    R.pair(v.fields,z.rows[z.key],z.focus.budget.rotation);
    clear();discard();base=v.base;source='本页存档估重';setFields(v.fields);setRows(v.rows);render();
    message('io','已按原始填写值重新计算。请重新选择侧拍与灯端数据。');
  },s=>message('io','读取失败，保留当前输入。'+s,true));
  upload('loadPrior','priorFile',obj=>{
    const p=C.prior(obj,current);clear();discard();base=p.q;source='来自电机配重页';
    setFields({drag:base.drag,peak:p.amps[0],limit:p.amps[1]});render();
  },s=>message('priorError',s,true));
  $('resetPrior').onclick=()=>{
    clear();discard();base={...L.q0};source='默认估重';setFields({drag:base.drag,peak:'',limit:''});render();
  };
  upload('pathButton','pathFile',obj=>{
    discard();L.fromPath(reader,obj);uploaded=obj;evidence();
  },s=>{discard();message('readout',s,true)});
  upload('lampButton','lampFile',obj=>{
    if(!uploaded)throw Error('请先选择侧拍原始进度。');
    Gap.analyze(obj);extra=obj;evidence();
  },s=>{extra=null;$('evidence').replaceChildren();message('readout',s,true)});
  $('forget').onclick=discard;$('pathConfirm').onchange=evidence;
  $('preview').onclick=()=>{$('sheet').hidden=!$('sheet').hidden;txt('preview',$('sheet').hidden?'展开纸样':'收起纸样')};
  $('print').onclick=()=>{document.body.classList.remove('cut');window.print()};
  $('printCut').onclick=()=>{document.body.classList.add('cut');window.print()};
  window.addEventListener('afterprint',()=>document.body.classList.remove('cut'));
  render();
})();
