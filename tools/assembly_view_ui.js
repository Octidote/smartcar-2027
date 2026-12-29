(()=>{
  'use strict';
  const $=id=>document.getElementById(id),stage=$('stage'),canvas=$('render');
  try{
  const A=Assembly,bytes=Uint8Array.from(atob($('binary').textContent),ch=>ch.charCodeAt(0));
  const source=A.decode(bytes.buffer),trials=JSON.parse($('trialGeom').textContent);
  const flat=JSON.parse($('flatGeom').textContent);
  const drive=JSON.parse($('driveGeom').textContent);$('driveGeom').remove();
  $('trialGeom').remove();$('flatGeom').remove();
  const revision=JSON.parse($('revisionGeom').textContent);$('revisionGeom').remove();
  const interlock=JSON.parse($('interlockGeom').textContent);$('interlockGeom').remove();
  let variant=null;
  let parts=source,draw=makeRaster(canvas,parts),mode='original',step=null;
  const presets={...A.presets,
    echo:['C 版 · 回读线',150,-1.08,.95,[10,-6,-6],103,'none','黄色 EC 从 J402-7 直达 J101-10，绕开核心板。绿色接动力板，蓝色接主板，紫色接 IMU。选「只看这件」可看整根走向。线径与弯曲只作试排。'],
    rearCaster:['后滚珠与套管',273,-.67,-.33,[-49,0,-87],62,'none','从球壳侧垫 5 mm 细管，再装 M2×14。先在壳外装好支架与法兰，检查两侧压紧、球能自由滚动。杯壁为孔位示意。'],
    axle:['左轮轴向叠层',276,.27,.92,[16,43,-85],64,'none','已隐去轮胎和轴承座。隔套按模型占位，先量轴承内圈端面和带轮实际凸台。压到防尘盖、锁死或轴向窜动都要停。'],
    fitdrive:['左侧传动紧固件',241,-1.76,-.56,[16,35,-65],96,'none','14° 后移。已隐藏电机、轴承座、皮带及带轮等遮挡件。电机螺钉沉入长槽，侧板带轮一面要另铣沉头。轴承座压盖朝车外。螺纹深度和皮带张力需来料检查。'],
    balance:['低位配重槽',77,-1.03,.71,[-19,0,-84],105,'none','已移开电池托架。中间色块为 24 × 22 × 23 mm 上限占位。先称重，避免直接装满。满高前档贴住连接座，暂停使用。'],
    small:['小磁座与背塞',70,-1.27,.26,[0,0,119],84,'none','已按装入次序分开。上半是外座，下半是内座。橙蓝假块只区分前后。缓冲片和背塞从背面放入。返回“磁座与滚珠”查看合拢位置及 8 mm 面距。'],
    underside:['PCB2 板底',226,-1.55,-1.42,[0,0,142],87,'none','J1 和 J201 不装座。暂按焊尾突出 2.2 mm、R206 高 1 mm 检查。J201 的 1 脚可能扎到前带，台架拆线后仍要量锡峰。图中隐藏底板和磁座。'],
    caster:['前滚珠紧固',208,-.97,-.56,[28,0,128],38,'none','查看滚珠与螺钉之间的套管。滚珠座用简图，实际头部空间另按厂家 STEP 核过。图上量距不能用来配螺钉。'],
    tape:['底板穿带',198,-.82,.57,[0,0,134],88,'none','隐藏 PCB2 和球壳。两道 6 × 0.5 mm 薄带从底板内部横穿，再包住绝缘假块。灰块是带端占位，线束另查。切到球外头部可看板下空间。'],
    mast:['直杆与横梁',68,-.95,.18,[-10,0,32],235,'none','断电试装。两根长杆沿车架原孔向上，先装底部两块，再装套管和横梁。磁座在横梁上方。'],
    core:['取核心板占位',19,-1.15,.82,[-10,0,2],160,'none','断电开壳，先按前页取走 PCB4，保留空托架。只适用 38 × 20 × 10 mm 绝缘占位块，实际插座未确认。不要垂直硬拉。'],
    service:['取出 PCB4',131,1.08,.54,[0,8,36],225,'none','先彻底断电，取下外头与两半壳，拔开并固定好 J501、J502、J503 和 J402 线，拆两条压条与四颗 M2，托住底部螺母。图中已隐藏拆走的零件。']};
  const walks={
    service:{steps:['准备','上抬 18','向前 11','向左 36','向上取出'],path:trials.path},
    core:{steps:['已拆 PCB4','上抬 8','向后 22','再抬 27','向前 35','向左 41','向上取出'],path:trials.core}
  };
  const addon=['rearCaster','axle','fitdrive','balance','small','underside','caster','tape','mast','service','core'];
  const warnings={original:$('warning').textContent,
    straight:'240 × 2 mm 直装试样。用无磁假块，螺钉与电池占位只隔 0.35 mm。先断电检查。',
    half:'俯看顺时针转 22.5°，用无磁假块。台架默认偏角为 0，先量实际安装角。'};
  $('binary').remove();
  const clamp=(x,l,h)=>Math.max(l,Math.min(x,h));
  let yaw,pitch,diameter,zoom,center,key,shell,current,visible=[],listed=[],isolated=false,measure=false,pan=false;
  let points=[],w=1,h=1,cam,dirty=0,fast=false,settle=0;
  const views={iso:['斜视',-1.18,.21],side:['右视',-Math.PI/2,0],front:['前视',0,0],
               top:['俯视',-Math.PI/2,Math.PI/2],bottom:['仰视',-Math.PI/2,-Math.PI/2]};
  const fixed=x=>Math.abs(x)<.005?'0.00':x.toFixed(2);
  const vector=(v,sep=' / ')=>v.map(fixed).join(sep);
  function button(bar,id,label,fn){
    const el=document.createElement('button');el.textContent=label;el.id=id;el.onclick=fn;
    $(bar).append(el);return el;
  }
  const press=(id,on)=>$(id).setAttribute('aria-pressed',String(on));
  for(const [k,[label]] of Object.entries(A.presets))button('presets','show-'+k,label,()=>preset(k));
  for(const [k,label] of Object.entries({cut:'剖开',clear:'透明',none:'隐藏'})){
    button('shellbar','shell-'+k,label,()=>{
      shell=k;isolated=false;points=[];refresh();
    });
  }
  for(const [k,[label,a,b]] of Object.entries(views)){
    button('views','view-'+k,label,()=>{yaw=a;pitch=b;render()});
  }
  function rebuild(j,operation){
    step=j;
    const station=$('powertrain').value;
    parts=A.trial(source,trials,mode,j,operation,$('coupler').value==='small'?flat:null,
                  station==='old'?null:drive,station,variant==='C'?interlock:variant==='B'?revision:null);
    draw=makeRaster(canvas,parts);
  }
  $('setup').value=mode;
  $('coupler').value='small';
  $('powertrain').value='rear';
  $('echo').onclick=()=>preset('echo');
  for(const code of ['B','C'])$('fit'+code).onclick=()=>{
    variant=variant===code?null:code;
    if(variant){
      $('setup').value='straight';
      $('coupler').value='small';
      $('powertrain').value='rear';
    }
    $('setup').onchange();
  };
  $('powertrain').onchange=$('coupler').onchange=$('setup').onchange=()=>{
    for(const code of ['B','C']){
      press('fit'+code,variant===code);
      $('fit'+code).textContent=(variant===code?'退出':'')+(code==='B'?'装配 B':'联锁 C');
    }
    $('echo').hidden=variant!=='C';
    for(const id of ['setup','coupler','powertrain'])$(id).disabled=!!variant;
    $('reserve').parentElement.hidden=!!variant;
    mode=$('setup').value;
    $('coupler').hidden=mode==='original';
    const big=mode!=='original'&&$('coupler').value==='long';
    $('fit').dataset.mode=big?'original':mode;
    $('warning').textContent=variant==='C'?'C 版联锁试装 · PCB1 和 PCB3 必须配套。小核心板、插头、线束均为占位。已下单的 PCB2 看 A。':variant?'B 版试装 · 直装、方片、14° 后档。下单样板仍用 A。高度、核心板、插头和线束为占位，外壳未封装。':big?'旧 10 × 20 × 6 mm 长磁铁上拉远大于内车自重，可能失去驱动轮接触。只作几何对照。':warnings[mode];
    $('powertrain').hidden=big||mode==='original';
    const old=$('powertrain').hidden||$('powertrain').value==='old';
    for(const id of addon)$(id).hidden=mode==='original'||(id==='small'&&big)||(['rearCaster','axle','fitdrive','balance'].includes(id)&&old);
    const target=key==='echo'&&variant!=='C'?'body':mode==='original'&&addon.includes(key)?'all':big&&key==='small'?'magnet':
      old&&['rearCaster','axle','fitdrive','balance'].includes(key)?'drive':key;
    rebuild(walks[target]?step:null,target);
    preset(target);
  };
  for(const id of addon)$(id).onclick=()=>{
    if(walks[id])rebuild(0,id);
    preset(id);
  };
  function stageButtons(k){
    const bar=$('steps'),walk=walks[k];
    bar.hidden=!walk;
    bar.replaceChildren();
    if(!walk)return;
    bar.append(k==='core'?'拆板后 · mm':'断电开壳 · mm');
    const last=walk.steps.length-1;
    walk.steps.forEach((name,i)=>button('steps','step-'+i,(i?i+' · ':'')+name,()=>{
      const old=step;
      rebuild(i,k);
      if(i===last||old===last||isolated){preset(k);return}
      current=presets[k][1];measure=pan=isolated=false;points=[];refresh();
    }));
  }
  const finalStep=k=>walks[k]&&step===walks[k].steps.length-1;
  const middle=k=>finalStep(k)?[0,0,57]:k==='caster'&&mode==='half'?[26,-11,128]:presets[k][4].slice();
  function preset(k){
    if(!walks[k]&&step!==null)rebuild(null);
    if(k==='small'||key==='small'&&!walks[k])rebuild(null,k);
    const [label,id,a,b,,d,s,note]=presets[k];
    key=k;current=id;yaw=a;pitch=b;center=middle(k);diameter=finalStep(k)?354:d;shell=s;zoom=1;
    points=[];pan=measure=isolated=false;$('scene').textContent=label;$('note').textContent=note;
    if(k==='p2'&&mode==='half')$('note').textContent='D1 在正前方右侧 22.5°，D2 在左侧 22.5°。两管中线朝前。只比较安装方向，需重新标定。';
    if(variant){
      const info={p1:'先测 TP203，再放核心板占位块。TP202 与 TP204 要避让 L1。插座和压片需试装。',
        p2:'B 版坐标。D1 朝前，J1 和 J201 留空。下单的 A 版用单路焊点图。',
        p3:'先放背面螺母和板面绝缘垫，再装架脚，最后落主板。断电试装，核对 XT30 极性。',
        p4:'右压条给 R508 让位。拆卸前取下四个固定点及压条，固定好线束。',
        underside:'B 版 J1 和 J201 留空。J202、J203、J301 焊尾按 2.2 mm，R206 高 1 mm。用假电池和薄带试压。',
        head:'光电板 B。暂不装相机，实际无线和头部线束另核。台架用 A 版实物。'};
      if(variant==='C')Object.assign(info,{
        p1:'J101-10 只接 J402-7 回读。不得与 A/B 接法混用。先测 TP203 再装控制器。',
        p3:'J402 的 3、5 是左、右 B，8、9 是左、右 A，7 回到 J101-10。10 留空。换向先撤 PWM。',
        p4:'断电，拆开回读线在内的控制线束和编码线，再取固定件、压条。保留回读线会挡住 PCB4。',
        body:'点「看回读线」查看 19 根试排线。断电拆线后才能抽 PCB4 和核心板。'
      });
      if(info[k])$('note').textContent=info[k];
    }
    stageButtons(k);
    for(const e of $('shellbar').querySelectorAll('button'))e.disabled=k==='echo'||addon.includes(k);
    refresh();
  }
  function refresh(){
    for(const id of addon)press(id,id===key);
    if(walks[key]){
      const {steps,path}=walks[key];
      steps.forEach((_,i)=>press('step-'+i,i===step));
      $('scene').textContent=steps[step];
      $('note').textContent=(variant==='C'?'先断电，移开 J101、J106、J402 和回读线。':'')+presets[key][7]+' 位置相对起点（前 / 左 / 上，mm）为 '+path[step].join(' / ')+'。';
    }
    press('echo',key==='echo');
    for(const k in A.presets)press('show-'+k,k===key);
    for(const k of ['cut','clear','none'])press('shell-'+k,shell===k&&!isolated);
    listed=parts.filter(p=>A.active(p,key,shell,$('reserve').checked));
    if(!listed.some(p=>p.id===current))current=listed[0].id;
    visible=isolated?listed.filter(p=>p.id===current):listed;
    const select=$('part');select.replaceChildren();
    for(const p of listed){
      const text=String(p.id+1).padStart(3,'0')+'　'+p.label;
      select.add(new Option(text,p.id,false,p.id===current));
    }
    const p=parts[current];
    $('group').textContent=p.group;$('name').textContent=p.label;$('rawname').textContent=p.name===p.label?'':p.name;
    $('size').textContent=vector(A.minus(p.hi,p.lo),' × ');$('center').textContent=key==='small'?'分解图':vector(p.center);
    $('floor').textContent=key==='small'?'分解图':fixed(p.lo[2]+120);
    $('count').textContent=visible.length+' 个网格　/　正交视图';
    press('isolate',isolated);press('measure',measure);press('pan',pan);
    $('isolate').textContent=isolated?'返回组件':'只看这件';
    $('clear').disabled=!points.length;
    stage.classList.toggle('measuring',measure);
    $('measure').disabled=key==='small';
    const msg=points.map(({part,point},i)=>(i?'B':'A')+' · '+part.label+'\n'+vector(point));
    if(points.length===2){
      const delta=A.minus(points[1].point,points[0].point);
      msg.unshift('两点直线距离　'+fixed(A.mag(delta))+' mm');
      msg.push('B − A　'+vector(delta));
    }
    $('measurement').textContent=msg.join('\n')||(measure?'请点第一个表面。':'开启量距，再依次点两个可见表面。');
    $('tip').textContent=measure?(points.length===2?'两点直线距离 '+fixed(A.mag(A.minus(points[0].point,points[1].point)))+
      ' mm。再点一次开始下一组。':points.length?'已选 A 点。旋转或缩放后，点第二个表面。':'选 A 点，默认跳过球壳。可在右侧或下方开启壳面量距。'):
      pan?'拖动平移，关闭平移可继续旋转。':'拖动旋转，滚轮或双指缩放，点选零件。按住 Shift 拖动可平移。';
    render();
  }
  function focus(){
    const p=parts[current],d=A.mag(A.minus(p.hi,p.lo));
    center=p.center.slice();zoom=clamp(diameter/Math.max(5,d*1.24),.25,38);render();
  }
  $('part').onchange=()=>{current=+$('part').value;refresh();if(isolated)focus()};
  $('reserve').onchange=()=>{points=[];isolated=false;refresh()};
  $('named').onchange=()=>render();
  $('focus').onclick=focus;
  $('isolate').onclick=()=>{
    isolated=!isolated;points=[];refresh();
    if(isolated)focus();
    else {center=middle(key);zoom=1;render()}
  };
  $('home').onclick=()=>preset(key);
  $('measure').onclick=()=>{measure=!measure;pan=false;refresh()};
  $('pan').onclick=()=>{pan=!pan;refresh()};
  $('clear').onclick=()=>{points=[];refresh()};
  $('plus').onclick=()=>{zoom=clamp(zoom*1.35,.25,38);render()};
  $('minus').onclick=()=>{zoom=clamp(zoom/1.35,.25,38);render()};
  const svg=$('labels');
  function put(tag,attrs,text=''){
    const el=document.createElementNS(svg.namespaceURI,tag);
    for(const k in attrs)el.setAttribute(k,attrs[k]);
    if(text)el.textContent=text;
    svg.appendChild(el);
  }
  const map=p=>{const [x,y]=cam.project(p);return [w/2+x,h/2+y]};
  const line=(x1,y1,x2,y2,color='#90d9d2',weight=1.1)=>put('line',{x1,y1,x2,y2,stroke:color,'stroke-width':weight});
  function marker(p,label,dx,dy,highlight=false){
    const [x,y]=map(p);
    if(x<0||x>w||y<0||y>h)return;
    const color=highlight?'#ffc46b':'#a3ebdf',size=w<500?11:12;
    const wide=label.replace(/[^\x00-\xff]/g,'aa').length*size*.54+16;
    const cx=clamp(x+dx,wide/2+3,w-wide/2-3),cy=clamp(y+dy,14,h-14);
    line(x,y,cx,cy,color);
    put('circle',{cx:x,cy:y,r:3,fill:color,stroke:'#11323a'});
    put('rect',{x:cx-wide/2,y:cy-11,width:wide,height:22,rx:5,stroke:color,'stroke-opacity':.48,fill:'#0c2330','fill-opacity':.93});
    put('text',{x:cx,y:cy+4,'text-anchor':'middle','font-size':size,fill:color,'font-weight':600},label);
  }
  function overlay(){
    svg.replaceChildren();svg.setAttribute('viewBox','0 0 '+w+' '+h);
    if($('named').checked&&!measure){
      const here=id=>visible.some(p=>p.id===id);
      const dx=clamp(w*.186,48,155);
      let refs=[];
      if(!isolated){
        if(['all','body','boards'].includes(key))refs=[[7,'PCB1 主板',-dx,-8],[43,'PCB2 光电',dx,-8],
          [162,'PCB3 功率',dx,24],[131,'PCB4 转接',-dx,-40]];
        if(key==='all'||key==='body')refs.push([0,'驱动轮',dx,17],[108,'后滚珠',-dx,5]);
        if(key==='p2'||key==='head'){
          for(let i=0;i<8;++i){
            const id=48+i*2,[x,y]=cam.project(parts[id].center),len=Math.hypot(x,y)||1;
            refs.push([id,'D'+(i+1),x/len*30,y/len*28]);
          }
        }
        if(key==='underside')refs=[[225,'J202',-dx,25],[226,'J203',dx,-24],[227,'J301',dx,14],[228,'R206',-dx,-21]];
        if(key==='caster')refs=[[208,'套管',-dx,27],[209,'M2 螺母',dx,-24],[24,'滚珠',dx,8]];
        if(key==='tape')refs=[[67,'穿带底板',-dx,-36],[198,'后绑带',-dx,34],[199,'前绑带',dx,24]];
        if(key==='mast')refs=[[68,'横梁',dx,-10],[20,'转接块',dx,-39],[23,'左直管',-dx,-16]];
        if(key==='echo')refs=[[121,'J402 · 7',dx*.58,-36],[13,'J101 · 10',-dx,32],[150,'EC',dx,-6]];
        if(key==='core')refs=[[19,'占位块',dx,-8],[163,'留槽托架',-dx,12]];
        if(key==='service')refs=[[131,'PCB4',dx,-8],[68,'横梁',-dx,12]];
        if(key==='small')refs=[[69,'外座',dx,2],[72,'内座',dx,-3],[234,'限位塞',-dx,-21],[235,'软片',dx,-14]];
        if(key==='magnet')refs=[[69,'头部磁座',dx,-34],[72,'壳内磁座',-dx,27]];
        if(key==='axle')refs=[[275,'带轮侧',dx,25],[276,'内圈隔套',-dx,0],[277,'轴环侧',dx,-19]];
        if(key==='rearCaster')refs=[[273,'套管',-dx,16],[94,'支架',-dx,-22],[108,'滚珠',dx,18]];
        if(key==='fitdrive')refs=[[241,'电机沉头',dx,0],[245,'轮轴沉头',dx,19],[155,'连接座',-dx,-32]];
        if(key==='balance')refs=[[77,'钢块占位',-dx,-19],[76,'槽体',-dx,17],[94,'后支架',dx,25]];
        if(key==='drive')refs=[[0,'左轮',-dx,0],[2,'右轮',dx,0],[80,'左电机',-dx,-25],[87,'右电机',dx,-25]];
        if(key==='power')refs=[[4,'电池占位',-dx,12],[162,'功率板',dx,-16],[7,'主板',-dx,-20]];
        if(key==='contact')refs=[...[0,2,108,24,29,34].map((v,i)=>[v,['左轮','右轮','后支撑','滚珠 1','滚珠 2','滚珠 3'][i],
          [dx,dx,-dx,dx,-dx,-dx][i],[24,-35,18,14,-14,29][i]])];
      }
      if(!refs.length||(!refs.some(r=>r[0]===current)&&!['all','head','body','p2'].includes(key)))
        refs.push([current,parts[current].label.slice(0,14),dx,-30]);
      for(const [id,name,x,y] of refs)if(here(id)){
        const ec=key==='echo'&&!isolated?{121:[37.5931,3.75006,-17.00074],13:[4.06981,14.39012,-19.8969],150:[52.075,-22,-5.075]}[id]:null;
        const anchor=ec|| (id===24?[parts[id].center[0],parts[id].center[1],parts[id].lo[2]+.15]:parts[id].center);
        marker(anchor,name,x,y,current===id);
      }
    }
    const unit=[.1,.2,.5,1,2,5,10,20,50,100,200].filter(x=>x*cam.scale<Math.min(102,w*.26)).pop()||.1;
    const len=unit*cam.scale,y=h-20;
    line(18,y,18+len,y,'#c9e0df',1.6);for(const x of [18,18+len])line(x,y-4,x,y+3,'#c9e0df',1.5);
    put('text',{x:18,y:y-9,'font-size':12,fill:'#d4e6e3'},unit+' mm');
    for(const [i,col] of ['#ffa777','#74dfc2','#97caff'].entries()){
      const x=w-47,y0=46,dx=22*cam.right[i],dy=-22*cam.up[i];
      line(x,y0,x+dx,y0+dy,col,2);put('text',{x:x+dx*1.46,y:y0+dy*1.46+4,'text-anchor':'middle',fill:col,'font-size':11},'前左上'[i]);
    }
    if(points.length===2)line(...map(points[0].point),...map(points[1].point),'#ffbc66',2);
    points.forEach((p,i)=>marker(p.point,i?'B':'A',i?25:-25,-27,true));
  }

  function camera(){
    w=stage.clientWidth;h=stage.clientHeight;
    cam=A.frame(yaw,pitch,center,Math.min(w,h)*zoom/diameter);
  }
  function render(quick=false){
    camera();fast=quick;
    clearTimeout(settle);
    if(quick)settle=setTimeout(()=>render(),165);
    if(dirty)return;
    dirty=requestAnimationFrame(()=>{
      dirty=0;
      // A hidden pane can be laid out at zero width between two rapid view switches.
      // ResizeObserver schedules the next frame when the canvas is visible again.
      camera();
      if(!w||!h)return;
      const ratio=Math.min(Math.max(1.3,window.devicePixelRatio||1),2,Math.sqrt((fast?200000:1650000)/(w*h)));
      draw(visible,cam,w,h,ratio,current,fast);
      overlay();$('ratio').textContent=Math.round(zoom*100)+'%';
      $('driver').textContent='本地模型 · mm';
      for(const [k,[,a,b]] of Object.entries(views))
        press('view-'+k,Math.abs(Math.sin((a-yaw)/2))<.00001&&Math.abs(pitch-b)<.00001);
    });
  }
  function pick(x,y){
    camera();
    const p=A.hit(visible,cam,x-w/2,y-h/2,measure&&$('shellhit').checked||isolated);
    if(!p){$('tip').textContent='这个位置没有可选表面。可以旋转或放大再选。';return}
    current=p.part.id;
    if(measure){
      if(points.length===2)points=[];
      points.push(p);
    }
    refresh();
  }
  function local(e){
    const r=stage.getBoundingClientRect();
    return [e.clientX-r.x,e.clientY-r.y];
  }
  function rotate(x,y){
    yaw-=x*.008;pitch=clamp(pitch+y*.008,-Math.PI/2,Math.PI/2);
  }
  function zoomAt(x,y,ratio){
    const target=cam.point(x-w/2,y-h/2,0);
    const old=zoom;
    zoom=clamp(zoom*ratio,.25,38);
    center=A.plus(target,A.mul(A.minus(center,target),old/zoom));
  }
  const fingers=new Map();
  let dragging=false,origin;
  canvas.addEventListener('pointerdown',e=>{
    if(e.button!==0)return;
    canvas.setPointerCapture(e.pointerId);origin=local(e);
    fingers.set(e.pointerId,origin);dragging=fingers.size>1;
  });
  canvas.addEventListener('pointermove',e=>{
    const prev=fingers.get(e.pointerId);
    if(!prev)return;
    const next=local(e),[x,y]=next;
    if(!dragging&&Math.hypot(x-origin[0],y-origin[1])<4)return;
    dragging=true;
    if(fingers.size===2){
      const [,other]=[...fingers].find(([id])=>id!==e.pointerId);
      const sep=pt=>Math.hypot(pt[0]-other[0],pt[1]-other[1]);
      if(sep(prev)>6&&sep(next)>6){
        zoomAt((x+other[0])/2,(y+other[1])/2,sep(next)/sep(prev));
      }
    }else if(fingers.size===1){
      const dx=x-prev[0],dy=y-prev[1];
      if(pan||e.shiftKey)center=cam.point(-dx,-dy,0);else rotate(dx,dy);
    }
    fingers.set(e.pointerId,next);render(true);
  });
  canvas.addEventListener('pointerup',e=>{
    if(!fingers.has(e.pointerId))return;
    fingers.delete(e.pointerId);
    if(!dragging&&!fingers.size)pick(...local(e));else render();
  });
  for(const ev of ['lostpointercapture','pointercancel'])canvas.addEventListener(ev,e=>fingers.delete(e.pointerId));
  canvas.addEventListener('wheel',e=>{
    e.preventDefault();zoomAt(...local(e),Math.exp(-clamp(e.deltaY,-160,160)*.002));render(true);
  },{passive:false});
  canvas.addEventListener('keydown',e=>{
    if(e.ctrlKey||e.altKey||e.metaKey)return;
    const a={ArrowLeft:[-16,0],ArrowRight:[16,0],ArrowDown:[0,16],ArrowUp:[0,-16]}[e.key];
    if(a){rotate(...a);render(true)}
    else if(['+','='].includes(e.key))$('plus').click();
    else if(e.key==='-')$('minus').click();
    else if(e.key==='0')$('home').click();
    else if(e.key==='Escape'){measure=pan=false;points=[];refresh()}
    else return;
    e.preventDefault();
  });
  preset('all');
  if(location.hash!=='#old'){
    $('setup').value='straight';
    $('setup').onchange();
    if(location.hash==='#drive')preset('fitdrive');
    const fragment=location.hash.slice(1);
    if(/^fit[BC](-p[1-4])?$/.test(fragment)||fragment==='fitC-echo'){
      $(fragment.split('-')[0]).click();
      preset(fragment.split('-')[1]||'body');
    }
    if(['balance','axle','rearCaster','small','fitdrive','mast','service','underside'].includes(fragment))
      preset(fragment);
  }
  new ResizeObserver(()=>render()).observe(stage);
  }catch(e){
    $('problem').hidden=false;$('problem').textContent='模型读取失败。请检查文件是否完整。'+e.message;
    throw e;
  }
})();
