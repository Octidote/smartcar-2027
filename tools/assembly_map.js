'use strict';
(() => {
const $=id=>document.getElementById(id);
const data=JSON.parse($('boards-data').textContent);
const map=$('map'), NS='http://www.w3.org/2000/svg';
const initial={PCB1:'J1',PCB2:'D1',PCB3:'J401',PCB4:'J503'};
let version='A', name='PCB2', ref='D1', side=1, network='', selectedPin='', filter='first';
let view, baseWidth, scene, degree=1;
const gestures=new Map();
const board=()=>data[name][version];
const item=()=>board().items[ref];
const mine=(r=ref)=>board().pads.filter(p=>p.ref===r);
const sameFace=p=>p.hole>0||board().items[p.ref].side===side;
const show=x=>Number(x).toFixed(2).replace('-0.00','0.00');
const face=x=>x===1?'顶面':'背面';
const oriented=x=>side===1?x:-x;
const sign=()=>side===1?1:-1;
const visiblePart=r=>board().items[r].side===side||mine(r).some(p=>p.hole);
function text(id,str){$(id).textContent=str}
function field(el,attrs){
  for(const [key,value] of Object.entries(attrs)) el.setAttribute(key,String(value));
  return el;
}
function svg(parent,kind,attrs,str){
  const node=field(document.createElementNS(NS,kind),attrs);
  if(str!==undefined) node.textContent=str;
  parent.append(node);
  return node;
}
function button(container,title,onClick,active=false){
  const b=document.createElement('button');
  b.textContent=title; b.type='button';
  b.onclick=onClick;
  if(active) b.className='active';
  container.append(b);return b;
}
function mark(id,attr,val){
  for(const b of $(id).querySelectorAll('button')) b.setAttribute('aria-pressed',b.dataset[attr]===String(val));
}
function resizeView(){
  const [l,b,r,t]=board().bounds;
  const f=Math.max(.42,map.clientWidth/Math.max(1,map.clientHeight));
  baseWidth=Math.max(r-l+6,(t-b+6)*f);
  if(!view) view={x:oriented((l+r)/2),y:-(t+b)/2,scale:1};
  view.scale=Math.max(1,Math.min(18,view.scale));
  const width=baseWidth/view.scale, height=width/f;
  view.x=Math.min(Math.max(view.x,Math.min(oriented(l),oriented(r))),Math.max(oriented(l),oriented(r)));
  view.y=Math.min(Math.max(view.y,-t),-b);
  field(map,{viewBox:[view.x-width/2,view.y-height/2,width,height].join(' ')});
  const px=map.clientWidth/width;
  text('zoom',`${view.scale.toFixed(1)}×　10 mm ≈ ${Math.round(10*px)} px`);
  const newDegree=px>=31?4:px>=19?3:px>=11?2:1;
  if(degree!==newDegree){degree=newDegree;draw()}
}
function fit(){
  view=null;resizeView();draw();
}
function magnify(factor,x=view.x,y=view.y){
  const ratio=Math.max(1,Math.min(18,view.scale*factor))/view.scale;
  view={x:x+(view.x-x)/ratio,y:y+(view.y-y)/ratio,scale:view.scale*ratio};
  resizeView();
}
function center(){
  const part=item(), ps=mine(), xs=ps.map(p=>p.x),ys=ps.map(p=>p.y);
  const span=Math.max(12,Math.max(...xs)-Math.min(...xs)+8,Math.max(...ys)-Math.min(...ys)+8);
  view={x:oriented(part.pos[0]),y:-part.pos[1],scale:Math.min(10,baseWidth/span*Math.min(1,map.clientHeight/map.clientWidth))};
  resizeView();draw();
}
function point(event){
  const loc=map.createSVGPoint();
  loc.x=event.clientX;loc.y=event.clientY;
  return loc.matrixTransform(map.getScreenCTM().inverse());
}
function titleAt(x,y,size,title,color='#fcfff9'){
  return svg(map,'text',{x:oriented(x),y:-y,'text-anchor':'middle','dominant-baseline':'central',
    'font-size':size,'font-weight':'bold',fill:color,stroke:'#153836','stroke-width':size*.21},title);
}
function draw(){
  const b=board(),current=item(),project=side!==current.side&&!visiblePart(ref);
  map.replaceChildren();
  scene=svg(map,'g',{transform:`scale(${sign()} 1)`});
  svg(scene,'polygon',{points:b.edge,fill:'#18534b',stroke:'#80ac98','stroke-width':.16});
  for(const [id,x,y,dia] of b.mounts){
    svg(scene,'circle',{cx:x,cy:-y,r:dia/2,fill:'#0d2828',stroke:'#99b7a7','stroke-width':.14});
    if(degree>1) titleAt(x,y,.65,id,'#bfdad1');
  }
  for(const [x,y,dia] of b.vias) svg(scene,'circle',{cx:x,cy:-y,r:dia/2,fill:'#0b3835',stroke:'#7cb09c','stroke-width':.04});
  for(const part of Object.values(b.items)){
    if(part.side!==side) continue;
    const status=part.id===ref?'chosen':part.risk.length?'alert':(part.linked||part.moved)&&version!=='A'?'moved':'';
    svg(scene,'polygon',{points:part.shape,class:'land '+status,'data-ref':part.id});
  }
  if(project) svg(scene,'polygon',{points:current.shape,fill:'none',stroke:'#ffdc87','stroke-width':.13,
                                  'stroke-dasharray':'.27 .14','data-ref':ref});
  for(const p of b.pads){
    const active=network&&p.net===network;
    if(!sameFace(p)&&p.ref!==ref) continue;
    const style=active?'match':p.ref===ref?'chosen pin':'pin';
    const el=svg(scene,'polygon',{points:p.shape,'data-ref':p.ref,'data-pad':p.id,class:style});
    if(!sameFace(p)) field(el,{style:'fill:none;stroke:#ffe5a9;stroke-width:.08;stroke-dasharray:.22 .12'});
    svg(el,'title',{},`${p.ref} · ${p.pin}　${p.net}`);
    if(p.hole) svg(scene,'circle',{cx:p.x,cy:-p.y,r:p.hole/2,fill:'#102c2b','pointer-events':'none'});
  }
  if(degree>1){
    for(const part of Object.values(b.items)){
      if(part.side!==side||part.id===ref||part.id.startsWith('TP')) continue;
      const [x,y]=part.pos;
      if(mine().some(p=>Math.hypot(p.x-x,p.y-y)<1.35)) continue;
      if(degree>2||/^[DJULQF]/.test(part.id)) titleAt(x,y,degree>2?.54:.79,part.id,'#dcf0e6');
    }
  }
  for(const p of b.pads){
    const hit=network&&p.net===network;
    if(p.ref!==ref&&!hit||!sameFace(p)&&p.ref!==ref) continue;
    const color=p.id===selectedPin?'#fcfaf2':hit?'#8bffec':'#ffdd8a';
    if(hit){
      svg(scene,'circle',{cx:p.x,cy:-p.y,r:p.hole?p.hole/2+.48:.57,fill:'none',
        stroke:'#67ecdc','stroke-width':degree>2?.07:.15,'pointer-events':'none'});
    }
    if(p.ref===ref&&(degree>1||p.hole||mine().length<=3)){
      const dense=mine().length>12;
      if(dense&&degree<4&&p.pin!=='1'&&p.id!==selectedPin) continue;
      const size=p.hole ? .74 : dense ? (degree<4 ? .62 : .34) : .54;
      const label=p.mark==='K'?'2 K':p.pin;
      titleAt(p.x,p.y,size,label,color);
    }
  }
  const [x,y]=current.pos;
  if(degree===1) svg(scene,'circle',{cx:x,cy:-y,r:2.15,stroke:'#ffd176',fill:'none',
                                 'stroke-width':.25,'stroke-dasharray':'.4 .17','pointer-events':'none'});
  const [left,bottom,right,top]=b.bounds;
  const f=degree===1?1.85:.8, useBelow=y>top-4;
  const pinY=mine().length>12&&degree>1 ? y : y+(useBelow?-3.5:3.5);
  const pinX=Math.min(right-2.7,Math.max(left+2.7,x));
  const idTag=titleAt(pinX,pinY,f,ref,'#ffe0a4');
  idTag.setAttribute('stroke-width',String(f*.29));
  text('tag',`${name} · ${version==='A'?'原版':version==='C'&&board().revision==='B'?'C 套 · B 板':version+' 版'} · ${face(side)} · ${ref}${project?'（投影）':''}`);
  text('orient',side===1?(name==='PCB2'?'D1 朝右 →':'顶面朝上'):(name==='PCB2'?'← D1 在左 · 背面':'已左右翻转 · 背面'));
  map.setAttribute('aria-label',`${name} ${face(side)} 焊点图 已选 ${ref}`);
}
function highlight(p){
  network=p.net;selectedPin=p.id;
  detail();draw();
  const btn=$('pads').querySelector('.active');
  if(btn) $('pads').scrollTop=btn.offsetTop-$('pads').firstElementChild.offsetTop;
  if(mine().length>12){
    view.x=oriented(p.x); view.y=-p.y;
    view.scale=Math.max(view.scale,Math.min(18,baseWidth*42/map.clientWidth));
    resizeView();draw();
  }
}
function detail(){
  const part=item(), other=data[name][version==='B'?'A':'B'].items[ref], [x,y]=part.pos;
  const changed=other&&(other.pos[0]!==x||other.pos[1]!==y||other.pos[2]!==part.pos[2]);
  const warn=[];
  let memo=part.memo;
  if(side!==part.side&&!visiblePart(ref)){
    warn.push(`虚线只标投影。焊盘在${face(part.side)}，请翻板确认。`);
    memo='';
  }else if(side===2){
    if(version==='A'&&ref==='J201'&&name==='PCB2') memo='此批不装座。背面左孔 1 是 V3V3_D，右孔 2 是地。断电接线并固定。';
    if(version==='A'&&ref==='J1'&&name==='PCB2') memo='只测孔，不装座。1 是 V3V3_A，2 接地，3 是 ADC0。';
  }
  if(part.risk.length) warn.push(`原版需避让　${part.risk.join('，')}。`);
  if(version==='A'&&name==='PCB2'&&ref.startsWith('J')) warn.push('这批所有插座留空。');
  if(version==='A'&&name==='PCB2'&&ref==='R201') warn.push('保留 R201，旁边的 J201 不装插座。');
  if(version!=='A'&&name==='PCB2') warn.push('此图不适用于已下单的板。');
  if(version!=='C'&&['J101','J402'].includes(ref))warn.push('旧版接法，切勿接 C 版 EC。');
  if(version==='C'&&['J101','J402'].includes(ref))warn.push('只用 C 版回读线束。');
  text('partid',ref);
  const tag=version==='A'&&name==='PCB2'?(part.phase?`首测 ${part.phase} 组`:ref==='J201'?'只接线':'先留空'):
            !other?'C 版新增':part.linked?'联锁变更':changed?'位置不同':version==='A'?'原版对照':'复核位号';
  text('phase',tag);
  text('desc',[part.value,part.model].filter(Boolean).join(' · '));
  const packageName=name==='PCB2'&&ref.startsWith('D')?'封装名含 LED，仅按 VEMD10940F 选料':part.stock;
  text('foot',[part.code,packageName].filter(Boolean).join('　'));
  text('position',`${face(part.side)}　X ${show(x)}　Y ${show(y)}　${part.pos[2]}°${part.visible?'':'　查图定位'}`+
    (changed?`　｜　${version!=='B'?'B 版':'原版'} X ${show(other.pos[0])}　Y ${show(other.pos[1])}`:''));
  text('warning',warn.join(' '));text('msg',memo);
  const list=$('pads');
  list.replaceChildren();
  for(const p of mine()){
    const el=button(list,'',()=>highlight(p),p.id===selectedPin);
    const no=document.createElement('b'),net=document.createElement('span'),hint=document.createElement('em');
    no.textContent=p.pin;
    net.textContent=p.net.startsWith('NET_')?'独立焊盘':p.net;
    hint.textContent=p.mark||(p.hole?`Ø${Number(p.hole.toFixed(2))}`:'');
    el.append(no,net,hint);
    el.title=`${ref} · ${p.pin}  X ${show(p.x)}  Y ${show(p.y)}${p.hole?`  孔径 ${Number(p.hole.toFixed(2))} mm`:''}`;
  }
  const matches=board().pads.filter(p=>p.net===network);
  const shown=matches.filter(sameFace);
  if(!network) text('network','点脚号高亮同网焊盘。独立焊盘请按原理图核对。');
  else {
    const ids=shown.slice(0,8).map(p=>p.ref+'·'+p.pin);
    const where=ids.length?'　'+ids.join('　')+(shown.length>8?'…':''):'';
    text('network',`${network}　当前面 ${shown.length} / 全板 ${matches.length}${where}`);
  }
  $('clear').disabled=!network;
}

function pick(id,close=true,changeSide=true){
  if(!board().items[id]) return;
  const prev=side;
  ref=id;network='';selectedPin='';
  if(changeSide&&!visiblePart(ref)) side=item().side;
  mark('side','s',side);
  if(prev!==side&&view) view.x=-view.x;
  if(!$('pick').querySelector('option[value="'+id+'"]')){ $('lookup').value='';search(); }
  $('pick').value=id;
  detail();if(close) center();else draw();
  for(const btn of $('results').children) btn.classList.toggle('active',btn.textContent===id);
}
function matching(q){
  const key=q.trim().toUpperCase();
  const items=Object.values(board().items);
  if(!key) return items;
  const exact=items.filter(i=>i.id===key);
  if(exact.length) return exact;
  return items.filter(i=>[i.id,i.code,i.model,i.value,i.stock,...mine(i.id).map(p=>p.net)]
    .some(x=>x.toUpperCase().includes(key)));
}
function search(apply=false){
  const q=$('lookup').value.trim(), matches=matching(q);
  $('pick').replaceChildren();
  for(const m of matches) $('pick').append(new Option([m.id,m.value||m.model,m.code].filter(Boolean).join('　'),m.id));
  if(matches.some(m=>m.id===ref)) $('pick').value=ref;
  if(!matches.length){
    text('queryText',`${name} 无匹配。请核对板号，或清空搜索框。`);
    return;
  }
  text('queryText',q?`${matches.length} 个匹配。按回车定位，或在列表选择。`:'');
  if(apply) pick($('pick').value||matches[0].id);
}
function quick(){
  const items=Object.values(board().items);
  const groups=[
    ['first','首焊四件',i=>name==='PCB2'&&version==='A'&&i.phase==='A'],
    ['b','参考源',i=>name==='PCB2'&&version==='A'&&i.phase==='B'],
    ['c','放大器',i=>name==='PCB2'&&version==='A'&&i.phase==='C'],
    ['interlock','联锁改动',i=>i.linked],
    ['j','接口',i=>i.id.startsWith('J')],['u','芯片',i=>i.id.startsWith('U')],
    ['d','二极管',i=>i.id.startsWith('D')],['tp','测点',i=>i.id.startsWith('TP')],
    ['risk','避让',i=>i.risk.length],['moved','已移动',i=>i.moved],
    ['hidden','未印位号',i=>!i.visible&&!i.id.startsWith('TP')],
    ['all','全部',()=>true],
  ].filter(g=>items.some(g[2]));
  if(!groups.some(g=>g[0]===filter)) filter=groups[0][0];
  $('quick').replaceChildren();$('results').replaceChildren();
  for(const [key,label,test] of groups){
    button($('quick'),label,()=>{filter=key;quick()},key===filter);
    if(key!==filter) continue;
    const visible=items.filter(test);
    if(key==='first'){
      const order=['R201','C5','R1','D1'];
      visible.sort((a,b)=>order.indexOf(a.id)-order.indexOf(b.id));
    }
    text('count',`${visible.length} 个位置`);
    for(const part of visible){
      const btn=button($('results'),part.id,()=>{$('lookup').value='';search();pick(part.id)},part.id===ref);
      btn.title=part.value||part.model;
    }
  }
}
function load(nextName=name,nextVersion=version,preserve=false){
  name=nextName;version=nextVersion;
  const absent=preserve&&!board().items[ref]?ref:'';
  if(absent)preserve=false;
  if(!preserve){ref=initial[name];side=1;filter=version==='A'?'first':'moved'}
  else filter=version==='A'?'risk':'moved';
  if(version==='C'&&board().revision==='C'){
    filter='interlock';
    if(!preserve)ref=name==='PCB1'?'J101':'J402';
  }
  network='';selectedPin='';
  mark('boards','b',name);mark('rev','v',version);mark('side','s',side);
  const base=version==='C'?(board().revision==='C'?
    '联锁 C · J402-7 直连 J101-10。PCB1、PCB3 和线束须同版。只做断电复核。':
    '联锁 C 套件沿用 '+name+' B 版。到货 PCB2 请切回原版。'):
    version==='A'?name==='PCB2'?
    '已下单 PCB2 · 首焊只装 R201、C5、R1、D1。五个插座全部留空。J201 只接固定线或夹具。':
    '原版归档 · 存在装配冲突。PCB1 与 PCB3 许可线断开时有风险，暂停制板和带电驱动。':
    'B 版 · 只复核间距。PCB1 与 PCB3 仍有断线风险，暂停制板和带电驱动。已下单 PCB2 用原版。';
  text('notice',(absent?'此版本无 '+absent+'，已回到 '+ref+'。':'')+base);
  $('lookup').value='';search();quick();detail();
  if(preserve&&view&&view.scale>1.5) center();else fit();
}
$('boards').onclick=e=>{const b=e.target.closest('button');if(b) load(b.dataset.b,version)};
$('rev').onclick=e=>{const b=e.target.closest('button');if(b) load(name,b.dataset.v,true)};
$('side').onclick=e=>{
  const btn=e.target.closest('button');
  if(!btn||Number(btn.dataset.s)===side) return;
  side=Number(btn.dataset.s);view.x=-view.x;mark('side','s',side);resizeView();draw();detail();
};
$('plus').onclick=()=>magnify(1.6);$('minus').onclick=()=>magnify(1/1.6);
$('focus').onclick=center;$('fit').onclick=fit;
$('clear').onclick=()=>{network='';selectedPin='';detail();draw()};
$('pick').onchange=()=>pick($('pick').value);
$('lookup').oninput=()=>search();
$('lookup').form.onsubmit=e=>{e.preventDefault();search(true)};
map.addEventListener('wheel',e=>{e.preventDefault();const p=point(e);magnify(e.deltaY<0?1.3:1/1.3,p.x,p.y)},{passive:false});
let pending=null;
const distance=()=>{const [a,b]=[...gestures.values()];return Math.hypot(a.x-b.x,a.y-b.y)};
map.onpointerdown=e=>{
  if(e.button!==0) return;
  const el=e.target.closest('[data-ref]');
  pending=gestures.size||!el?null:{id:el.dataset.ref,pad:el.dataset.pad,x:e.clientX,y:e.clientY};
  gestures.set(e.pointerId,{x:e.clientX,y:e.clientY});
  map.setPointerCapture(e.pointerId);map.classList.add('drag');
};
map.onpointermove=e=>{
  const prev=gestures.get(e.pointerId);
  if(!prev)return;
  const scale=baseWidth/view.scale/map.clientWidth;
  const d=gestures.size===2?distance():0;
  if(pending&&Math.hypot(e.clientX-pending.x,e.clientY-pending.y)>5) pending=null;
  gestures.set(e.pointerId,{x:e.clientX,y:e.clientY});
  if(d>5){
    const [a,b]=[...gestures.values()],p=point({clientX:(a.x+b.x)/2,clientY:(a.y+b.y)/2});
    magnify(distance()/d,p.x,p.y);
  }else if(!pending){
    view.x-=(e.clientX-prev.x)*scale;view.y-=(e.clientY-prev.y)*scale;
    resizeView();
  }
};
map.onpointerup=e=>{
  const click=pending;
  pending=null;gestures.delete(e.pointerId);
  if(!gestures.size) map.classList.remove('drag');
  if(click){
    $('lookup').value='';search();
    pick(click.id,false,false);
    const pin=board().pads.find(p=>p.id===click.pad);
    if(pin) highlight(pin);
  }
};
map.onpointercancel=map.onlostpointercapture=e=>{
  if(!gestures.has(e.pointerId)) return;
  pending=null;gestures.delete(e.pointerId);
  if(!gestures.size)map.classList.remove('drag');
};
new ResizeObserver(()=>{if(view){resizeView();draw()}}).observe(map);
const direct=/^#([ABC])-(PCB[1-4])-([A-Z]+[0-9]+)(?:-(\d+))?$/.exec(location.hash);
if(direct&&Object.hasOwn(data[direct[2]][direct[1]].items,direct[3])){
  load(direct[2],direct[1]);pick(direct[3]);
  const p=mine().find(p=>p.pin===direct[4]);if(p)highlight(p);
}else load();
})();
