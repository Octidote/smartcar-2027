(()=>{
  'use strict';
  const $=key=>document.getElementById(key),api=LampFace,run=api.make(model,Sight);
  const colors={clear:'#067253',marginal:'#bf7025',blocked:'#a1afb4',overlap:'#613d69'};
  const names={clear:'直达',marginal:'余量不足',blocked:'不直达',overlap:'与球重叠'};
  const keys=['diameter','lift','distance','azimuth','cover','top','above','margin','pitch','trim','offset'];
  const fmt=n=>Number.isFinite(n)?n.toFixed(1):'无解';
  const lens=bits=>model.windows.flatMap(([id],i)=>bits&(1<<i)?[id]:[]).join('、')||'无';
  const coord=(input)=>Object.assign(document.createElement('input'),input);
  const row=(tbody,cells)=>{
    const tr=tbody.insertRow();
    for(const text of cells)tr.insertCell().textContent=text;
  };
  let report;
  for(const [i,id] of keys.entries()){
    const [min,max]=api.limits[id];
    const label=document.createElement('label');label.textContent=api.labels[id];
    label.append(coord({id,type:'number',step:'any',min,max,required:true}));
    $(i<4?'base':'extra').append(label);
  }
  for(const d of [300,250,200,150,100,0]){
    const btn=document.createElement('button');btn.textContent=d;
    btn.onclick=()=>{$('distance').value=d;update();};
    $('steps').append(btn);
  }
  function axis(a,r){
    const scale=Math.max(350,a.distance,...[r.safe.cut,r.plain.cut].filter(Number.isFinite))*1.04;
    const x=d=>28+545*Math.min(d,scale)/scale;
    const px=x(r.plain.cut),sx=x(r.safe.cut),value=x(a.distance);
    const anchor=value<98?'start':value>505?'end':'middle';
    $('axis').innerHTML='<rect x="28" y="30" width="545" height="10" fill="#c8e6d9" rx="4"/>'+
        '<rect x="28" y="30" width="'+(sx-28)+'" height="10" fill="#ecc791"/>'+
        '<rect x="28" y="30" width="'+(px-28)+'" height="10" fill="#9dabb3"/>'+
        '<path stroke="#123532" stroke-width="2" d="M'+value+' 23v23"/>'+
        '<text x="'+value+'" y="17" text-anchor="'+anchor+'" style="font-size:18px">当前 '+fmt(a.distance)+' mm</text>'+
        '<text x="28" y="64" style="font-size:17px">0　近</text><text x="573" y="64" text-anchor="end" style="font-size:17px">远　'+Math.round(scale)+' mm</text>';
  }
  function chart(a,r) {
    const markers=r.disk.map(p=>'<circle cx="'+(160+124*p.x/(a.cover/2))+'" cy="'+(155-124*p.y/(a.cover/2))+
      '" r="3.1" fill="'+colors[p.code]+'"><title>x '+fmt(p.x)+'，y '+fmt(p.y)+'，'+names[p.code]+'，含余量 '+lens(p.mask)+'</title></circle>');
    $('map').innerHTML='<circle cx="160" cy="155" r="129" stroke="#cbded4" fill="#f4f8f6"/>'+
      '<path d="M30 155H290 M160 26V284" stroke="#c4d6cd" stroke-dasharray="3 4"/>'+
      '<text x="160" y="16" text-anchor="middle">+y</text><text x="160" y="305" text-anchor="middle">−y</text>'+
      '<text x="17" y="160" text-anchor="middle">近</text><text x="303" y="160" text-anchor="middle">远</text>'+markers.join('');
    $('legend').innerHTML=Object.entries(names).map(([k,n])=>'<span><i class="key" style="background:'+colors[k]+'"></i>'+
      n+' '+r.disk.filter(p=>p.code===k).length+'</span>').join('');
    $('refs').replaceChildren();
    for(const [name,p] of [['灯心',r.centerRay],['远端边缘',r.far]]){
      row($('refs'),[name,p.code==='overlap'?'与球重叠':lens(p.mask)]);
    }
    const hits=r.disk.filter(p=>p.mask).length;
    $('gridText').textContent=hits?'假设面有 '+hits+' 个采样点满足余量。实际是否从这里出光需要测量。':
      '离散点未找到满足余量的路径。仅凭这些采样点不能断定整个灯面都被挡住。';
    $('gridNote').textContent='统一高度 '+fmt(a.top)+' mm';
  }
  function paint(a,r) {
    $('status').textContent={blocked:'即使按整面出光，球壳仍挡住直射光',
      margin:'仅看球壳有机会直达，但达不到预留间隙',
      possible:'仅看球壳，仍有机会满足间隙'}[r.status];
    for(const k of ['plain','safe']){
      const b=r[k], finite=Number.isFinite(b.cut);
      $(k).textContent=!finite?'无解':b.cut<=0?'无下界':fmt(b.cut)+' mm';
      $('q'+k).textContent=!finite?'窗心已在所留间隙内':b.cut<=0?'无法排除近处路径':b.id+' 最有利，灯心距须大于此值';
    }
    $('detail').textContent='当前球心高 '+fmt(r.center)+' mm，水平放置时窗心高 '+fmt(r.height)+
      ' mm。若只有灯心正上方发光，忽略板边时至少需约 '+fmt(r.plain.reach)+
      ' mm 才能绕过球面。预留间隙 '+fmt(a.margin)+' mm。';
    axis(a,r);chart(a,r);
    $('list').hidden=!r.given.length;$('records').replaceChildren();
    const overlaps=r.given.some(p=>p.code==='overlap');
    $('msg').className=overlaps?'warn':'';
    $('msg').textContent=!r.given.length?'还没有实测点。上方的 241 点全部来自假设。':overlaps?
      '有出光点落入球体或与球面相碰。先复量球底离地、灯心距和出光高度。':'已检查 '+r.given.length+' 处位置，尚未验证光强。';
    r.given.forEach((p,i)=>row($('records'),[i+1,[p.x,p.y,p.h].join(' / '),names[p.code],lens(p.mask)]));
  }
  function update(){
    report=null;
    try{
      const a=Object.fromEntries(keys.map(k=>[k,$(k).valueAsNumber]));
      const r=run(a,$('coords').value);
      paint(a,r);report={a,r};$('issue').textContent='';
    }catch(e){$('issue').textContent=e.message;}
    for(const k of ['bounds','disc','samples'])$(k).hidden=!report;
    for(const k of ['save','print'])$(k).disabled=!report;
  }
  function reset(d){
    const a=api.preset(model,d);for(const k of keys)$(k).value=a[k];update();
  }
  function exportCsv(){
    if(!report)return;
    const {a,r}=report,rows=[['类型','点号','x_mm','y_mm','高度_mm','水平距离_mm','灯点方位_deg','结果',
        '计余量直达','未计余量直达','灯心距下界_mm','留间隙下界_mm',...keys.map(k=>api.labels[k]+(['pitch','trim','azimuth'].includes(k)?'_deg':'_mm'))]];
    for(const [source,set] of [['假设圆面',r.disk],['录入位置',r.given]]){
      set.forEach((p,i)=>rows.push([source,i+1,p.x,p.y,p.h,p.range,p.azimuth,names[p.code],lens(p.mask),
        lens(p.possible),...[r.plain.cut,r.safe.cut].map(x=>Number.isFinite(x)?x||'无下界':'无解'),...keys.map(k=>a[k])]));
    }
    const link=document.createElement('a');link.download='PCB2-灯面几何-非信号实测.csv';
    link.href=URL.createObjectURL(new Blob(['\ufeff'+rows.map(r=>r.join(',')).join('\r\n')+'\r\n'],{type:'text/csv;charset=utf-8'}));
    link.click();setTimeout(()=>URL.revokeObjectURL(link.href),1500);
  }
  document.querySelector('aside').addEventListener('input',update);
  $('small').onclick=()=>reset(240);$('large').onclick=()=>reset(250);
  $('save').onclick=exportCsv;$('print').onclick=()=>window.print();reset(240);
})();
