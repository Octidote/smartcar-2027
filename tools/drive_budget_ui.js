(()=>{
  'use strict';
  const L=DriveBudget,{scene,m}=INPUTS;
  const $=id=>document.getElementById(id);
  const dec=(n,k=2)=>Number.isFinite(n)?n.toFixed(k):'无解';
  const signed=(n,k=1)=>(n>0?'+':'')+dec(n,k);
  const pair=(caption,value)=>'<div><span>'+caption+'</span><b>'+value+'</b></div>';
  const grouped={
    common:{left:'左电机 / g',right:'右电机 / g',acc:'起停幅度 / m/s²',drag:'滚阻上限 / N'},
    mass:{battery:'电池含自带线 / g',head:'完整外头 / g',shell:'整壳 / g',
      feed:'动力单芯 / g/m',logic:'辅助单芯 / g/m',control:'控制单芯 / g/m',slack:'线长余量 / %',
      rearKit:'后部保险与分线 / g',beltKit:'传动件补重 / g',plugs:'线端插头补重 / g',cap:'约束带合计 / g',
      extra:'其余未计入小件 / g',x:'小件位置 X / mm',z:'小件位置 Z / mm'},
    operating:{voltage:'等效电机端电压 / V',velocity:'直线比较速度 / m/s',yaw:'叠加转向 / rad/s'}
  };
  const labels=Object.assign({},...Object.values(grouped));
  for(const [key,set] of Object.entries(grouped)){
    for(const [id,label] of Object.entries(set)){
      const wrapper=document.createElement('label'),i=document.createElement('input');
      wrapper.textContent=label;
      const [min,max]=L.bands[id];
      Object.assign(i,{id,type:'number',min,max,step:'any',value:L.q0[id],required:true});
      i.title='试算范围 '+min+'–'+max;
      wrapper.append(i);
      $(key).append(wrapper);
    }
  }
  function read(){
    const q={...L.q0};
    for(const k of Object.keys(labels)){
      const i=$(k);
      if(!i.validity.valid)throw Error(labels[k]+' 请填 '+i.min+' 至 '+i.max+' 之间的数值');
      q[k]=L.asNum(i.value);
    }
    return L.valid(q);
  }
  const numcell=(a,k=2)=>'<td'+(a===null||a<0?' class="neg"':'')+'>'+dec(a,k)+'</td>';
  function chart(out,spread){
    const pts=out.list.concat(spread.rows.slice(0,4)).map(a=>a.lo).filter(Number.isFinite);
    const high=Math.max(.25,...pts),low=Math.min(-.05,...pts);
    const x=i=>65+i/23*600, y=v=>30+190*(high-v)/(high-low);
    const series=(rows,color,style)=>{
      let gap=true,d='';
      for(const r of rows){
        if(!Number.isFinite(r.lo)){gap=true;continue}
        d+=(gap?'M':'L')+x(r.p.layers)+' '+y(r.lo)+' ';
        gap=false;
      }
      return '<path d="'+d+'" fill="none" stroke="'+color+'" stroke-width="3.5" '+style+'/>';
    };
    let svg='<svg viewBox="0 0 700 315" role="img" aria-label="从无配重到厚度 23 毫米的最低法向反力，后档、中档和质量扰动后对照" font-family="Microsoft YaHei,sans-serif" font-size="17" fill="#23434b">';
    for(const n of [high,0,low]){
      const j=y(n);
      svg+='<path d="M65 '+j+' H665" stroke="'+(n===0?'#a3491f':'#c5d3cf')+'" stroke-width="'+(n===0?2:1)+'"/>';
      if(n!==low||y(low)-y(0)>21)svg+='<text x="56" y="'+(j+6)+'" text-anchor="end">'+dec(n)+'</text>';
    }
    svg+='<text x="35" y="17">N</text>';
    for(const i of [0,4,8,12,16,18,20,23]){
      const j=x(i);
      svg+='<text x="'+j+'" y="246" text-anchor="middle">'+i+'</text>';
    }
    svg+=series(out.list.slice(0,24),'#06665b','')+series(out.list.slice(24),'#586b94','stroke-dasharray="8 5"');
    for(const z of spread.rows.slice(0,4)){
      if(z.lo!==null) svg+='<circle cx="'+x(z.p.layers)+'" cy="'+y(z.lo)+'" r="6" fill="#a44a1c" stroke="white" stroke-width="1.5"/>';
    }
    svg+='<text x="680" y="269" text-anchor="end">钢片厚度 / mm</text>';
    svg+='<path d="M60 290h32" stroke="#06665b" stroke-width="4"/><text x="101" y="296">后档</text><path d="M189 290h35" stroke="#586b94" stroke-width="3.5" stroke-dasharray="8 5"/><text x="232" y="296">中档</text><circle cx="335" cy="290" r="6" fill="#a44a1c"/><text x="351" y="296">后档含重量扰动</text></svg>';
    $('chart').innerHTML=svg;
  }
  const pathReader=LampPath(geom,null,null,null);
  let pathStudy=null,pathToken=0;
  function unlinkPath(msg='未载入侧拍记录。请保留侧拍页的原文件，换参数后重新核对。'){
    pathToken++;pathStudy=null;
    $('matched').checked=false;
    $('pathLabel').textContent=msg;
  }
  function slope(p,q,cap){
    const first=L.firstIssue(m,p,q);
    const points=[['平地',0],['缓坡',1],['缓坡',1.9],['缓坡',2],['理想球冠',cap.slope]];
    if(pathStudy)points.push(['侧拍含余量',pathStudy.grade]);
    const firstMsg=first?'首次异常样例为 '+dec(first.degrees,1)+'°，'+first.reason+'。':'这些样例没有触发接触异常。';
    $('slopeNote').textContent='后档 '+p.layers+' mm，按三组磁力在 0–12° 每 0.1° 取一点。'+firstMsg+
      '这里只比较估重中心值，未计线材扰动，不能据此认定实际爬坡极限。';
    $('slopeRows').innerHTML=points.map(([name,angle])=>{
      const a=L.incline(m,p,q,angle);
      return '<tr><td>'+name+'</td><td>'+dec(angle,2)+'</td>'+numcell(a.wheel,3)+numcell(a.rear,3)+
        (a.mu===null?'<td>无法判定</td>':numcell(a.mu,3))+numcell(a.gear,2)+'<td>'+a.reason+'</td></tr>';
    }).join('');
  }
  function displayCoast(p,q){
    const d=L.coast(m,p,q,pathStudy);
    $('coastBase').textContent='当前估重下，球心在距灯心 '+dec(d.entry_mm,1)+' mm 处起升。抬高 15 mm 需 '+
      dec(d.lift_work_mJ,1)+' mJ。沿 '+dec(d.arc_mm,1)+' mm 圆弧滚动，按 '+dec(q.drag,3)+' N 再耗 '+
      dec(d.arc_drag_mJ,2)+' mJ。下表另计平地段，速度取 0.18、0.30 和上方的直线比较值。';
    const phase={flat:'耗尽于平地',slope:'耗尽于坡上',crest:'能量可达顶点'};
    $('coastRows').innerHTML=d.rows.map(r=>'<tr><td>'+String(r.speed_mps)+'</td><td>'+r.flat_mm+
      '</td>'+numcell(r.initial_mJ)+numcell(r.at_crest_margin_mJ)+'<td>'+phase[r.phase]+'</td>'+
      numcell(r.rise_mm)+numcell(r.remaining_mm)+'</tr>').join('');
    const clips=$('coastClips');
    clips.replaceChildren();
    for(const t of d.tracks){
      const tr=clips.insertRow();
      for(const text of [t.trial,dec(t.lower_mJ),dec(t.scenario_mJ),String(t.index)])tr.insertCell().textContent=text;
    }
    $('coastFootage').hidden=!d.tracks.length;
  }
  function recalc(){
    let q;
    try{q=read()}catch(e){
      $('status').textContent=e.message;
      $('answers').hidden=$('rpmBox').hidden=true;
      return;
    }
    $('status').textContent='';
    $('answers').hidden=$('rpmBox').hidden=false;
    const out=L.sweep(scene,m,q), spread=L.sensitivity(scene,m,q,out);
    const r=spread.trial,base=out.trial;
    const txt=o=>o?o.p.layers+' mm':'没有可比档位';
    const ref=r?.p.layers??base?.p.layers??20;
    const model=out.fixture.find(v=>v.p.layers===ref);
    const p=model.p;
    $('choice').className=r?'info':'warning';
    $('choice').innerHTML='<b>名义重量下　'+txt(base)+'　　考虑线材与后部重量变化　'+txt(r)+'</b><br>'+
      (r?'可先拿后档 '+ref+' mm 作断电对照。敏感性样例中的最小支承力为 '+dec(r.lo,3)+' N。':
        spread.range?'含失去接触或无解的样例，暂不选钢片。仅列 '+ref+' mm 对照值。':'当前重量超出扰动样例范围，仅显示名义对照。')+
      (q.left!==q.right?' 左右质量不同，请先核对偏载。':'');
    $('stats').innerHTML=pair('线材估重',dec(p.wireMass,1)+' g')+pair('含壳整车估重',dec(p.total,1)+' g')+
      pair(ref+' mm 钢片与垫块',dec(p.steel+p.fill,1)+' g');
    $('cg').textContent='后档 '+ref+' mm 对照，内车重心 X、Y、Z 为 '+p.cg.map(x=>dec(x,2)).join('、')+
      ' mm。原点在球心，向前、左、上为正。空槽反力下界 '+dec(out.list[0].lo,3)+' N。负值或无解时不要使用该档。';
    $('loom').textContent='中心线路径按芯数合计，动力 '+dec(out.wires.feed.m,3)+' m，辅助 '+dec(out.wires.logic.m,3)+
      ' m，控制 '+dec(out.wires.control.m,3)+' m。未计余量，不能直接剪线。';
    $('support').innerHTML=out.fixture.map((v,i)=>'<tr class="'+(r&&r.p.layers===v.p.layers?'best':'')+'"><td>'+
      v.p.layers+' mm</td>'+[v.p.steel,v.p.fill,v.wheel,v.rear,v.head,v.mu,spread.rows[i]?.lo??null].map((x,j)=>numcell(x,j<2?2:3)).join('')+'</tr>').join('');
    const center=out.list[47],rear=out.fixture[3];
    const describe=v=>{const k=L.incline(m,v.p,q,1);return k.mu===null?k.reason:dec(k.wheel,3)+' N，所需摩擦系数 '+dec(k.mu,3)};
    $('center').textContent='若已借到满槽 23 mm 假块，可把同一块从后档前移 7 mm 到中档，两个 7 mm 限位块各放一边。'+
      (spread.range?'含重量变化的起停最低支承力，后档 '+dec(spread.rows[3].lo,3)+' N，中档 '+dec(spread.rows[4].lo,3)+' N。':'')+
      '匀速前爬 1° 的名义最低单轮反力，后档 '+describe(rear)+'，中档 '+describe(center)+'。'+
      (spread.range&&!spread.rows[4].reasons.length?'仅在断电固定后对照。':'中档有异常或资料不足，先查输入。');
    $('matrix').textContent=out.pick?'全部 48 个模型档位中先看'+(out.pick.p.station==='rear'?'后档':'中档')+
      ' '+out.pick.p.layers+' mm。中档只复核了满槽 23 mm 的局部间距。':'全档无可比较结果。';
    chart(out,spread);
    const result=L.screen(m,q,p),{cap,single,rows,demand}=result;
    slope(p,q,cap);
    displayCoast(p,q);
    $('rpm').innerHTML=pair('直行 / rpm',dec(demand.straight,1))+pair('外轮侧 / rpm',dec(demand.fast,1))+pair('内轮侧 / rpm',dec(demand.slow,1));
    $('speeds').innerHTML=rows.map(z=>'<tr><td>'+z.name+'</td><td>'+z.free+'</td><td>'+z.rated+'</td><td>'+
      dec(z.torque,1)+'</td><td>'+dec(z.amps)+' / '+dec(z.stall,1)+'</td>'+numcell(z.lower,1)+
      numcell(z.straight,1)+numcell(z.turn,1)+'</tr>').join('');
    $('margin').textContent='按首行折算，直行 0.18 m/s 的转速差为 '+signed(rows[0].atCross)+
      ' rpm，0.30 m/s 时为 '+signed(rows[0].atCruise)+' rpm。负数表示样例余量不足。内轮侧为负表示要求换向。';
    $('torque').textContent='后档 '+ref+' mm 对照中，平地每侧需求约 '+dec(model.gear,2)+' mN·m。理想球冠入口忽略滚阻、两侧均分约 '+
      dec(single,1)+' mN·m / 侧，对壳需求约 '+dec(cap.torque,1)+' mN·m，内外合成重力矩幅值约 '+dec(cap.aligned,1)+
      ' mN·m。'+(cap.aligned<cap.torque?'按对齐假设，静态力矩不足。':'仍须核实姿态、抓地和接触。')+
      '不能由电机额定扭矩推出能够越灯。';
  }
  const ampFields=()=>[$('peakAmp').value,$('maxAmp').value];
  function currentTable(){
    const values=ampFields();
    let rows,issue;
    try{rows=L.tripWindow(INPUTS.current,...values)}
    catch(err){issue=err.message;rows=L.tripWindow(INPUTS.current,'','')}
    const margin=v=>v===null?'<td>待填</td>':numcell(v,4);
    $('tripRows').innerHTML=rows.map(z=>{
      const [a,b]=z.static_trip_range_a;
      return '<tr><td>'+z.resistor_ohm/1000+' kΩ'+(z.resistor_ohm===3300?'（原值）':'')+'</td>'+
        numcell(z.nominal_trip_a,3)+'<td>'+dec(a,3)+'–'+dec(b,3)+'</td>'+margin(z.lowMargin)+margin(z.highMargin)+
        '<td>'+z.state+'</td></tr>';
    }).join('');
    const pairs=rows.filter(r=>r.state==='仅静态相容');
    $('tripNote').textContent=(issue??(values.some(s=>!s.trim())?'两项都填齐后再比较。':
        pairs.length?'只表示门槛区间可作对照。':'当前四档均不适合这个窗口。'))+
      ' 此处不能推断瞬态峰值、长期温升或实物能否安全起转。';
  }
  const cashIds=['price','first','second','ceiling'];
  function prices(){
    const value=c=>c===null?'待补报价':(c/100).toFixed(2)+' 元';
    try{
      const r=L.quotes(...cashIds.map(id=>$(id).value));
      $('priceResult').textContent='一只含运 '+value(r.once)+'，两只同单 '+value(r.together)+'，分两单合计 '+value(r.apart)+
        '。'+(r.delta===null?'':r.delta>0?'同单超出目标 '+value(r.delta)+'。':'同单未超出目标。')+
        (r.maxEach===null?'请核对预算和首单运费。':'在合计预算内，同单每只应不超过 '+value(r.maxEach)+'。');
    }catch(e){$('priceResult').textContent=e.message}
  }
  const rows=[];
  const cols=['视频编号 / 时间段','壳角 °','左轮 °','右轮 °','误差 ±°','目视滚动'];
  function roll(){
    let seen=0,single=0,review=0;
    const videos=rows.map(r=>r.fields[0].value.trim());
    rows.forEach((r,index)=>{
      const [id,...vals]=r.fields;
      const values=vals.slice(0,4).map(i=>i.value.trim());
      const video=id.value.trim(),sign=index<3?1:-1;
      const tick=vals[4].checked;
      let note='';
      if(!values[0]||!(values[1]||values[2])||!values[3])note=video||tick||values.some(Boolean)?'等完整读数':'待记录';
      else{
        try{
          const f=L.rolling(m,values);
          if(sign*Number(values[0])<0)note='壳角方向与本行不符';
          else if(!video)note='补视频编号和时间段';
          else if(videos.filter(v=>v===video).length>1)note='片段重复，请核实时间段';
          else{
            note=f.side+f.note+'。预计 '+dec(f.expected,1)+'° ± '+dec(f.band,1)+'°';
            if(f.usable&&!tick)note+='，未做目视核对';
            if(f.usable&&tick){if(f.single)single++;else seen++}else review++;
          }
        }catch(e){note=e.message}
      }
      r.note.textContent=note;
    });
    $('records').textContent='六段中已有 '+seen+' 段双轮、'+single+' 段单侧读数相容且勾选了目视滚动，'+review+
      ' 段需要复查读数或画面。其余记录尚不完整或方向、编号待纠正。这里只记录现象，不作官方合规判定。';
  }
  const pack=()=>({version:'SG-ROLL-2',params:read(),amps:ampFields(),prices:cashIds.map(id=>$(id).value),
    motion:rows.map(r=>r.fields.map(i=>i.type==='checkbox'?i.checked:i.value))});
  function load(data){
    if(!['SG-ROLL-1','SG-ROLL-2'].includes(data?.version)||!data.params||!Array.isArray(data.prices)||data.prices.length!==4||
       !data.prices.every(v=>typeof v==='string'&&v.length<=12)||
       !Array.isArray(data.motion)||data.motion.length!==6)throw Error('文件格式或版本不符');
    L.valid(data.params);
    L.quotes(...data.prices);
    const amps=data.version==='SG-ROLL-1'?['','']:data.amps;
    if(!Array.isArray(amps)||amps.length!==2)throw Error('缺少电流对照字段');
    L.tripWindow(INPUTS.current,...amps);
    for(const line of data.motion){
      if(!Array.isArray(line)||line.length!==6||typeof line[5]!=='boolean'||
         line.slice(0,5).some(v=>typeof v!=='string'||v.length>60||/[\r\n\t]/.test(v)))throw Error('视频行不合法');
      for(const v of line.slice(1,5))if(v!=='')L.asNum(v);
    }
    unlinkPath();
    for(const k of Object.keys(labels))$(k).value=data.params[k];
    cashIds.forEach((id,i)=>$(id).value=data.prices[i]);
    [$('peakAmp').value,$('maxAmp').value]=amps;
    currentTable();
    rows.forEach((r,i)=>r.fields.forEach((el,j)=>el[j===5?'checked':'value']=data.motion[i][j]));
    recalc();prices();roll();
  }
  function download(text,name,mime){
    const u=URL.createObjectURL(new Blob([text],{type:mime})),a=document.createElement('a');
    a.href=u;a.download=name;document.body.append(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(u),1500);
    $('io').textContent='已请求保存 '+name+'，请核对下载位置。';
  }
  function clean(val,numeric=false){
    const s=String(val);
    const escape=!numeric&&/^[\s\u0000-\u001f]*[=+\-@]/.test(s)?"'":'';
    return '"'+escape+s.replaceAll('"','""')+'"';
  }
  function init(){
    for(let j=0;j<6;j++){
      const tr=document.createElement('tr'),name=(j<3?'前推 ':'反推 ')+(j%3+1);
      const head=tr.insertCell();head.textContent=name;
      const fields=cols.map((label,i)=>{
        const cell=tr.insertCell(),el=document.createElement('input');
        el.setAttribute('aria-label',name+' '+label);cell.dataset.t=label;
        el.type=i===5?'checkbox':'text';
        if(i>0&&i<5)el.inputMode='text';
        el.maxLength=60;
        el.addEventListener('input',roll);cell.append(el);return el;
      });
      const note=tr.insertCell();rows.push({name,fields,note});
      $('motion').append(tr);
    }
    unlinkPath();
    $('pathClear').onclick=()=>{unlinkPath();recalc()};
    $('matched').onchange=()=>{if(!$('matched').checked){unlinkPath();recalc()}};
    $('pathOpen').onclick=()=>{
      if(!$('matched').checked){$('pathLabel').textContent='请先确认侧拍条件一致。';return}
      $('pathFile').click();
    };
    $('pathFile').onchange=async e=>{
      const file=e.target.files[0];if(!file)return;
      e.target.value='';
      const token=++pathToken;
      try{
        pathStudy=null;recalc();
        if(!$('matched').checked)throw Error('请先核对侧拍条件');
        if(file.size>500000)throw Error('文件过大');
        const body=await file.text();if(token!==pathToken)return;
        const proof=L.fromPath(pathReader,JSON.parse(body));
        L.incline(m,L.sweep(scene,m,read()).fixture[2].p,read(),proof.grade);
        pathStudy=proof;
        $('pathLabel').textContent='三轮取点重算，试件 '+proof.tag+'，坡角含误差 '+dec(proof.grade,2)+'°。原视频和载荷请另核。';
        recalc();
      }catch(err){if(token===pathToken){unlinkPath('未载入。'+err.message);recalc()}}
    };
    for(const k of Object.keys(labels))$(k).addEventListener('input',()=>{
      if(pathStudy||$('matched').checked)unlinkPath();
      recalc();
    });
    for(const id of ['peakAmp','maxAmp'])$(id).addEventListener('input',currentTable);
    currentTable();
    for(const id of cashIds)$(id).addEventListener('input',prices);
    document.querySelectorAll('[data-demo]').forEach(btn=>btn.addEventListener('click',()=>{
      unlinkPath();
      const demo={...L.q0,...({light:{},heavy:{left:110,right:110},hard:{acc:.20}})[btn.dataset.demo]};
      for(const k of Object.keys(labels))$(k).value=demo[k];
      recalc();
    }));
    $('export').onclick=()=>{
      try{
        const v=pack();
        L.quotes(...v.prices);
        L.tripWindow(INPUTS.current,...v.amps);
        for(const a of v.motion)for(const x of a.slice(1,5))if(x!=='')L.asNum(x);
        download(JSON.stringify(v,null,2),'硅基彼岸-配重和轮壳记录.json','application/json');
      }catch(e){$('io').textContent=e.message}
    };
    $('importButton').onclick=()=>$('importFile').click();
    $('importFile').onchange=async e=>{
      try{
        const file=e.target.files[0];if(!file)return;
        if(file.size>65536)throw Error('记录文件过大');
        load(JSON.parse(await file.text()));
        $('io').textContent='已读取，实物状态请按原片段复核。';
      }catch(err){$('io').textContent='未导入。'+err.message}
      finally{e.target.value=''}
    };
    $('csv').onclick=()=>{
      const table=[['方向',...cols,'核对意见'],...rows.map(r=>[r.name,...r.fields.map(i=>
        i.type==='checkbox'?(i.checked?'已看见':'未核对'):i.value),r.note.textContent])];
      const csv=table.map(row=>row.map((v,i)=>clean(v,i>=2&&i<=5&&/^-?\d+(\.\d+)?$/.test(v))).join(',')).join('\r\n');
      download('\ufeff'+csv+'\r\n','硅基彼岸-轮壳断电记录.csv','text/csv;charset=utf-8');
    };
    $('paper').onclick=()=>window.print();
    recalc();prices();roll();
  }
  init();
})();
