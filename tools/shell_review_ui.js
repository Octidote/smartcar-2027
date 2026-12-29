(()=>{
  'use strict';
  const $=id=>document.getElementById(id);
  const scalars=Object.keys(Shell.blank()).filter(k=>!['schema','seam','fit','checks','trial'].includes(k));
  const grid=id=>$(id).tBodies[0];
  let dirty=false;
  function numeric(row,value,label){
    const td=row.insertCell(),el=document.createElement('input');
    el.inputMode='decimal';el.maxLength=18;el.value=value;el.setAttribute('aria-label',label);td.append(el);
  }
  function seamRow(values){
    const row=grid('seam').insertRow();
    values.forEach((v,i)=>numeric(row,v,'接缝第 '+row.rowIndex+' 行 '+['方位','外高','内低','内高'][i]));
    const cell=row.insertCell();
    if(row.rowIndex>12){
      const del=document.createElement('button');del.textContent='移除';
      del.onclick=()=>{if([...row.querySelectorAll('input')].some(x=>x.value)&&!confirm('移除这行加测点吗？'))return;row.remove();touch()};cell.append(del);
    }
  }
  function render(d){
    for(const k of scalars)$(k).value=d[k];
    ['seam','fit','test'].forEach(k=>grid(k).replaceChildren());$('checks').replaceChildren();
    d.seam.forEach(seamRow);
    d.fit.forEach(([key,...ns],i)=>{
      const row=grid('fit').insertRow(),name=Shell.dims[i][1];row.insertCell().textContent=name;
      ns.forEach((v,j)=>numeric(row,v,name+['最小','最大','余量'][j]));
    });
    d.trial.forEach((r,i)=>{
      const row=grid('test').insertRow(),name=Shell.contacts[i];row.insertCell().textContent=name;
      for(const j of [0,1]){
        const choice=document.createElement('select');
        for(const [val,text] of Object.entries({'':'未测',ok:'顺畅',jam:'卡滞',rub:'擦碰',lift:'离壳'}))
          choice.add(new Option(text,val));
        choice.value=r[j];choice.setAttribute('aria-label',name+(j?'反向':'正向'));row.insertCell().append(choice);
      }
      const ref=document.createElement('input');ref.maxLength=160;ref.value=r[2];ref.setAttribute('aria-label',name+'证据');row.insertCell().append(ref);
    });
    d.checks.forEach((v,i)=>{
      const el=document.createElement('input'),l=document.createElement('label');el.type='checkbox';el.checked=v;
      l.append(el,' '+Shell.checks[i]);$('checks').append(l);
    });
    update();
  }
  function read(){
    const d=Shell.blank();
    for(const k of scalars)d[k]=$(k).value;
    const values=id=>[...grid(id).rows].map(r=>[...r.querySelectorAll('input,select')].map(x=>x.value));
    d.seam=values('seam');d.fit=values('fit').map((v,i)=>[Shell.dims[i][0],...v]);d.trial=values('test');
    d.checks=[...$('checks').querySelectorAll('input')].map(x=>x.checked);
    return d;
  }
  const colors=['#007658','#ad571a','#325ea6'];
  function plot(rows){
    let text='';
    const max=rows?Math.max(.05,...rows.flatMap(r=>r.slice(1).map(Math.abs))):1;
    for(const [y,label] of [[22,rows?max.toFixed(2):'外'],[98,'0'],[174,rows?(-max).toFixed(2):'内']]){
      text+='<path d="M60 '+y+'H373" stroke="'+(y===98?'#8fb0a5':'#d9e6e1')+'"/><text x="49" y="'+(y+5)+'" fill="#4e6c68" text-anchor="end" font-size="13">'+label+'</text>';
    }
    for(const a of [0,90,180,270,360]){
      const x=60+313*a/360;
      text+='<path d="M'+x+' 22V174" stroke="#d9e6e1"/><text x="'+x+'" y="196" text-anchor="middle" fill="#4e6c68" font-size="12">'+a+'°</text>';
    }
    if(rows){
      for(let i=0;i<3;++i){
        const points=rows.map(r=>[60+313*r[0]/360,98-76*r[i+1]/max]);
        text+='<polyline stroke="'+colors[i]+'" points="'+points.map(p=>p.join(',')).join(' ')+'" fill="none" stroke-width="1.7"/>';
        points.forEach(([x,y],j)=>text+='<circle cx="'+x+'" cy="'+y+'" r="3.5" fill="'+colors[i]+'"><title>'+rows[j][0]+'°　'+rows[j][i+1]+' mm</title></circle>');
      }
    }else text+='<rect x="110" y="79" width="195" height="37" fill="#f2f6f3" rx="6"/><text x="207" y="103" text-anchor="middle" fill="#42625d" font-size="15">等接缝数据填完再绘图</text>';
    $('plot').innerHTML=text;
  }
  function update(){
    const allow=$('diameter').value==='240'&&$('wall').value==='2';
    const option=$('shims').querySelector('option[value="small"]');
    option.disabled=!allow;
    if(!allow&&$('shims').value==='small')$('shims').value='0';
    const d=read(),base=MODEL.options[[d.diameter,d.wall,d.shims].join('-')];
    $('baseline').textContent=(d.shims==='small'?'方片座 · 刚性值':'旧长座 · 仅空架对照')+'　内磁座 '+base.inner.toFixed(2)+'　·　头部硬件 '+base.outer.toFixed(2)+'　·　轮径 '+MODEL.wheel_mm;
    $('results').hidden=true;$('status').className='banner warn';
    const failed=d.trial.flatMap((r,i)=>r.slice(0,2).some(v=>v&&v!=='ok')?[Shell.contacts[i]]:[]);
    let seam=null;
    try{seam=Shell.seamRows(d)}catch{/* Keep axes but erase any stale curve. */}
    plot(seam);
    let r;
    try{r=Shell.review(d,MODEL)}
    catch(e){$('status').textContent=(failed.length?'先停下检查 '+failed.join('、')+'。':'')+e.message;return}
    const fmt=x=>x.toFixed(4).replace(/0+$/,'').replace(/\.$/,'');
    const labels=['内磁座最小余量','头部最小余量','驱动轮压入下界','驱动轮压入上界'];
    $('metrics').innerHTML=[r.inner,r.exterior,r.min,r.max].map((n,i)=>'<div>'+labels[i]+'<b class="'+
      (i<3&&n<=.05000001?'warning':'')+'">'+fmt(n)+'</b></div>').join('');
    $('critical').textContent='先复量　外高 '+r.worst[0]+'°，内低 '+r.worst[1]+'°，内高 '+r.worst[2]+'°。';
    $('rear').innerHTML=r.rear.map(s=>'<tr><td>'+s.shim+'</td><td>'+fmt(s.gap)+'</td><td>'+
      fmt(s.low)+' – '+fmt(s.high)+'</td><td class="'+(s.trial?'':'warning')+'">'+(s.trial?'可试':'复核')+'</td></tr>').join('');
    const messages=r.limits.concat(r.warnings);
    if(!messages.length)$('status').className='banner';
    const title=r.limits.length?'暂停试装，先排除干涉或超限':r.warnings.length?'还有项目待复核':'已录入本轮断电检查，仍需人工核实实物';
    $('status').innerHTML='<b>'+title+'</b><br>双向过缝并有记录 '+r.evidence+' / 6'+
      (messages.length?'<ul>'+messages.map(s=>'<li>'+s+'</li>').join('')+'</ul>':'');
    $('results').hidden=false;
  }
  function touch(){dirty=true;$('message').textContent='有未保存的改动。';update()}
  $('add').onclick=()=>{if(grid('seam').rows.length<120){seamRow(['','','','']);touch();grid('seam').lastElementChild.querySelector('input').focus()}};
  function download(content,name,type){
    const a=document.createElement('a');a.download=name;
    a.href=URL.createObjectURL(new Blob([content],{type}));a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
    $('message').textContent='已请求下载，请确认文件。';
  }
  $('saveBelow').onclick=$('save').onclick=()=>{
    download(JSON.stringify(read(),null,2),'球壳试装-'+new Date().toISOString().replace(/[-:.]/g,'').slice(0,15)+'.json','application/json');dirty=false;
  };
  for(const [id,head,fn] of [['seam',Shell.titles,Shell.seamRows],['fit',Shell.cols,Shell.fitRows]]){
    $(id+'CSV').onclick=()=>{
      try{const rows=fn(read());download('\ufeff'+[head,...rows].map(r=>r.join(',')).join('\r\n')+'\r\n','shell-'+id+'.csv','text/csv;charset=utf-8')}
      catch(e){$('message').textContent=e.message;$(id+'CSV').title=e.message;alert(e.message)}
    };
  }
  document.addEventListener('input',e=>{if(e.target.id!=='file')touch()});
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=''}});
  $('open').onclick=()=>$('file').click();
  $('file').onchange=async()=>{
    const f=$('file').files[0];if(!f)return;
    try{
      if(f.size>131072)throw Error('请选择本页下载的 JSON');
      const d=JSON.parse(await f.text());
      if(!Shell.validShape(d))throw Error('记录格式不匹配');
      if(dirty&&!confirm('当前进度还未保存，读取会替换页面数据。继续吗？'))return;
      render(d);dirty=false;$('message').textContent='已读取 '+f.name+'，结果已重新计算。';
    }catch(e){$('message').textContent='未读取。'+e.message}
    finally{$('file').value=''}
  };
  $('print').onclick=()=>window.print();
  render({...Shell.blank(),shims:'small'});
})();
