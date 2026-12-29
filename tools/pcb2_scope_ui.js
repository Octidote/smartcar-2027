/* Column preview for the offline first article page. */
function scopePanel(options) {
  'use strict';
  const {api,settings,canRead,write,save}=options;
  const $=id=>document.getElementById(id),spec=ScopeCSV;
  let cache=null,selection=null,channel='',generation=0;
  function message(text){$('scopeStatus').textContent=text;}
  function invalidate(){
    selection=null;$('scopeGraphs').hidden=true;
    $('scopeWrite').disabled=$('scopeExport').disabled=true;
    message('');
  }
  function reset(){
    generation++;invalidate();cache=null;
    $('scopeName').textContent=$('scopeFile').value=$('scopePreview').textContent='';
    $('scopeOptions').hidden=true;
  }
  function change(){
    const c=settings();
    if(c.channel!==channel){
      channel=c.channel;reset();
      const row=$('scopeMaps');row.replaceChildren();
      for(const name of spec.names(channel)){
        const item=document.createElement('div'),col=document.createElement('input'),unit=document.createElement('select');
        const a=document.createElement('label'),b=document.createElement('label');
        const opt=channel==='PD0'&&name==='supply_v',title=spec.labels[name];
        Object.assign(col,{id:'scopeCol_'+name,type:'number',min:'1',max:'64',step:'1',placeholder:opt?'选填':'第几列'});
        a.textContent=title+'列号';a.append(col);
        unit.id='scopeUnit_'+name;b.textContent=title+'单位';
        unit.append(new Option('请选择',''));
        for(const k of Object.keys(spec.units(name)))unit.append(new Option(k,k));
        b.append(unit);item.append(a,b);row.append(item);
      }
    }
    if(c.mode!=='wave')reset();else invalidate();
  }
  function config(){
    const map={};
    for(const k of spec.names(channel)){
      const ip=$('scopeCol_'+k);
      map[k]={col:ip.value===''&&!ip.validity.badInput?0:ip.valueAsNumber,unit:$('scopeUnit_'+k).value};
      if(ip.value!==''&&map[k].col===0)throw Error('列号从 1 算起。可选列不测时留空。');
    }
    return {map,start:$('scopeStart').valueAsNumber,count:$('scopeCount').valueAsNumber,sep:$('scopeSep').value};
  }
  function plot(info){
    const {trace:t,subset,extrema}=info,span=Math.max(t.max-t.min,1e-9);
    const x=i=>(i*295/479+417).toFixed(2),y=v=>(148-(v-t.min)*115/span).toFixed(2);
    const left=subset.map(([s,v])=>(48+s*t.f*59).toFixed(2)+','+y(v)).join(' ');
    const right=extrema.flatMap((pair,i)=>pair?['M'+x(i)+' '+y(pair[0])+'V'+y(pair[1])]:[]).join(' ');
    $('scopePlot').innerHTML='<rect x="48" y="30" width="295" height="124" fill="#eff6f3"/>'+
      '<rect x="417" y="30" width="295" height="124" fill="#eff6f3"/>'+
      '<g font-family="sans-serif" fill="#154136" font-size="14">'+
      '<text x="48" y="20">前 5 周期</text><text x="417" y="20">160 周期</text>'+
      '<text x="48" y="175">最低 '+(t.min*1000).toFixed(2)+' mV</text><text x="417" y="175">最高 '+(t.max*1000).toFixed(2)+' mV</text></g>'+
      '<polyline points="'+left+'" stroke="#006a56" stroke-width="1.7" fill="none"/>'+
      '<path d="'+right+'" stroke="#006a56" stroke-width="1.1" stroke-linecap="round" fill="none"/>';
    $('scopeGraphs').hidden=false;
  }
  $('scopeFile').onchange=async()=>{
    const file=$('scopeFile').files[0];if(!file)return;
    reset();const run=generation;
    try{
      if(file.size>12*1024*1024)throw Error('请截取稳定短记录，最多 12 MiB。');
      const text=await file.text();if(run!==generation)return;
      const lines=spec.linesOf(text);
      cache={file,text};$('scopeName').textContent=file.name+'　'+lines.length+' 行';
      $('scopePreview').textContent=lines.slice(0,64).map((v,i)=>String(i+1).padStart(3,' ')+' │ '+v.slice(0,500)).join('\n');
      $('scopeOptions').hidden=false;
      message('预览最多显示前 64 行。逐列确认原始单位。'+(text.includes('\ufffd')?'文字可能乱码，请改用 UTF-8 或对照原文件核实。':''));
    }catch(e){if(run===generation)message(e.message);}
  };
  $('scopeOptions').addEventListener('input',invalidate);
  $('scopeTest').onclick=()=>{
    invalidate();
    try{
      if(!cache)throw Error('请先选择原始文件。');
      const c=settings(),err=canRead(c);
      if(err)throw Error(err);
      const info=spec.preview(cache.text,c.channel,config(),api,api.numeric(c.frequency));
      const {trace:t,mapping:m}=info;
      if(c.channel==='PD0'&&t.max>=api.numeric(c.supply)-.10)throw Error('反偏余量不足。请检查单位、环境光和供电。');
      const where='第 '+(Number($('trial').value)+1)+' 轮 '+api.peakName($('point').value);
      plot(info);
      selection={...info,where};
      message(where+' · '+t.channel+' · 第 '+m.start+'–'+(m.start+m.count-1)+' 行。最长采样间隔 '+
        (info.step*1e6).toFixed(4)+' μs，所选总长 '+((info.last-info.first)*1000).toFixed(3)+
        ' ms。前 160 周期提取峰值 '+t.peak.toFixed(4)+' mV，均值 '+t.bias.toFixed(5)+' V。尚未写入。');
      $('scopeWrite').disabled=$('scopeExport').disabled=false;
    }catch(e){message('不能导入。'+e.message);}
  };
  $('scopeExport').onclick=()=>{
    if(selection)save('\ufeff'+selection.csv,'csv','text/csv;charset=utf-8');
  };
  $('scopeDrop').onclick=reset;
  $('scopeWrite').onclick=async()=>{
    if(!selection||!cache)return;
    const copy=selection,src=cache;
    $('scopeWrite').disabled=true;
    try{
      const success=await write(src.file,copy.trace,copy.samples,copy.mapping,()=>copy===selection&&src===cache);
      if(success){reset();message('已写入 '+copy.where+'。下一份文件可沿用列号，仍需复核。');}
      else if(src===cache)message('没有替换原格。');
    }catch(e){message('未写入。'+e.message);}
    finally{$('scopeWrite').disabled=!selection;}
  };
  $('trial').addEventListener('change',invalidate);$('point').addEventListener('change',invalidate);
  change();
  return {change,reset,invalidate};
}
