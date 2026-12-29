(()=>{
  'use strict';
  const $=id=>document.getElementById(id), ids=[0,1,2], labels=['最后锁定','首次失锁','最后灯亮','首次灭灯'];
  const fields=['setup','basis','err'],keys=['mode',...Gap.keys,'ref'];
  const trials=$('trials');
  for(const i of ids){
    const opt=Object.entries(Gap.modes).map(([key,v])=>'<option value="'+key+'">'+v+'</option>').join('');
    const measures=Gap.keys.map((k,j)=>'<label>'+labels[j]+'<input inputmode="decimal" maxlength="12" id="'+k+i+'"></label>').join('');
    trials.insertAdjacentHTML('beforeend','<div class="trial"><h3>第 '+(i+1)+' 轮</h3>'+
      '<label>实灯与接收端<select id="mode'+i+'"><option value="">选择记录</option>'+opt+'</select></label>'+
      '<div class="pair">'+measures+'</div><label>原始记录编号<input id="ref'+i+'" maxlength="160" placeholder="文件或录像时间段"></label>'+
      '<div id="report'+i+'" class="report"></div><div class="bar" hidden id="bar'+i+'"><i></i></div></div>');
  }
  const collect=(names,suffix='')=>Object.fromEntries(names.map(k=>[k,$(k+suffix).value]));
  const read=()=>({schema:'pcb2-gap-v1',...collect(fields),verified:$('verified').checked,rows:ids.map(i=>collect(keys,i))});
  let dirty=false;
  const roundUp=x=>(Math.ceil((x-1e-9)*10)/10).toFixed(1);
  function update(){
    const input=read();
    $('summary').className='summary caution';$('explain').textContent='';
    for(const i of ids){
      const {mode}=input.rows[i];
      for(const k of Gap.keys){
        const skip=mode==='together'?k==='loss':mode==='unknown'||mode==='failed';
        const field=$(k+i);field.disabled=skip&&!field.value;
        field.setCustomValidity(skip&&field.value?'清空不需要的读数':'');
      }
      $('report'+i).textContent='';$('bar'+i).hidden=true;
    }
    let result;
    try{result=Gap.analyze(input)}
    catch(e){$('result').textContent='待记录　'+e.message;return}
    result.rows.forEach((row,i)=>{
      if(row.hi===undefined){$('report'+i).textContent=row.mode==='failed'?'本轮未灭灯':'需要复测';return}
      const lo=Math.floor((row.lo+1e-9)*10)/10;
      $('report'+i).textContent=lo.toFixed(1)+' – '+roundUp(row.hi)+' mm';
      if(result.max!==null){
        const bar=$('bar'+i);bar.hidden=false;
        bar.firstChild.style.left=(100*row.lo/result.max)+'%';
        bar.firstChild.style.width=(100*(row.hi-row.lo)/result.max)+'%';
      }
    });
    if(result.status==='failed'||result.status==='unknown'){
      $('result').textContent=result.status==='failed'?'至少一轮未灭灯，检查触发条件。':'有记录不完整或反复，请复测。';
      $('explain').textContent='不能给出三轮距离范围。先核对真实灯况、摆位和接收记录。';return;
    }
    if(!result.definite)$('summary').className='summary';
    $('result').textContent='本组三轮中最大的差距上界为 '+roundUp(result.max)+' mm。';
    $('explain').textContent=(result.definite?result.definite+' 轮可以确定先失锁后灭灯。':'现有精度下无法确定是否存在正差距。')+
      ' 条形图从 0 到本组最大上界。只说明这三次手推，不可作为继续行驶指令。';
  }
  document.addEventListener('input',e=>{if(e.target.id!=='file'){dirty=true;$('fileInfo').textContent='有未保存的改动。';update()}});
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=''}});
  $('print').onclick=()=>window.print();
  $('save').onclick=()=>{
    const a=document.createElement('a'),name='PCB2-压灯记录-'+new Date().toISOString().replace(/[-:.]/g,'').slice(0,15)+'.json';
    a.download=name;a.href=URL.createObjectURL(new Blob([JSON.stringify(read(),null,2)],{type:'application/json'}));
    a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
    dirty=false;$('fileInfo').textContent='已请求保存 '+name+'，请确认下载完成。';
  };
  $('open').onclick=()=>$('file').click();
  $('file').onchange=async()=>{
    const f=$('file').files[0];if(!f)return;
    try{
      if(f.size>65536)throw Error('文件过大');
      const d=JSON.parse(await f.text());
      const valid=(o,names)=>o&&names.every(k=>typeof o[k]==='string'&&o[k].length<=160&&!/[\x00-\x1f]/.test(o[k]));
      if(!valid(d,fields)||d.schema!=='pcb2-gap-v1'||typeof d.verified!=='boolean'||
          !Array.isArray(d.rows)||d.rows.length!==3||!d.rows.every(r=>valid(r,keys)&&(r.mode===''||Object.hasOwn(Gap.modes,r.mode))))
        throw Error('格式不对，请选本页保存的 JSON');
      if(dirty&&!confirm('当前进度还未保存，继续读取会覆盖本页内容。确定继续吗？'))return;
      for(const k of fields)$(k).value=d[k];$('verified').checked=d.verified;
      for(const i of ids)for(const k of keys)$(k+i).value=d.rows[i][k];
      dirty=false;update();$('fileInfo').textContent='已从 '+f.name+' 读取，结果已重算。';
    }catch(e){$('fileInfo').textContent='未读取。'+e.message}
    finally{$('file').value=''}
  };
  update();
})();
