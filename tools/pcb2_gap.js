/* Distances in millimetres along a straight unpowered pass.
 * Larger values occur earlier. Distances are interval bounds rather than a
 * time-to-travel instruction. These records cannot authorize a motor test. */
const Gap = (()=>{
  'use strict';
  const modes = {lost:'亮灯时失锁，随后灭灯', together:'最后一次锁定后灯灭，未看见亮灯失锁',
                 failed:'通过后灯未灭', unknown:'资料不齐或有反复'};
  const keys=['lock','loss','on','off'];
  function number(x,lo,hi,label) {
    if((typeof x!=='number' && (typeof x!=='string'||!/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/.test(x.trim())))||
       !(Number(x)>=lo && Number(x)<=hi))throw Error(label+'应在 '+lo+' 到 '+hi+' mm 之间。');
    return Number(x);
  }
  function text(s,label){
    if(typeof s!=='string'||!s.trim()||s.length>160||/[\x00-\x1f]/.test(s))throw Error('请填写'+label+'，限 160 字。');
    return s.trim();
  }
  function one(row,err) {
    if(!row||!Object.hasOwn(modes,row.mode))throw Error('先选实际发生的情况。');
    const ref=text(row.ref,'原始记录编号');
    const used={lost:keys,together:['lock','on','off'],failed:[],unknown:[]}[row.mode];
    if(keys.some(k=>!used.includes(k)&&row[k]!==''))throw Error('请先清空当前情况用不到的读数。');
    if(row.mode==='failed'||row.mode==='unknown')return {ref,mode:row.mode};
    const value=(key,label)=>number(row[key],-2000,2000,label);
    const lock=value('lock','最后锁定位置'),on=value('on','最后灯亮位置'),off=value('off','首次灭灯位置');
    if(on>lock)throw Error('最后灯亮的位置应等于或晚于最后锁定。');
    if(on<=off)throw Error('首次灭灯要比最后灯亮更靠前，坐标要更小。');
    if(row.mode==='together')return {ref,mode:row.mode,lo:0,hi:lock-off+2*err};
    const loss=value('loss','首次失锁位置');
    if(!(lock>loss && loss>=on))throw Error('按行进顺序应为最后锁定 > 首次失锁 ≥ 最后灯亮 > 首次灭灯。');
    return {ref,mode:row.mode,lo:Math.max(0,loss-on-2*err),hi:lock-off+2*err};
  }
  function analyze(data) {
    if(!data||data.schema!=='pcb2-gap-v1'||!Array.isArray(data.rows)||data.rows.length!==3)
      throw Error('需要本页保存的三轮原始记录。');
    const err=number(data.err,0.01,100,'每次位置读数的误差');
    text(data.setup,'实灯、板号、安装和路况');text(data.basis,'对时及位置误差依据');
    if(data.verified!==true)throw Error('先核对下方测试条件。');
    const rows=data.rows.map((r,i)=>{
      try{return one(r,err)}catch(e){throw Error('第 '+(i+1)+' 轮，'+e.message)}
    });
    const refs=rows.map(r=>r.ref.normalize('NFKC').toLowerCase());
    if(new Set(refs).size!==3)throw Error('三轮请分别记录原始文件编号，不能重复。');
    const failed=rows.some(r=>r.mode==='failed'),incomplete=rows.some(r=>r.mode==='unknown');
    const status=failed?'failed':incomplete?'unknown':rows.every(r=>r.mode==='together')?'unresolved':'bounded';
    return {status,rows,max:failed||incomplete?null:Math.max(...rows.map(r=>r.hi)),
            definite:rows.filter(r=>r.lo>0).length, power_approved:false};
  }
  return {modes,keys,one,analyze};
})();
if(typeof module==='object'&&module.exports)module.exports=Gap;
