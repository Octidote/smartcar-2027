/* Compare a supplier's pin list to the current project. Always leave power and
 * procurement decisions to a hardware review. */
const PinCheck=(()=>{
  'use strict';
  const extras=['主控型号与丝印均为 RT1186，能取得所用版本的原理图及排针表',
    '已核对供电、调试、复位和启动用脚，未与输入输出复用冲突',
    '已确认全部接口所在电压域、上拉下拉、电流能力及外部驱动限制',
    '已核对两路 PWM 同步、两组正交计数、IMU 总线和硬件关断路径',
    '模块板框、焊脚、固定座、线束弯折和拆装行程已复核'];
  function blank(m,mode='wireless'){
    return {schema:'wzu-core-1',id:m.id,mode,name:'',source:'',notes:'',
      checks:extras.map(()=>false),rows:m[mode].map(r=>[r[0],'','','','','',''])};
  }
  const choices=['','已查无冲突','冲突','未引出'];
  function sane(m,d){
    const text=(s,n=140)=>typeof s==='string'&&s.length<=n&&!/[\u0000-\u001f]/.test(s);
    return d&&d.schema==='wzu-core-1'&&d.id===m.id&&['wireless','uart'].includes(d.mode)&&
      text(d.name)&&text(d.source,500)&&typeof d.notes==='string'&&d.notes.length<=1800&&
      Array.isArray(d.checks)&&d.checks.length===extras.length&&d.checks.every(x=>typeof x==='boolean')&&
      Array.isArray(d.rows)&&d.rows.length===m[d.mode].length&&d.rows.every((r,i)=>Array.isArray(r)&&
        r.length===7&&r[0]===m[d.mode][i][0]&&r.every(x=>text(x))&&choices.includes(r[5]));
  }
  const canon=s=>s.normalize('NFKC').trim().toUpperCase().replace(/\s/g,'');
  const connector=s=>canon(s).replace(/^([A-Z]+\d+)[\-_.:/]+(?:PIN)?0*(\d+)$/,'$1-$2');
  function analyze(m,d){
    if(!sane(m,d))throw Error('记录版本或内容不符');
    const pads=new Map(),pins=new Map(),issues=[];
    const put=(map,k,i)=>{if(!k)return;const group=map.get(k)||[];group.push(i);map.set(k,group)};
    d.rows.forEach((r,i)=>{put(pins,connector(r[1]),i);put(pads,canon(r[2]),i)});
    const rows=d.rows.map(([label,pin,pad,mux,voltage,state,ref],i)=>{
      const errors=[],missing=[],review=[],base=m[d.mode][i];
      if(state==='未引出'||state==='冲突')errors.push(state);
      if(pins.get(connector(pin))?.length>1)errors.push('接点重复');
      if(pads.get(canon(pad))?.length>1)errors.push('芯片焊盘重复');
      if(voltage.trim()&&!/^3\.30*$/.test(canon(voltage)))errors.push('核查 3.3 V 电平');
      if(pad.trim()&&canon(pad)!==base[5])review.push('改焊盘要改固件');
      if(mux.trim()&&canon(mux)!==base[6].split(' ')[0])review.push('复用需复核');
      [pin,pad,mux,voltage,state,ref].forEach((v,j)=>{
        if(!v.trim())missing.push(['接点','焊盘','复用','电压','复位及冲突','依据'][j]);
      });
      const msg=errors.length?errors.join('、'):review.length?review.join('、'):
        missing.length?'缺'+missing.length+' 项':'表内相符';
      return {label,errors,missing,review,msg};
    });
    const hard=rows.filter(r=>r.errors.length).length,alternate=rows.filter(r=>r.review.length).length;
    const ready=rows.filter(r=>!r.errors.length&&!r.missing.length&&!r.review.length).length;
    if(hard)issues.push(hard+' 路有冲突或电平待查');
    if(alternate)issues.push(alternate+' 路与现用方案不同');
    if(!d.name.trim()||!d.source.trim())issues.push('需给出板型和图纸版本');
    if(!d.checks.every(Boolean))issues.push('还需查供电、启动或装配等条件');
    if(ready!==rows.length)issues.push('信号表尚未逐项对齐');
    return {rows,ready,hard,alternate,issues,purchase_approved:false,power_approved:false};
  }
  function csv(m,d){
    const report=analyze(m,d);
    const field=x=>{
      const val=String(x);
      // Raw evidence remains in JSON. Protect formula-leading values in spreadsheets.
      const s=/^[=+@\-\t\r\n]/.test(val.normalize('NFKC').trimStart())?"'"+val:val;
      return '"'+s.replaceAll('"','""')+'"';
    };
    return '\ufeff'+[[...m.headers,'初筛','板型','图纸版本或来源'],...d.rows.map((r,i)=>
      [...m[d.mode][i],...r.slice(1),report.rows[i].msg,d.name,d.source])].map(row=>row.map(field).join(',')).join('\r\n')+'\r\n';
  }
  return {extras,blank,sane,choices,analyze,csv};
})();
if(typeof module==='object'&&module.exports)module.exports=PinCheck;
