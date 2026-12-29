/* Offline stationary optical screening only. One immutable input per angle. */
const SWCRing=(()=>{
  'use strict';
  const messages={
    clipped:'有削顶',dark_detection:'暗场有检出',false_chain:'暗场连续误检',
    low_detection:'可用率不足 98%',long_gap:'连续空窗超 10',no_chain:'没有连续三窗',
    p95:'P95 超 6°',peak:'最大误差超 12°',sector:'原始读数超出 22.5°'
  };
  const labels=['dark',...Array.from({length:16},(_,i)=>'a'+String(i).padStart(2,'0')),'m10','m05','p05','p10'];
  const grid=[null,...Array.from({length:16},(_,i)=>22.5*(i>8?i-16:i)),-10,-5,5,10];
  const text=new TextEncoder();
  const check=(ok,msg)=>{if(!ok)throw Error(msg)};
  const shape=(d,fields)=>d&&typeof d==='object'&&!Array.isArray(d)&&Object.keys(d).length===fields.length&&
    fields.every(k=>Object.hasOwn(d,k));
  const plain=(s,n)=>typeof s==='string'&&s.length<=n&&!/[\x00-\x1f]/.test(s);
  const wrap=a=>a+180-360*Math.floor((a+180)/360)-180;
  const f=Math.fround,scale=f(18000/f(Math.PI));
  const by32=Uint32Array.from({length:256},(_,c)=>{
    for(let i=0;i<8;i++)c=c&1?(c>>>1)^0xedb88320:c>>>1;
    return c>>>0;
  });
  function crc(bytes){
    let c=-1;
    for(const b of bytes)c=(c>>>8)^by32[(c^b)&255];
    return (c^0xffffffff)>>>0;
  }
  async function sha(bytes){
    check(globalThis.crypto?.subtle,'请在新版 Edge 或 Chrome 中打开');
    const result=await globalThis.crypto.subtle.digest('SHA-256',bytes);
    return Array.from(new Uint8Array(result),b=>b.toString(16).padStart(2,'0')).join('');
  }
  function quant(values,fraction){
    const list=values.slice().sort((a,b)=>a-b);
    if(!list.length)return null;
    const i=(list.length-1)*fraction,k=Math.floor(i);
    return list[k]+(i-k)*(list[Math.min(k+1,list.length-1)]-list[k]);
  }
  const goodId=s=>plain(s,32)&&/^[A-Za-z0-9][A-Za-z0-9_-]{1,31}$/.test(s);
  const digest=s=>typeof s==='string'&&/^[0-9a-f]{64}$/.test(s);
  function metadata(doc,board){
    check(doc?.target==='MCXA153VLH SWF1 measured clock direct 3V3 J201 SWD only'&&
      digest(doc?.image_sha256)&&digest(doc?.elf_sha256)&&doc?.swd?.bytes===5096,'请选择同一块板生成的 SWF1 镜像 JSON');
    const q=doc.calibration;
    check(goodId(board)&&q?.board===board,'校正板号必须与当前试件逐字相同');
    const m=q.limits;
    check(q.trim===false&&q.radio===false&&q.power_approved===false&&q.nominal_timer_hz===12000000&&
      Number.isInteger(q.profile_crc)&&q.profile_crc>=0&&q.profile_crc<=4294967295&&
      Number.isInteger(q.estimate_ppm)&&Math.abs(q.estimate_ppm)<=30500&&
      Number.isFinite(q.max_deviation_ppm)&&q.max_deviation_ppm>=0&&q.max_deviation_ppm<=100&&
      digest(q.weights_sha256)&&digest(q.rotation_sha256)&&Number.isSafeInteger(q.q5_abs_bound)&&q.q5_abs_bound>0&&
      [m?.sample_msps,m?.edge_ns,m?.reference_ppm].every(Number.isFinite)&&m.sample_msps>=20&&m.sample_msps<=4000&&
      m.edge_ns>=1000/m.sample_msps&&m.edge_ns<=60&&m.reference_ppm>0&&m.reference_ppm<=1000,
      'SWF1 记录参数不完整');
    check(Array.isArray(q.records)&&q.records.length===3&&['swd_sha256','csv_sha256','interval_sha256'].every(k=>{
      const values=q.records.map(r=>r?.[k]);return values.every(digest)&&new Set(values).size===3;
    }),'需三组不同的 CLK1 记录');
    return q;
  }
  function parse(bytes,baseline,profile=null){
    check(bytes instanceof Uint8Array&&bytes.length===5096,'应为 5,096 字节的 SWD 记录');
    const dv=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength);
    const u=i=>dv.getUint32(i,true),h=Array.from({length:24},(_,i)=>u(4*i));
    const [tag,version,error,index,start,first,last,end,made,done,windows,hits,clip,noise,
      highest,copy,wait,process,delay,weights,adc,trigger,dma,sum]=h;
    const id=profile===null?'SWC1':'SWF1';
    if(tag===(profile===null?0x45435753:0x45465753))throw Error(id+' 采集已停止，错误 '+error+'，批次 '+index);
    check(tag===(profile===null?0x31435753:0x31465753)&&version===1&&!error&&index===4294967295,'需要正常结束的 '+id+' 记录');
    const data=Uint8Array.from(bytes);data.fill(0,0,4);data.fill(0,92,96);
    check(crc(data)===sum,'校验码不符，重读原件');
    check(weights===(profile===null?baseline:profile),'权重或校正版本不一致');
    check(made===2000&&done===2000&&windows===250&&!(adc&2)&&!(trigger&15)&&dma===0,'采集不全或外设异常');
    const elapsed=(a,b)=>(a-b)>>>0;
    check(elapsed(first,start)>=12&&elapsed(first,start)<78&&elapsed(last,first)===12000000-78,'起止时刻不符');
    check(highest>0&&highest<=3&&copy>0&&copy<5840&&wait>0&&wait<18000&&process>0&&
      process<18000&&delay>28&&delay<18000,'队列或计算时间越界');
    let count=0,c=0,n=0,peakDelay=0,maxDepth=0;
    const rows=[];
    for(let k=0;k<250;k++){
      const ptr=96+20*k,t=u(ptr),d=dv.getUint16(ptr+4,true),flags=bytes[ptr+6],depth=bytes[ptr+7];
      const a=dv.getFloat32(ptr+8,true),amplitude=dv.getFloat32(ptr+12,true),q=dv.getFloat32(ptr+16,true);
      const seen=flags===4;
      check(elapsed(t,first)===(k+1)*48000-78&&d>28&&d<=delay&&depth>0&&depth<=highest&&flags<=4,
        '第 '+(k+1)+' 窗的时间或状态不符');
      check(Math.abs(a)<=Math.PI+1e-6&&amplitude>=0&&amplitude<=4095&&q>=0&&q<=1&&
        (seen?amplitude>0&&q>0:a===0&&amplitude===0&&q===0),'第 '+(k+1)+' 窗的判决字段异常');
      const val=f(a*scale);
      check(Math.abs(val)<=18000.5,'方位超过协议范围');
      const raw=a*180/Math.PI;
      const cdeg=Math.min(18000,Math.round(Math.abs(val)))*Math.sign(val);
      const quality=seen?Math.max(1,Math.round(f(100*q))):0;
      rows.push({cdeg,quality,delay:d,raw,seen});
      count+=+seen;c+=flags&1;n+=(flags>>1)&1;
      peakDelay=Math.max(peakDelay,d);maxDepth=Math.max(maxDepth,depth);
    }
    check(clip===c&&noise===n&&hits===count&&peakDelay===delay&&highest===maxDepth,'汇总计数与各窗不符');
    check(elapsed(end,last)>=rows.at(-1).delay&&elapsed(end,last)<24000,'停机时间不符');
    return {rows,hits,clipped:clip,interference:noise,delay_ticks:delay};
  }

  function score(parsed,angle,margin,mount){
    const {rows,hits,clipped,interference,delay_ticks}=parsed,dark=angle===null;
    check(Number.isFinite(mount)&&Math.abs(mount)<=180,'请填实测安装角，正负 180° 内');
    check(dark?margin===null:grid.includes(angle)&&Number.isFinite(margin)&&margin>0&&margin<11.25,
      '亮场参考角误差应大于 0° 且小于 11.25°');
    let usable=0,run=0,gap=0,maximum=0,longest_chain=0,candidate_windows=0;
    let last=null,first_chain_end=null,segment=null,worst_window=null,worst=null,sector=false;
    const errors=[],absolute=[],issues=[];
    rows.forEach(({cdeg,quality,raw,seen},i)=>{
      const k=i+1;
      if(!dark&&seen&&Math.abs(wrap(raw+mount-angle))>22.50001)sector=true;
      if(quality<55){
        gap++;last=null;run=0;
        if(gap>maximum){maximum=gap;segment=[k-gap+1,k]}
        return;
      }
      usable++;gap=0;
      run=last!==null&&Math.abs(wrap((cdeg-last)/100))<=45?run+1:1;
      last=cdeg;longest_chain=Math.max(longest_chain,run);
      if(run>=3){candidate_windows++;first_chain_end??=k}
      if(!dark){
        const value=wrap(cdeg/100+mount-angle),q=Math.min(180,Math.abs(value)+margin);
        errors.push(value);absolute.push(q);
        if(worst===null||q>worst+1e-10){worst=q;worst_window=k}
      }
    });
    const p95=quant(absolute,.95);
    if(clipped)issues.push('clipped');
    if(dark){
      if(hits)issues.push('dark_detection');
      if(longest_chain>=3)issues.push('false_chain');
    }else{
      if(usable<245)issues.push('low_detection');
      if(maximum>10)issues.push('long_gap');
      if(!first_chain_end)issues.push('no_chain');
      if(p95!==null&&p95>6+1e-9)issues.push('p95');
      if(worst!==null&&worst>12+1e-9)issues.push('peak');
      if(sector)issues.push('sector');
    }
    return {windows:250,hits,usable,longest_gap:dark?null:maximum,gap_windows:dark?null:segment,
      longest_chain,first_chain_end,candidate_windows,clipped,interference,delay_ticks,
      median_error:quant(errors,.5),p95,worst,worst_window,issues};
  }
  const blank=()=>({schema:'wzu-ring-progress-1',board:'',condition:'',mount:'',margin:'',notes:'',
    front:true,kind:'SWC1',confirmed:false,calibration:null,
    rows:labels.map(()=>({name:'',margin:'',hex:'',sha:''}))});
  const decimal=(s,places=6)=>plain(s,24)&&/^[+-]?(?:\d+\.?\d*|\.\d+)$/.test(s.trim())&&
    (s.trim().split('.')[1]?.length||0)<=places?Number(s):NaN;
  function validate(d){
    check(shape(d,Object.keys(blank()))&&d.schema===blank().schema&&plain(d.board,32)&&
      plain(d.condition,100)&&plain(d.notes,200)&&plain(d.mount,24)&&plain(d.margin,24)&&
      ['SWC1','SWF1'].includes(d.kind)&&typeof d.confirmed==='boolean'&&typeof d.front==='boolean'&&
      (d.calibration===null||d.kind==='SWF1'&&typeof d.calibration==='object')&&
      Array.isArray(d.rows)&&d.rows.length===labels.length,'记录格式不符');
    if(d.calibration!==null){
      check(JSON.stringify(d.calibration).length<=40000,'镜像描述过大');
      metadata(d.calibration,d.board);
    }
    const used=new Set();
    for(const [i,row] of d.rows.entries()){
      check(shape(row,['name','margin','hex','sha'])&&plain(row.name,260)&&plain(row.margin,24)&&
        (row.hex===''&&row.name===''&&row.sha===''||
         row.name.trim()&&typeof row.hex==='string'&&row.hex.length===10192&&
          /^[a-f0-9]+$/.test(row.hex)&&digest(row.sha)),'文件信息不完整');
      if(row.hex){
        check(!used.has(row.sha),'同一份原始数据不能用于多个角度');used.add(row.sha);
        check(goodId(d.board),'原始数据缺板号');
        const slot=labels.findIndex(n=>n+'.bin'===row.name.toLowerCase());
        check(slot===-1||slot===i,'文件名与记录所属档位不符');
      }
      check(i!==0||!row.margin,'暗场不用误差');
      check(d.front||i<=16||!row.hex,'已加载四个补测角之一，请保留补测');
    }
  }
  const hex=bytes=>Array.from(bytes,b=>b.toString(16).padStart(2,'0')).join('');
  const unhex=value=>Uint8Array.from(value.match(/../g),s=>parseInt(s,16));
  function profile(d){
    if(d.kind==='SWC1')return null;
    return metadata(d.calibration,d.board).profile_crc;
  }
  async function insert(d,i,name,bytes,base){
    check(Number.isInteger(i)&&i>=0&&i<(d.front?21:17),'档位不在当前计划中');
    check(plain(name,260)&&name.trim(),'原始文件名无效');
    parse(bytes,base,profile(d));
    const slot=labels.findIndex(n=>n+'.bin'===name.toLowerCase());
    check(slot===-1||slot===i,'文件名表示另一档，请先核实');
    const sum=await sha(bytes),dup=d.rows.findIndex((x,j)=>j!==i&&x.sha===sum);
    check(dup===-1,'内容与 '+labels[dup]+'.bin 重复，请重新采集');
    d.rows[i]={name,sha:sum,hex:hex(bytes),margin:d.rows[i].margin};
  }
  async function restore(d,base){
    validate(d);
    const out={...d,rows:blank().rows};
    for(const [i,r] of d.rows.entries()){
      out.rows[i].margin=r.margin;
      if(!r.hex)continue;
      await insert(out,i,r.name,unhex(r.hex),base);
      check(out.rows[i].sha===r.sha,'原始字节摘要与记录不符');
    }
    return out;
  }
  const csvCell=s=>'"'+String(s).replaceAll('"','""')+'"';
  function evaluate(d,base){
    validate(d);
    const mount=decimal(d.mount),config=profile(d);
    check(goodId(d.board),'板号填 2 到 32 个英文字母、数字、下划线或短横线，首位为字母或数字');
    check(d.condition.trim()&&!/^[=+\-@＝＋－＠]/u.test(d.condition.trim()),'填写本组固定条件，首字不要用公式符号');
    check(Number.isFinite(mount)&&Math.abs(mount)<=180,'请填实测安装角');
    const used=new Set();
    const rows=d.rows.slice(0,d.front?21:17).map((r,i)=>{
      const angle=grid[i],margin=i?decimal((r.margin.trim()||d.margin).trim()):null;
      const header={bearing_deg:angle,capture:labels[i]+'.bin',reference_margin_deg:margin};
      if(!r.hex)return {...header,problem:'待采集'};
      try{
        check(!used.has(r.sha),'内容重复');used.add(r.sha);
        return {...header,sha256:r.sha,...score(parse(unhex(r.hex),base,config),angle,margin,mount)};
      }catch(e){return {...header,problem:e.message}}
    });
    const valid=rows.filter(q=>!q.problem).length,flagged=rows.filter(q=>q.issues?.length).length;
    const status=valid<rows.length||!d.confirmed||!d.notes.trim()?'incomplete':flagged?'review':'within_targets';
    return {schema:'wzu-swc-ring-1',condition:d.condition.trim(),board:d.board,kind:d.kind,profile_crc:config,
      mount_deg:mount,include_front:d.front,policy:{min_fraction:.98,max_gap:10,p95:6,worst:12,quality:55,lock:3,change_cdeg:4500},
      rows,valid,flagged,status,radio_verified:false,clock_verified:false,power_approved:false};
  }
  function manifest(d){
    const csv=['condition,bearing_deg,capture,reference_margin_deg'];
    const condition=d.condition.trim();
    check(condition&&!/^[=+\-@＝＋－＠]/u.test(condition),'先填工况名，开头不能写公式符号');
    d.rows.slice(0,d.front?21:17).forEach((r,i)=>{
      const margin=i?decimal(r.margin.trim()||d.margin):null;
      check(!i||margin>0&&margin<11.25,'先填角度误差');
      csv.push([csvCell(condition),grid[i],labels[i]+'.bin',margin===null?'':String(margin)].join(','));
    });
    return '\ufeff'+csv.join('\r\n')+'\r\n';
  }

  async function pack(d,base){
    d=await restore(d,base);
    const report=evaluate(d,base);
    check(report.status!=='incomplete','补齐记录和条件才能导出整组，缺项时先存进度');
    // Store plain, bounded files under generated ASCII names. Never process user paths.
    const files=new Map([
      ['inputs.csv',text.encode(manifest(d))],
      ['progress.json',text.encode(JSON.stringify(d)+'\n')],
      ['browser.json',text.encode(JSON.stringify(report,null,2)+'\n')],
    ]);
    if(d.calibration)files.set('calibration-copy.json',text.encode(JSON.stringify(d.calibration,null,2)+'\n'));
    d.rows.forEach((r,i)=>{if(r.hex)files.set(labels[i]+'.bin',unhex(r.hex))});
    const body=[],central=[];
    let cursor=0,total=0;
    for(const [name,content] of files){
      const title=text.encode(name),sum=crc(content);
      for(const main of [true,false]){
        const prefix=main?30:46,pad=main?0:2;
        const header=new Uint8Array(prefix+title.length);
        const dv=new DataView(header.buffer);
        dv.setUint32(0,main?0x04034b50:0x02014b50,true);
        if(!main){dv.setUint16(4,20,true);dv.setUint32(42,cursor,true)}
        dv.setUint16(4+pad,20,true);dv.setUint16(12+pad,33,true);
        dv.setUint32(14+pad,sum,true);
        for(const pos of [18,22])dv.setUint32(pos+pad,content.length,true);
        dv.setUint16(26+pad,title.length,true);
        header.set(title,prefix);
        if(main)body.push(header,content);
        else{central.push(header);total+=header.length}
      }
      cursor+=30+title.length+content.length;
    }
    const bytes=new Uint8Array(22),dv=new DataView(bytes.buffer);
    dv.setUint32(0,0x06054b50,true);dv.setUint16(8,files.size,true);dv.setUint16(10,files.size,true);
    dv.setUint32(12,total,true);dv.setUint32(16,cursor,true);
    return new Blob([...body,...central,bytes],{type:'application/zip'});
  }
  return {grid,labels,messages,blank,validate,decimal,sha,parse,score,metadata,manifest,evaluate,pack,insert,restore};
})();
if(typeof module==='object')module.exports=SWCRing;
