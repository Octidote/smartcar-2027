/* Field records. A bounded, stored ZIP with fixed ASCII paths, no extraction to the host.
 * The reader accepts exactly the archive layout produced here. Use the operating system
 * to inspect the CSV files. SHA-256 covers original bytes and the normalized signal window. */
const PCB2Records=(()=>{
  'use strict';
  const MiB=1024*1024, maxFile=12*MiB;
  const text=new TextEncoder(),decode=new TextDecoder('utf-8',{fatal:true});
  const encode=s=>text.encode(s);
  const rawName=(round,key)=>'raw/0'+(round+1)+'-'+key+'.csv';
  const sessionName='session.json', summaryName='readings.csv', readme='README.txt';
  const hex=s=>typeof s==='string'&&/^[a-f0-9]{64}$/.test(s);
  function supported(){return !!globalThis.crypto?.subtle;}
  async function hash(bytes){
    if(!supported())throw Error('此浏览器不能在本地核对原文件，请使用新版桌面 Edge 或 Chrome 打开本页。');
    const raw=await globalThis.crypto.subtle.digest('SHA-256',bytes);
    return Array.from(new Uint8Array(raw),x=>x.toString(16).padStart(2,'0')).join('');
  }
  async function identify(file,samples){
    if(!(file.size>0&&file.size<=maxFile)||!(samples instanceof Int32Array)||samples.length!==5120)
      throw Error('文件为空、超过 12 MiB 或波形窗口不完整。');
    const [sha256,windowId]=await Promise.all([file.arrayBuffer().then(hash),hash(samples)]);
    return {sha256,windowId};
  }

  const table=Uint32Array.from({length:256},(_,n)=>{
    for(let i=0;i<8;i++)n=n&1?(n>>>1)^0xedb88320:n>>>1;
    return n>>>0;
  });
  function checksum(bytes){
    let c=0xffffffff;
    for(let i=0;i<bytes.length;i++)c=(c>>>8)^table[(c^bytes[i])&255];
    return (c^0xffffffff)>>>0;
  }
  // Local records, central directory and end marker use one fixed DOS date and no extras.
  function header(entry,central){
    const name=encode(entry.name),size=central?46:30;
    const buffer=new Uint8Array(size+name.length),view=new DataView(buffer.buffer);
    const u16=(i,n)=>view.setUint16(i,n,true),u32=(i,n)=>view.setUint32(i,n,true);
    const base=central?2:0;
    u32(0,central?0x02014b50:0x04034b50);
    if(central){u16(4,20);u32(42,entry.offset);}
    u16(4+base,20);u16(12+base,33);
    u32(14+base,entry.crc);u32(18+base,entry.size);u32(22+base,entry.size);
    u16(26+base,name.length);
    buffer.set(name,size);
    return buffer;
  }
  function end(entries,centralSize,offset){
    const b=new Uint8Array(22),v=new DataView(b.buffer);
    v.setUint32(0,0x06054b50,true);v.setUint16(8,entries,true);v.setUint16(10,entries,true);
    v.setUint32(12,centralSize,true);v.setUint32(16,offset,true);
    return b;
  }
  const asBytes=async blob=>new Uint8Array(await blob.arrayBuffer());
  function centralDirectory(entries,offset){
    const parts=entries.map(entry=>header(entry,true));
    return new Blob([...parts,end(entries.length,parts.reduce((n,b)=>n+b.length,0),offset)]);
  }
  function list(data,api){
    if(!data||data.schema!=='pcb2-lab-1'||!Array.isArray(data.rows)||data.rows.length!==3||
       !data.config||data.config.mode!=='wave'||!['bare','sheet','sphere','side'].includes(data.config.kind))
      throw Error('仅适用于本助手的三轮波形记录。');
    if(data.config.kind==='side'){
      if(data.config.seam!==false)throw Error('三角度对照不能混入接缝记录。');
      api.sideLayout(data.config);
    }
    const out=[];
    for(const [i,row] of data.rows.entries()){
      if(!row||!row.details||typeof row.details!=='object'||Array.isArray(row.details))
        throw Error('第 '+(i+1)+' 轮缺少波形信息。');
      const keys=api.rowsFor(data.config.seam,data.config.kind);
      if(Object.keys(row.details).some(k=>!keys.includes(k)))throw Error('存在多余测点。');
      for(const k of keys){
        const detail=row.details[k],value=row[k];
        if((value===undefined||value==='')&&!detail)continue;
        const label='第 '+(i+1)+' 轮'+api.peakName(k,data.config.kind);
        if(!detail||!hex(detail.sha256)||!hex(detail.windowId)||!Number.isFinite(api.numeric(value))||
           typeof detail.file!=='string'||!detail.file||detail.file.length>512)
          throw Error(label+'缺原始标识或有效读数，请重新导入对应文件。');
        out.push({i,k,name:rawName(i,k),label,detail,value});
      }
    }
    if(!out.length)throw Error('先写入至少一份原始波形。');
    return out;
  }
  function convertOptions(mapping){
    if(!mapping||!Array.isArray(mapping.cols)||mapping.cols.length<2||mapping.cols.length>4)
      throw Error('缺少原始列号。');
    const map=Object.create(null);
    for(const item of mapping.cols){
      if(!item||typeof item.key!=='string'||Object.hasOwn(map,item.key))throw Error('列号重复。');
      map[item.key]={col:item.col,unit:item.unit};
    }
    return {map,start:mapping.start,count:mapping.count,sep:mapping.sep};
  }
  const matches=(a,b)=>Number.isFinite(a)&&Number.isFinite(b)&&Math.abs(a-b)<=1e-9*Math.max(1,Math.abs(b));
  function arrayMatches(a,b){
    return b===null?a===null:Array.isArray(a)&&a.length===b.length&&a.every((v,i)=>matches(v,b[i]));
  }
  async function replay(item,file,config,api,scope){
    const {detail, label, value}=item;
    try{
      const bytes=await asBytes(file);
      if(await hash(bytes)!==detail.sha256)throw Error('原文件内容已变化。');
      const raw=decode.decode(bytes),channel=config.channel,f=api.numeric(config.frequency);
      let samples,d;
      if(detail.mapping){
        const converted=scope.preview(raw,channel,convertOptions(detail.mapping),api,f);
        if(converted.mapping.count!==detail.mapping.count||
           converted.mapping.cols.length!==detail.mapping.cols.length)throw Error('原列映射已变化。');
        samples=converted.samples;d=converted.trace;
      }else d=api.trace(raw,channel,f,v=>{samples=v;});
      if(detail.windowId!==await hash(samples)||detail.channel!==channel||
          Math.abs(api.numeric(value)-d.peak)>1e-6||
          ['peak','rms','bias','min','max','fraction','coherence','f','seconds','samples']
            .some(key=>!matches(detail[key],d[key]))||
          ['blocks','supply','ref'].some(key=>!arrayMatches(detail[key],d[key])))
        throw Error('重新提取的波形和所存读数不符。');
      if(channel==='PD0'&&d.max>=api.numeric(config.supply)-.1)
        throw Error('反偏余量不足。');
      // Use the recalculated values, not the stored floating-point statistics.
      return {...d,file:detail.file,sha256:detail.sha256,windowId:detail.windowId,
        ...(detail.mapping?{mapping:detail.mapping}:{})};
    }catch(e){throw Error(label+'　'+e.message);}
  }
  async function pack(data,sources,summary,api,scope){
    const entries=[],parts=[],items=list(data,api);
    let position=0;
    async function add(name,blob){
      if(blob.size<1||blob.size>(name.startsWith('raw/')?maxFile:MiB))throw Error(name+' 文件尺寸异常。');
      const item={name,offset:position,crc:checksum(await asBytes(blob)),size:blob.size};
      const h=header(item,false);
      entries.push(item);parts.push(h,blob);position+=h.length+blob.size;
    }
    await add(sessionName,new Blob([JSON.stringify(data,null,2)+'\n']));
    await add(summaryName,new Blob([summary]));
    const notes=['\ufeff硅基彼岸 · PCB2 单路台架','实验时间、板号与布置请查 session.json 和备注。',
      '回到 PCB2首件助手.html，点“读取记录”，直接选择这份 ZIP 重新计算。',
      'readings.csv 是导出时的快照，复算以原始数据为准。raw 文件按轮次与场景改名，内容保留导入时的原字节。',
      '使用原始列导入时，扩展名统一为 csv，实际分隔符和单位见 session.json。不要重压缩。',''];
    for(const item of items){
      const file=sources.get(item.name);
      if(!file)throw Error(item.label+'缺原件。读取进度 JSON 后请逐格补回，或直接读取原始记录 ZIP。');
      await replay(item,file,data.config,api,scope);
      await add(item.name,file);
      notes.push(item.name+'    '+item.label+'    '+item.detail.file);
    }
    await add(readme,new Blob([notes.join('\r\n')]));
    return new Blob([...parts,centralDirectory(entries,position)],{type:'application/zip'});
  }
  async function restore(zip,revision,api,scope){
    if(!supported())throw Error('当前浏览器无法复算原始记录。');
    if(zip.size<100||zip.size>219*MiB)throw Error('请选择本助手导出的原始记录包。');
    const entries=[],sources=new Map();
    let offset=0;
    const equal=(a,b)=>a.length===b.length&&a.every((x,i)=>x===b[i]);
    async function next(name){
      const bytes=await asBytes(zip.slice(offset,offset+30+name.length));
      if(bytes.length!==30+name.length)throw Error('缺少 '+name);
      const v=new DataView(bytes.buffer);
      const size=v.getUint32(18,true),item={name,size,crc:v.getUint32(14,true),offset};
      if(!size||size>(name.startsWith('raw/')?maxFile:MiB)||!equal(bytes,header(item,false)))
        throw Error('文件名或格式不符。请选择原样保存的助手 ZIP。应为 '+name);
      offset+=bytes.length;
      const blob=zip.slice(offset,offset+size);offset+=size;
      if(blob.size!==size||item.crc!==checksum(await asBytes(blob)))throw Error(name+' 损坏或被改动。');
      entries.push(item);return blob;
    }
    const data=JSON.parse(decode.decode(await asBytes(await next(sessionName))));
    if(data.revision!==revision)throw Error('制板核对件不一致。');
    const items=list(data,api);
    await next(summaryName);
    for(const item of items){
      const file=await next(item.name);
      data.rows[item.i].details[item.k]=await replay(item,file,data.config,api,scope);
      sources.set(item.name,file);
    }
    await next(readme);
    const directory=centralDirectory(entries,offset);
    if(zip.size!==offset+directory.size||!equal(await asBytes(zip.slice(offset)),await asBytes(directory)))
      throw Error('压缩包目录不完整或夹带其他文件。');
    return {data,sources};
  }
  return {rawName,supported,identify,pack,restore,list};
})();
if(typeof module==='object'&&module.exports)module.exports=PCB2Records;
