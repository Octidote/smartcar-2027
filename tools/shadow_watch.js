/* Offline reader for the paired BFO1 fixed-axis observation and its short navigation trace. */
"use strict";
const WatchReader=(()=>{
 const NEED={
 SRF1:{shadow_watch:5184,shadow_frames:4016,shadow_report:2576,stream_dump:5096,sweep_tx:64},
 NRF1:{shadow_watch:44064,shadow_frames:40016,shadow_report:2576,bench_stats:44,queue_stats:28,nrf_stats:32}
 };
 const modes=["等待发车","等新光信号","原地对准","对灯接近","保持停止","本轮结束"];
 const code=name=>name.split("").reduce((n,c,i)=>n+c.charCodeAt(0)*2**(8*i),0);
 const require=(ok,msg)=>{if(!ok)throw Error(msg)};
 const elapsed=(a,b)=>(a-b)>>>0;
 const norm=x=>Math.min(Math.abs(x),36000-Math.abs(x));
 const close=(a,b,tol=.000002)=>Number.isFinite(a)&&Math.abs(a-b)<tol;
 const view=bytes=>new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength);
 const u32=(v,offset)=>v.getUint32(offset,true),u16=(v,offset)=>v.getUint16(offset,true);
 const f32=(v,offset)=>v.getFloat32(offset,true);
 const words=(b,n)=>Array.from({length:n},(_,i)=>u32(view(b),i*4));
 function fold(seed,bytes){for(const val of bytes)seed=Math.imul(seed^val,16777619)>>>0;return seed}
 function wire(stream,session,k,age,angle,q,seen){
  const b=new Uint8Array(16),v=view(b);
  b[0]=16+seen;b[1]=q;v.setUint32(2,code(session),true);v.setUint16(6,k,true);
  v.setUint16(8,age,true);v.setInt16(10,angle,true);
  let crc=65535;
  for(let i=0;i<14;i++){
   crc^=b[i]<<8;
   for(let j=0;j<8;j++)crc=((crc<<1)^((crc&32768)?4129:0))&65535;
  }
  v.setUint16(14,crc,true);return fold(stream,b);
 }
 function recordCRC(bytes,index){
  let v=0xffffffff;
  for(let i=0;i<bytes.length;i++){
   v^=i<4||i>=index&&i<index+4?0:bytes[i];
   for(let n=0;n<8;n++)v=(v>>>1)^((v&1)?0xedb88320:0);
  }
  return (~v)>>>0;
 }
 function fileset(inputs){
  const session=Object.hasOwn(inputs,"stream_dump")||Object.hasOwn(inputs,"sweep_tx")?"SRF1":
    Object.hasOwn(inputs,"nrf_stats")||Object.hasOwn(inputs,"queue_stats")||Object.hasOwn(inputs,"bench_stats")?"NRF1":
    inputs.shadow_watch?.length===44064?"NRF1":"SRF1";
  const schema=NEED[session],absent=Object.keys(schema).filter(k=>!Object.hasOwn(inputs,k));
  const extra=Object.keys(inputs).filter(k=>!Object.hasOwn(schema,k));
  require(!extra.length,"混入本组之外的文件，请只选同一轮的 "+session+" 文件。");
  require(!absent.length,"缺少 "+absent.map(k=>k+".bin").join("、"));
  for(const [k,n] of Object.entries(schema)){
   const value=inputs[k];
   require(value instanceof Uint8Array&&value.length===n,k+".bin 应为 "+n+" 字节");
  }
  return session;
 }
 function optical(raw,packets,stream,expectedCRC){
  const c=raw.stream_dump,tx=raw.sweep_tx,v=view(c),h=words(c,24),s=words(tx,16);
  require(h[0]===code("SRC1")&&h[1]===1&&!h[2]&&h[3]===0xffffffff&&h[23]===recordCRC(c,92)&&h[19]===expectedCRC,"SRC1 采样头、权重或校验码异常");
  require(h[8]===2000&&h[9]===2000&&h[10]===250&&!(h[20]&2)&&!(h[21]&15)&&!h[22]&&
    elapsed(h[5],h[4])>=12&&elapsed(h[5],h[4])<78&&elapsed(h[6],h[5])===12000000-78,"采集数量、标记或时钟异常");
  require(h[14]>=1&&h[14]<=3&&h[15]>0&&h[15]<5840&&h.slice(16,19).every(t=>t>0&&t<18000),"采样延迟越界");
  require(s[0]===code("SRF1")&&s[1]===1&&s[2]===s[0]&&s[3]===42&&s[4]===250&&s[5]===250&&!s[6]&&s[7]===stream&&
    s[14]===h[23]&&s[15]===recordCRC(tx,60),"SRF1 发送与采集、接收文件不配对");
  require(s[9]>0&&s[9]<s[8]&&s[8]>h[18]&&s[8]<18000&&s[10]>=s[8]&&s[10]<24000,"发送时间越界");
  let hits=0,clip=0,noise=0,peakDepth=0,delayMax=0;
  for(let i=0;i<250;i++){
   const a=96+20*i,last=u32(v,a),delay=u16(v,a+4),flags=c[a+6],depth=c[a+7],
     alpha=f32(v,a+8),peak=f32(v,a+12),confidence=f32(v,a+16),p=packets[i];
   const title=`第 ${i+1} 窗`;
   require(elapsed(last,h[5])===(i+1)*48000-78&&delay>28&&delay<=h[18]&&depth>=1&&depth<=h[14],title+" 时序异常");
   const seen=Number(Boolean(flags&4)),clipped=Number(Boolean(flags&1)),spur=Number(Boolean(flags&2));
   require(flags<=4&&Math.abs(alpha)<=Math.PI+1e-6&&peak>=0&&peak<=4095&&confidence>=0&&confidence<=1.000001&&
     (seen?peak>0&&confidence>0:alpha===0&&peak===0&&confidence===0),title+" 光电字段异常");
   const quant=x=>Math.sign(x)*Math.floor(Math.abs(x)+.5);
   const deg=Math.fround(Math.fround(18000/Math.fround(Math.PI))*alpha);
   const angle=Math.max(-18000,Math.min(18000,quant(deg)));
   const q=seen?Math.min(100,Math.max(1,quant(Math.fround(confidence*100)))):0;
   require(p.seen===seen&&p.angle===angle&&p.q===q,title+" 的光电判断与接收端不一致");
   Object.assign(p,{peak,clipped,interference:spur,delay});
   hits+=seen;clip+=clipped;noise+=spur;peakDepth=Math.max(depth,peakDepth);delayMax=Math.max(delay,delayMax);
   if(i===0||i===249){
    const at=elapsed(s[i===0?11:12],last);
    require(at>delay&&at<=s[8],title+" 发包时间异常");
   }
  }
  require(h[11]===hits&&h[12]===clip&&h[13]===noise&&h[14]===peakDepth&&h[18]===delayMax,"光电统计与逐窗不一致");
  const dt=elapsed(s[13],h[6]),end=elapsed(h[7],h[6]);
  require(dt>=elapsed(s[12],h[6])&&dt<=s[10]&&end>=dt&&end<30000&&end>=packets.at(-1).delay,"发包收尾顺序异常");
  return {clip,noise};
 }
 function older(raw,packets,stream){
  const c=raw.bench_stats,v=view(c),q=words(raw.queue_stats,7),n=words(raw.nrf_stats,8);
  require(c[0]===9&&u32(v,4)===2500&&u32(v,8)===packets.filter(p=>p.seen).length&&u32(v,12)===0&&u32(v,16)===0&&
    u32(v,20)===0&&u32(v,28)===0&&u16(v,32)===0&&!c[40]&&Number.isFinite(f32(v,36))&&f32(v,36)>=0,"NRF1 采样记录不完整");
  require(q[0]>=1&&q[0]<=8&&q[1]>0&&q[1]<2400&&q[2]>0&&q[2]<19200&&q[3]>0&&q[3]<19200&&
    !q[4]&&!q[5]&&!q[6]&&u32(v,24)>0&&u32(v,24)<153600,"NRF1 采样队列或时序异常");
  require(n[0]===2500&&!n[1]&&n[2]>0&&n[2]<153600&&n[3]===2500&&n[4]===code("NRF1")&&n[5]===42&&
    n[6]===stream&&n[7]===2500,"NRF1 发射记录与接收记录不配对");
  return {clip:null,noise:null};
 }
 function packetsFrom(raw,session,count){
  const b=raw.shadow_frames,v=view(b),h=words(b,4);
  require(h[0]===code(session)&&h[1]===42&&h[2]===count&&!h[3],"接收端会话、信道或帧数错误");
  let stream=2166136261,prev=null;
  const packets=[];
  for(let i=0;i<count;i++){
   const a=16+i*16,ms=u32(v,a),seq=u16(v,a+4),age=u16(v,a+6),angle=v.getInt16(a+8,true),q=b[a+10],lock=b[a+11],seen=b[a+14];
   const caption=`第 ${i+1} 包`;
   require(seq===i+1&&!u16(v,a+12)&&!b[a+15]&&age>=2&&age<=4&&(session==="NRF1"||age===4)&&
    (seen===0?!q&&!angle:seen===1&&q>=1&&q<=100&&Math.abs(angle)<=18000),caption+" 内容错误");
   const dt=prev?elapsed(ms,prev.ms):0;
   require(!prev||dt>=1&&dt<=8,caption+" 间隔异常");
   const chain=prev&&dt>=3&&dt+prev.age>age&&norm(angle-prev.angle)<=4500;
   const good=seen&&q>=55;
   require(lock===(good?Math.min(3,(chain?prev.lock:0)+1):0),caption+" 接收锁定异常");
   stream=wire(stream,session,seq,age,angle,q,seen);
   prev={ms,seq,age,angle,q,lock,seen,chain:Boolean(chain),good:Boolean(good)};
   packets.push(prev);
  }
  const span=elapsed(packets.at(-1).ms,packets[0].ms);
  require(Math.abs(span-(count-1)*4)<=(session==="NRF1"?200:40),"首末包间隔异常");
  return {packets,stream};
 }
 function header(raw,session,packets,stream,source){
  const w=raw.shadow_watch,h=words(w,16),n=words(raw.shadow_report,20),b=raw.shadow_report;
  const bodyTag=code(session==="SRF1"?"SSR1":"NSH1");
  require(n[0]===bodyTag&&n[1]===1&&n[2]===source&&n[3]===1&&!n[9]&&!n[10]&&!n[11]&&n[12]===42&&n[13]===1&&
    n[14]>=1&&n[14]<=2&&(source?n[15]>=30:n[15]===0)&&!n[16]&&!n[17]&&!n[18]&&!n[19],"短导航记录未完成，或版本、传感器、接收状态异常");
  require(n[5]===packets[0].ms&&n[6]===packets.at(-1).ms&&elapsed(n[5],n[4])<60000&&
    elapsed(n[7],n[5])<11000&&elapsed(n[7],n[6])>=120&&elapsed(n[7],n[6])<=122,"短记录起止时间异常");
  const span=elapsed(n[7],n[4]);
  require(span<=n[8]*n[14]+2&&n[8]<=span+1,"轮询次数异常");
  require(h[0]===code("BFO1")&&h[1]===1&&h[2]===code(session)&&h[3]===source&&h[4]===n[4]&&h[5]===n[5]&&h[7]===n[6]&&
    h[8]===n[7]&&h[9]===1&&h[10]===packets.length&&h[12]===stream&&!h[14],"全程记录与短导航或报文不匹配");
  const count=h[11],origin=h[6],end=h[15],used=64+count*20;
  require(count>42&&used<=w.length&&elapsed(origin,n[5])<=1&&elapsed(u32(view(b),80),origin)===5,"全程起点或拍数异常");
  require(elapsed(end,origin)===count*5&&elapsed(end,h[7])>=115&&elapsed(end,h[7])<120&&
    elapsed(n[7],end)>=1&&elapsed(n[7],end)<=7,"全程记录缺少结束标记或静默段");
  require(!w.subarray(used).some(x=>x)&&fold(2166136261,w.subarray(64,used))===h[13],"全程记录校验码或尾部错误");
  return {count,origin,end,tail:elapsed(end,h[7])};
 }
 function shortTick(bytes,n,seq,ms,packet,source,state,packets){
  const v=view(bytes),a=80+(n-1)*52,mode=bytes[a+32],flags=bytes[a+33],lock=bytes[a+34];
  const speed=f32(v,a+12),yaw=f32(v,a+16),left=f32(v,a+20),right=f32(v,a+24),head=f32(v,a+40),cap=f32(v,a+44);
  const label=`短导航第 ${n} 拍`;
  const fresh=Boolean(flags&4),ref=Boolean(flags&8),gate=Boolean(flags&32),age=elapsed(ms,packet.ms);
  require(u32(v,a)===ms&&u16(v,a+28)===seq&&age===u16(v,a+30)&&age<=8&&fresh&&
    Boolean(flags&16)===Boolean(packet.seen)&&u16(v,a+36)<=6&&!(flags&192)&&
    !bytes[a+35]&&!u16(v,a+38)&&!u32(v,a+48),label+" 时间、接收序号或状态错误");
  require(Boolean(flags&1)===(n>=6&&n<42)&&Boolean(flags&2)===(n===42),label+" 许可异常");
  require([speed,yaw,left,right,head,cap].every(Number.isFinite)&&speed>=0&&speed<=cap+1e-6&&cap>=0&&cap<=.151&&
    Math.abs(yaw)<=1.801&&Math.abs(head)<=Math.PI+1e-5&&Math.max(Math.abs(left),Math.abs(right))<=.50001,label+" 数值异常");
  if(!source)require(!u32(v,a+4)&&!u32(v,a+8)&&u16(v,a+36)===0&&head===0,label+" 固定输入变化");
  while(state.pos<seq){
    const q=packets[state.pos];
    state.lock=q.good?Math.min(3,(state.pos>1&&q.chain?state.lock:0)+1):0;
    state.pos++;
  }
  if(n<=10||n!==42&&!ref)state.lock=0;
  const fits=n*5>=age+packet.age+6;
  require(lock===state.lock&&(n===42||(!ref||fits)&&(source||ref===fits)),label+" 光锁或方向参考错误");
  if(n===42)require(mode===5&&!ref,label+" 未结束");
  else if(n<10)require(mode===0,label+" 提前启动");
  else if(n===10||lock<3||!ref||cap===0)require(mode===(state.tracked?4:1),label+" 未按条件等待");
  else{require(mode===2||mode===3,label+" 没有产生预期指令");state.tracked=true}
  require(gate===(mode===2||mode===3),label+" 内存请求异常");
  if(gate){
    require(lock===3&&ref&&packet.seen&&Boolean(flags&1)&&(mode!==2||speed===0),label+" 锁定条件不足");
    if(!source)require(yawOk(packet.angle,yaw),label+" 方向错误");
  }else require(speed===0&&yaw===0&&left===0&&right===0,label+" 等待状态输出不为零");
  return {mode,gate,left,right,head,ref,yaw,speed};
 }
 function yawOk(angle,yaw){
  const expected=Math.max(-1.8,Math.min(1.8,2.5*angle*Math.PI/18000));
  return Math.abs(angle)===18000?close(Math.abs(expected),Math.abs(yaw),.00002):close(expected,yaw,.00002);
 }
 function timeline(raw,session,packets,meta,source){
  const v=view(raw.shadow_watch),state={pos:1,lock:0,tracked:false},rows=[];
  let pos=1,lock=0,mode=0,tracked=false,speed=0;
  for(let n=1;n<=meta.count;n++){
   const a=64+20*(n-1),ms=u32(v,a),seq=u16(v,a+12),rel=elapsed(ms,meta.origin),label=`全程第 ${n} 拍`;
   require(rel===n*5&&!v.getUint8(a+19)&&seq>=2&&seq>=pos&&seq<=packets.length,label+" 计时或序号异常");
   while(pos<seq){
    const packet=packets[pos];
    require(elapsed(ms,packet.ms)<0x80000000,label+" 提前使用未来的帧");
    lock=packet.good?Math.min(3,1+(pos>1&&packet.chain?lock:0)):0;pos++;
   }
   if(pos<packets.length)require(elapsed(packets[pos].ms,ms)<0x80000000,label+" 遗漏更近的帧");
   const p=packets[seq-1],age=elapsed(ms,p.ms),fresh=age<80&&age+p.age+6<100,last=age>=115;
   require(u16(v,a+14)===age&&last===(n===meta.count),label+" 帧龄或结束时间异常");
   if(rel<=50||!fresh)lock=0;
   const angle=p.angle*Math.PI/18000;
   if(last)mode=5;
   else if(rel<50)mode=0;
   else if(lock<3)mode=tracked?4:1;
   else{tracked=true;mode=Math.abs(angle)>=(mode===2 ? .6 : .7)?2:3}
   const request=mode===2||mode===3;
   const flags=(rel>=30&&!last?1:0)|(last?2:0)|(fresh?4:0)|(p.seen?16:0)|(request?32:0)|(n%2&&!last?128:0);
   speed=mode===3?Math.min(.15*Math.cos(angle),speed+.004):0;
   const actual=f32(v,a+4),yaw=f32(v,a+8);
   require(v.getUint8(a+17)===flags&&v.getUint8(a+16)===mode&&v.getUint8(a+18)===lock,label+" 锁定、请求或状态错误");
   require(close(actual,speed)&&(request?yawOk(p.angle,yaw):actual===0&&yaw===0),label+" 速度或转向异常");
   const short=n<=42?shortTick(raw.shadow_report,n,seq,ms,p,source,state,packets):null;
   const reason=request?"active":last?"stop":rel<=50?"start":!fresh?"timeout":!p.seen?"dark":p.q<55?"weak":"lock";
   rows.push({n,ms,rel,age,seq,lock,mode,flags,request,fresh,reason,short,speed:actual,yaw,p});
  }
  return rows;
 }
 // Apply only a hypothetical C link veto to validated, complete captures.
 // No bad packet, sequence hole or midstream outage is permitted by the reader.
 function compareLink(rows){
  let armed=false,trip=null,cut=0;
  for(const r of rows){
   if(r.request)armed=true;
   const expires=Math.min(20,60-30-r.p.age);
   if(armed&&trip===null&&r.age>=expires)trip=r.rel-r.age+expires;
   r.compareLatch=trip!==null;
   r.compareRequest=r.request&&!r.compareLatch;
   if(r.request&&r.compareLatch)cut++;
  }
  const last=rows.at(-1);
  return {trip,cut,last:last.rel-last.age};
 }
 function analyze(raw,source,expectedCRC){
  require(source===0||source===1,"请选择固定输入或传感器版");
  const session=fileset(raw),len=session==="SRF1"?250:2500;
  const {packets,stream}=packetsFrom(raw,session,len);
  const head=session==="SRF1"?optical(raw,packets,stream,expectedCRC):older(raw,packets,stream);
  const meta=header(raw,session,packets,stream,source);
  const rows=timeline(raw,session,packets,meta,source);
  const events=[];
  for(const row of rows){
   const last=events.at(-1);
   if(!last||row.request!==last.request)events.push({first:row,last:row,request:row.request});
   else last.last=row;
  }
  for(let i=0;i<events.length;i++)events[i].next=events[i+1]?.first||null;
  return {session,packets,head,meta,rows,events,source,comparison:compareLink(rows)};
 }
 return {analyze,NEED,modes,fileset,fold,recordCRC,elapsed};
})();
if(typeof module!=="undefined"&&module.exports)module.exports=WatchReader;
