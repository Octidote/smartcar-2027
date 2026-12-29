"use strict";
const $=id=>document.getElementById(id);
let live=null,originTag="",readID=0,axis=null,index=0;
const labels=["#adbbc7","#adbbc7","#3a66bb","#07796e","#df9335","#566472"];
const cause={
 start:"启动等待",active:"正在追灯",dark:"收到未检出光的帧",weak:"信号质量低于 55",
 lock:"重新积累连续帧",timeout:"最后一包已超时",stop:"静默段结束"
};
const reasonText={
 start:"先等模拟发车许可稳定，再重新积累光信号。",
 active:"当前已锁定。正角速度请求向 D2 方向转，负角速度请求反向转。",
 dark:"车身收到了新包，里面没有有效光信号。检查灯、窗口遮挡、饱和及干扰。",
 weak:"头部报告有光，但质量过低。这一拍先取消追灯请求。",
 lock:"还在等待连续的合格帧。大幅转向或间隔过短会打断原有锁定。",
 timeout:"没有新包，上一包已超过可用时间。请区分正常收尾、发射停止和链路问题。",
 stop:"静默持续到本轮结束，所有请求已清零。"
};
function notice(text,cls=""){
 $("notice").className=cls;$("notice").textContent=text;
}
function clearPanel(text,cls=""){
 live=null;axis=null;originTag="";index=0;
 $("content").hidden=true;$("export").disabled=true;
 for(const id of ["chart","events","stats","compare","explain","readout","now","label","serial"])$(id).replaceChildren();
 notice(text,cls);
}
function statusCard(title,value,sub){
 const card=document.createElement("div");card.className="stat";
 card.innerHTML=`<span class="label">${title}</span><strong>${value}</strong><small>${sub}</small>`;
 return card;
}
function setup(raw,demo=false){
 const source=Number($("source").value);
 const run=WatchReader.analyze(raw,source,EXPECTED_CRC);
 const sameValues=EXAMPLE.kind==="ARM_SYNTHETIC_FIXED_SRF1_CHANGE"&&run.session==="SRF1"&&
   Object.entries(EXAMPLE.files).every(([k,text])=>{
    const bytes=atob(text);return raw[k].length===bytes.length&&raw[k].every((v,i)=>v===bytes.charCodeAt(i));
   });
 demo=demo||sameValues;
 live=run;
 originTag=demo?"合成示例":"本地导入";
 $("export").disabled=false;$("content").hidden=false;
 const {events,rows,meta,packets,head,session}=live;
 const quiet=events.filter(e=>!e.request&&e.first.n>1),recoveries=quiet.filter(e=>e.next);
 const first=events.find(e=>e.request)?.first;
 const hold=recoveries.map(e=>e.next.rel-e.first.rel);
 const final=rows.at(-1);
 const {last,trip,cut}=live.comparison;
 $("compare").textContent="末包位于 "+last+" ms。"+(trip===null?"未出现启用后的通信锁止。":
   "按假设在 "+trip+" ms 锁止，原内存记录中其后还有 "+cut+" 拍追灯请求。")+"无线镜像仍保持原观察逻辑。";
 const lastActive=rows.findLast(r=>r.request);
 const silent=lastActive?Math.max(0,lastActive.rel-(packets.at(-1).ms-meta.origin>>>0)):0;
 const later=rows.filter(r=>r.request&&r.rel>210).length;
 $("stats").replaceChildren(
  statusCard("首次追灯请求",first?first.rel+" ms":"无","从车身观察起点算起"),
  statusCard("中断后恢复",recoveries.length+" 次",hold.length?`最长等待 ${Math.max(...hold)} ms`:"本轮无重新锁定记录"),
  statusCard("末包后最后请求",lastActive&&silent>0?"+"+silent+" ms":"无",`结束标记在末包后 ${meta.tail} ms`),
  statusCard("210 ms 后的请求",later+" 拍",`全程 ${rows.length} 拍，终点 ${final.rel} ms`)
 );
 $("serial").textContent=`${session} · ${packets.length.toLocaleString("zh-CN")} 包 · ${source?"传感器版":"固定输入版"}`;
 $("label").textContent=originTag+" · 仅作变化诊断";
 const note=demo?"合成回放。光电、计时和无线输入均由电脑提供，未使用实物。":"已读取本地文件。两端逐包相符，仍需核对轮次及采集条件。";
 const quality=head.clip===null?"NRF1 不含每窗的削顶与干扰标记。":`削顶 ${head.clip} 窗，干扰 ${head.noise} 窗。`;
 notice(note+quality+(head.clip?" 存在削顶，请先复核量程。":""),head.clip?"err":demo?"":"local");
 renderEvents(quiet);
 index=(recoveries.find(e=>e.first.rel>210&&e.first.reason==="dark")||quiet[0]||events[0]).first.n-1;
 $("cursor").max=String(rows.length);
 draw();show(index);
}
function renderEvents(events){
 const list=$("events");list.replaceChildren();
 if(!events.length){
  list.textContent=live.rows.some(r=>r.request)?"没有追灯请求中断记录。":"本轮没有出现追灯请求，检查暗场、光电方向、质量与启动条件。";
  return;
 }
 for(const e of events){
  const el=document.createElement("button"),r=e.first;
  el.dataset.first=String(r.n);el.dataset.last=String(e.last.n);
  el.innerHTML=`<b>${r.rel} ms　${cause[r.reason]}</b><small>${e.next?`${e.next.rel} ms 恢复　·　等待 ${e.next.rel-r.rel} ms`:"直到本轮结束均未再请求"}</small>`;
  el.onclick=()=>{show(r.n-1);$("chart").scrollIntoView({block:"center",behavior:"instant"})};
  list.append(el);
 }
}
function draw(){
 if(!live)return;
 const svg=$("chart"),w=Math.max(254,Math.floor(svg.getBoundingClientRect().width));
 const x0=w>540?84:54,x1=w-13,range=live.rows.at(-1).rel;
 const x=t=>x0+t/range*(x1-x0),color="#d8e4e7";
 const parts=[];
 svg.setAttribute("viewBox",`0 0 ${w} 287`);
 const line=(ax,ay,bx,by,c=color,dash="")=>`<path d="M${ax} ${ay}L${bx} ${by}" stroke="${c}" stroke-width="1" stroke-dasharray="${dash}"/>`;
 const text=(xx,yy,t,a="end")=>`<text x="${xx}" y="${yy}" text-anchor="${a}">${t}</text>`;
 const bands=[[16,100,"方向 °"],[117,163,"质量"],[180,201,"判断"],[219,260,w>540?"目标 m/s":"m/s"]];
 for(const [a,b,t] of bands){
  parts.push(`<rect x="${x0}" y="${a}" width="${x1-x0}" height="${b-a}" rx="3" fill="#f1f5f7"/>`,
    text(x0-7,(a+b)/2+4,t));
 }
 const tickStep=live.session==="SRF1"?(w>760?100:w>450?200:400):(w>760?1000:w>450?2000:4000);
 for(let t=0;t<=range;t+=tickStep){
  parts.push(line(x(t),10,x(t),264),text(x(t),279,t,t===0?"start":t>range*.92?"end":"middle"));
 }
 parts.push(text(x0-8,279,"ms"),text(x0-7,24,"+180"),text(x0-7,99,"−180"),text(x0-7,126,"100"),text(x0-7,224,"0.15"));
 parts.push(line(x0,58,x1,58,"#afc6cd"),line(x0,163-.55*46,x1,163-.55*46,"#b76d22","4 3"));
 let dots="",quality="",speed="",bars="",edge=0,current=live.rows[0].mode;
 const block=(a,b,mode)=>`<rect x="${x(a)}" y="180" width="${Math.max(.3,x(b)-x(a)+.1)}" height="21" fill="${labels[mode]}"/>`;
 for(const r of live.rows){
  if(current!==r.mode){bars+=block(edge,r.rel-2.5,current);edge=r.rel-2.5;current=r.mode}
  const px=x(r.rel).toFixed(2);
  if(r.fresh&&r.p.seen)dots+=`M${px} ${(58-42*r.p.angle/18000).toFixed(2)}h.2`;
  quality+=(quality?"L":"M")+px+" "+(163-46*(r.fresh?r.p.q:0)/100).toFixed(2);
  speed+=(speed?"L":"M")+px+" "+(260-41*r.speed/.15).toFixed(2);
 }
 bars+=block(edge,range,current);
 parts.push(bars,`<path d="${dots}" fill="none" stroke="#275bbb" stroke-linecap="round" stroke-width="${w>560?3.2:2.5}"/>
 <path d="${quality}" stroke="#946226" stroke-width="1.8" fill="none"/>
 <path d="${speed}" stroke="#087968" stroke-width="2.2" fill="none"/>`);
 parts.push(line(x(210),9,x(210),265,"#517088","4 4"),
  `<g id="pointer" pointer-events="none"><path d="M0 13V263" stroke="#102932" stroke-width="1.55"/><path d="M-5 6h10L0 14Z" fill="#102932"/></g>`);
 svg.innerHTML=parts.join("");
 axis={x,x0,x1,w};placeCursor();
}
function placeCursor(){
 if(!axis||!live||!$("pointer"))return;
 $("pointer").setAttribute("transform",`translate(${axis.x(live.rows[index].rel)},0)`);
}
function show(i){
 if(!live)return;
 index=Math.max(0,Math.min(live.rows.length-1,i));
 const row=live.rows[index],p=row.p,short=row.short;
 $("cursor").value=String(row.n);
 $("now").textContent=`${row.rel} ms · 第 ${row.n} 拍`;
 $("prev").disabled=index===0;$("next").disabled=index===live.rows.length-1;
 const stale=!row.fresh?"已过期":!p.seen?"未检出":`${(p.angle/100).toFixed(2)}°`;
 const note=row.age>=8&&row.fresh?" 这一拍沿用了旧包，请看帧龄。":"";
 $("explain").textContent=WatchReader.modes[row.mode]+"　"+reasonText[row.reason]+note+
   (row.compareLatch?"　C 版通信对照已锁止，"+(row.request?"此拍请求会被撤掉。":"原请求也已清零。"):"");
 $("readout").innerHTML=`
 <div><small>最近的接收包 · ${row.seq}</small><strong class="val">${stale}　质量 ${p.q}</strong>
 <p class="sub">已收 ${row.age} ms　·　发送前标记 ${p.age} ms</p>
 <p class="sub">${p.peak===undefined?"NRF1 不含逐窗幅值":p.clipped?"削顶":p.interference?"干扰":"峰幅 "+p.peak.toFixed(1)+" 码"}</p></div>
 <div><small>固定轴判断 · ${row.lock} / 3 包锁定</small><strong>${WatchReader.modes[row.mode]}</strong>
 <p class="sub">${row.speed.toFixed(3)} m/s　·　${row.yaw.toFixed(3)} rad/s</p>
 <p class="sub">${row.request?"内存请求有效":"当前不请求运动"}</p></div>
 <div><small>前 210 ms 完整导航</small><strong>${short?WatchReader.modes[short.mode]:"短记录已结束"}</strong>
 <p class="sub">${short?"左 "+short.left.toFixed(3)+"　右 "+short.right.toFixed(3)+"（内存）":"没有后续轮控数据"}</p>
 <p class="sub">${short?"目标 "+short.speed.toFixed(3)+" m/s":"固定轴观察继续到静默收尾"}</p></div>`;
 for(const b of $("events").children)b.classList.toggle("active",Number(b.dataset.first)<=row.n&&Number(b.dataset.last)>=row.n);
 placeCursor();
}
function example(){
 readID++;clearPanel("加载合成示例…");$("source").value="0";
 const data={};
 for(const [k,v] of Object.entries(EXAMPLE.files))data[k]=Uint8Array.from(atob(v),s=>s.charCodeAt(0));
 try{setup(data,true)}catch(e){clearPanel("示例读取失败。"+e.message,"err")}
}
async function loadFiles(files){
 const id=++readID;
 clearPanel("正在本地复核所选文件…");
 try{
  const values=Object.create(null),schemas=Object.values(WatchReader.NEED);
  for(const file of files){
   if(!file.name.endsWith(".bin"))throw Error("只选择 SWD 导出的 .bin 文件。");
   const name=file.name.slice(0,-4);
   if(Object.hasOwn(values,name)||!schemas.some(s=>Object.hasOwn(s,name)))throw Error("重复或未知文件 "+file.name);
   if(!schemas.some(s=>s[name]===file.size))throw Error(file.name+" 文件长度不符。请按本版 ELF 的符号重新导出。");
   values[name]=new Uint8Array(await file.arrayBuffer());
   if(id!==readID)return;
  }
  setup(values);
 }catch(e){if(id===readID)clearPanel("没有生成图。"+e.message,"err")}
}
$("export").onclick=()=>{
 if(!live)return;
 const demo=originTag==="合成示例";
 const data=[["标记","会话","车身镜像","控制拍","相对毫秒","接收时间戳毫秒","序号","收到后毫秒","头部标称毫秒","检测","原包方向百分之一度","质量","当前有效","任务锁定数","判断","目标米每秒","目标弧度每秒","请求仅内存","短导航状态","短导航左","短导航右","假设C通信锁止","叠加否决后请求"]];
 for(const r of live.rows)data.push([originTag,live.session,live.source?"sensors":"fixed",r.n,r.rel,r.p.ms,r.seq,r.age,r.p.age,r.p.seen,r.p.seen?r.p.angle:"",r.p.q,Number(r.fresh),r.lock,WatchReader.modes[r.mode],r.speed,r.yaw,Number(r.request),r.short?WatchReader.modes[r.short.mode]:"",r.short?.left??"",r.short?.right??"",Number(r.compareLatch),Number(r.compareRequest)]);
 const blob=new Blob(["\ufeff",data.map(row=>row.join(",")).join("\r\n")+"\r\n"],{type:"text/csv;charset=utf-8"});
 const a=document.createElement("a");a.href=URL.createObjectURL(blob);
 a.download=`BFO1-${live.session}-${live.source?"sensors":"fixed"}-${demo?"合成示例":"本地导入"}.csv`;
 document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
};
$("source").onchange=()=>{readID++;clearPanel("车身镜像已切换，请重新选择同一轮文件。")};
$("open").onclick=()=>{$("files").value="";$("files").click()};
$("files").onchange=e=>{if(e.target.files.length)loadFiles([...e.target.files])};
$("example").onclick=example;$("next").onclick=()=>show(index+1);$("prev").onclick=()=>show(index-1);
$("jump").onclick=()=>{
 if(!live)return;
 const {rows}=live,n=rows.findIndex((r,i)=>i>index&&(r.mode!==rows[i-1].mode||r.reason!==rows[i-1].reason));
 show(n>=0?n:0);
};
$("cursor").oninput=e=>show(Number(e.target.value)-1);
function hit(event){
 if(!axis||!live)return;
 const rect=$("chart").getBoundingClientRect(),width=Math.min(rect.width,rect.height*axis.w/287);
 const x=(event.clientX-rect.left-(rect.width-width)/2)*axis.w/width;
 show(Math.round((x-axis.x0)/(axis.x1-axis.x0)*live.rows.length)-1);
}
$("chart").onpointerdown=event=>{if(event.isPrimary){$("chart").setPointerCapture(event.pointerId);hit(event)}};
$("chart").onpointermove=event=>{if(event.isPrimary&&$("chart").hasPointerCapture(event.pointerId))hit(event)};
window.addEventListener("resize",()=>requestAnimationFrame(draw));
example();
