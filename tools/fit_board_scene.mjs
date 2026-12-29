// Rigid comparison of CAD fit and service access. No user hardware or live inputs.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {createHash} from 'node:crypto';
import {triangles,stl} from './mesh_export.mjs';
import A from './assembly_view.js';
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const base=path.join(root,'hardware/结构');
const [,,input,library]=process.argv;
const stage=path.dirname(input);
const read=fs.readFileSync;
const sha=x=>createHash('sha256').update(x).digest('hex');

const version=JSON.parse(read(path.join(library,'package.json'))).version;
assert.equal(version,'3.5.5');
const {default:load}=await import(pathToFileURL(path.join(library,'manifold.js')).href);
const cad=await load();cad.setup();
const {Manifold:M,Mesh}=cad;
function verified(name,sum){
  const data=read(path.join(base,name));
  assert.equal(sha(data),sum);
  return data;
}
const drive=JSON.parse(read(path.join(base,"传动后移试样/后移网格.json")));
const glb=verified('四板扩边装配-240mm-2mm.glb',drive.base);
const source=A.decode(glb.buffer.slice(glb.byteOffset,glb.byteOffset+glb.byteLength));
const mast=JSON.parse(verified('固定头横梁试样/试装网格.json',drive.mast));
const small=JSON.parse(verified('小磁座试样/方片网格.json',drive.flat));
const assembled=A.trial(source,mast,'straight',null,'service',small,drive,'rear');
assert.equal(assembled.length,281);
const r=n=>+n.toFixed(5);
const body=({pos,indices})=>new M(new Mesh({numProp:3,vertProperties:new Float32Array(pos),
                                          triVerts:new Uint32Array(indices)}));
const box=(x,y,z,a,b,c)=>M.cube([a,b,c],true).translate([x,y,z]);
const cyl=(x,y,z,h,d)=>M.cylinder(h,d/2,d/2,64).translate([x,y,z]);
const solids=assembled.map(body);


const {boards,leads,control}=JSON.parse(read(input));
const sync=item=>body({pos:item.vertices.flat(),indices:item.faces.flatMap(f=>f.slice(1,-1).flatMap((v,i)=>[f[0],v,f[i+2]]))});
// Local x,y is the board top view. PCB3 local x maps to +Y, local y to +Z.
const mapTo=(n,g)=>n===1?g.translate([-15,0,0]):n===3?g.rotate([90,0,90]).translate([0,0,-8]):g;
const cast=(name,body,extra={})=>({name,body,...extra});
function items(n){
 const key='PCB'+n,b=boards[key],[top,thick]=b.board;
 let modules=[],solders=[],front=[],exit=[],screws=[];
 for(const [ref,f]of Object.entries(b.parts)){
   const label=key+' '+ref;
   if(n===2&&ref[0]==='D')continue;
   let [x0,y0,x1,y1]=f.bounds;
   if(n===1&&ref==='L1'){
      const [cx,cy]=f.at; x0=cx-3.5;x1=cx+3.5;y0=cy-3.8;y1=cy+3.8;
   }
   const m=ref.startsWith('J'),h=f.height, flat=f.side===1?top:top-thick-h;
   const solid=M.extrude([f.polygon],h).translate([0,0,flat]);
   assert(solid.volume()>.001,label);
   const item=cast(label,mapTo(n,n===1&&ref==='L1'?box((x0+x1)/2,(y0+y1)/2,flat+h/2,x1-x0,y1-y0,h):solid),{n,ref,m});
   modules.push(item);
   if(m){
     const dz=f.code==='C428721'?10.3:f.code==='C160315'?7.5:f.code==='C160390'?2.4:f.code==='C158038'||f.code==='C20504437'?2:2.8;
     const w=x1-x0,d=y1-y0,cx=(x0+x1)/2,cy=(y0+y1)/2;
     const lift=f.code==='C428721'?12:10;
     front.push(cast(label+' 插线',mapTo(n,box(cx,cy,top+h+dz/2,w,d,dz)),{n,ref}));
     exit.push(cast(label+' 拔出',mapTo(n,box(cx,cy,top+h+(dz+lift)/2,w+.5,d+.5,dz+lift)),{n,ref}));
   }
 }
 for(const [id,p]of Object.entries(b.pads)){
   if(id.startsWith('TP')||id.startsWith('J106_'))continue;
   const ref=id.split('_')[0],h=ref==='R206'?1:n===4?1.8:n===2?2.2:2.5;
   const [x0,y0,x1,y1]=p.bounds;
   const [x,y]=p.pos,z=top-thick-h;
   const g=p.round?cyl(x,y,z,h,x1-x0+.3):box(x,y,z+h/2,x1-x0+.3,y1-y0+.3,h);
   solders.push(cast(key+' '+id+' 锡',mapTo(n,g),{n,ref}));
 }
 if(n===2||n===3)for(const [k,[p,d]]of Object.entries(b.mounts)){
   const [x,y]=p;
   screws.push(cast(key+' '+k+' 头',mapTo(n,cyl(x,y,top,2.5,n===2?4.8:5.7)),{n,ref:k}));
 }
 return {modules,solders,front,exit,screws};
}
const pcs=[1,2,3,4].map(items);
const all=pcs.flatMap(v=>[...v.modules,...v.solders,...v.screws]);
const wires=leads.map((v,i)=>cast(v.name,sync(v.nominal),{id:136+i,margin:sync(v.margin)}));
for(const [j,w]of wires.entries()) assert(w.name===assembled[136+j].name);
const retired=[...A.span(12,18),...A.span(45,46),...A.span(119,125),...A.span(133,151),...A.span(225,228)];
const baseParts=solids.flatMap((g,id)=>assembled[id].shell||retired.includes(id)?[]:[cast(assembled[id].name,g,{id})]);
const cleared={1:[7],2:[43],3:[162],4:[131,132]};
function boundsMeet(a,b,d){
 const aa=a.boundingBox(),bb=b.boundingBox();
 return aa.min.every((x,i)=>x<=bb.max[i]+d&&bb.min[i]<=aa.max[i]+d);
}
function distances(first,other,skip=()=>false,limit=3){
 let out=[];
 for(const a of first)for(const b of other){
   if(a===b||skip(a,b)||!boundsMeet(a.body,b.body,limit))continue;
   const d=r(a.body.minGap(b.body,limit));
   if(d>=limit)continue;
   let v=d<.0002?r(a.body.intersect(b.body).volume()):0;
   out.push([a.name,b.name,d,v]);
 }
 return out.sort((a,b)=>a[2]-b[2]||b[3]-a[3]);
}
const off=(a,b)=>cleared[a.n]?.includes(b.id);
const coreShift=[.75,-.55,.9];
const anchor=19.25, yz=[-10,10], sides=[-1,1];
const merge=(...parts)=>M.union(parts);
const cut=(item,...voids)=>M.difference([item,...voids]);
const bore=(x,y,z,h,d)=>M.cylinder(h,d/2,d/2,64).translate([x,y,z]);
const ann=(x,y,z,h,d,inner)=>cut(bore(x,y,z,h,d),bore(x,y,z-1,h+2,inner));
const hex=(x,y,z,h,flat)=>cut(M.cylinder(h,flat/Math.sqrt(3),flat/Math.sqrt(3),6).translate([x,y,z]),cyl(x,y,z-1,h+2,3.05));
const axial=(b,x,y,z)=>b.rotate([0,90,0]).translate([x,y,z]);
function revisedFrame(source,frame=true){
 const hi=frame?Math.fround(-32.1):-34.5,lo=frame?-34.5:-38;
 const fill=box(18.6,10,(lo+hi)/2,3.94,4.1,hi-lo);
 const wood=merge(source,fill,fill.translate([0,-20,0]));
 return cut(wood,...yz.map(y=>cyl(anchor,y,-39,8,3.44))).simplify(.00011);
}
const rev=[
 cast('主板托架 B',revisedFrame(solids[6]),{id:6}),
 cast('功率板竖架 B',revisedFrame(solids[161],false),{id:161}),
 cast('PCB4 右压条 B',solids[165].subtract(box(-3,-13.65,1.4,4.3,1.8,3.4)),{id:165}),
];
const looseNew=[];
function bolts(){
 for(const y of yz){
  const t=y<0?'右':'左';
  const head=merge(cyl(anchor,y,-32.1,3,5.5),cyl(anchor,y,-42.1,10.01,3));
  const washer=ann(anchor,y,-38.5,.5,7,3.25);
  const nut=hex(0,0,-40.9,2.4,5.5).rotate([0,0,30]).translate([anchor,y,0]);
  const xbolt=axial(merge(cyl(0,0,-8,8.01,3),cyl(0,0,0,3,5.5)),28.0931,y,-23.5);
  const pad=axial(ann(0,0,0,.3,5.6,3.25),27.7931,y,-23.5);
  const trap=axial(hex(0,0,0,2.4,5.5),22.2069,y,-23.5);
  for(const [k,g]of Object.entries({'底脚 M3×10':head,'底脚垫':washer,'底脚母':nut,'板面 M3×8':xbolt,'板面绝缘垫':pad,'背面母':trap})){
    looseNew.push(cast('PCB3 '+t+k,g,{n:3}));
  }
 }
}
bolts();
const core=cast('核心板 B 余量',box(-15+coreShift[0],.6+coreShift[1],-22.2969+coreShift[2],38.5,20.5,10.5),{id:19});
const parked=[148,149,150,151,164,165,169,171,176,178];
const filtering=q=>![6,161,165,19].includes(q.id);
const nonHead=q=>q.n!==2&&(!Number.isInteger(q.id)||assembled[q.id]?.g!==3);
const fitBoards=[...all.filter(q=>!(q.n===2&&['J201','J1'].includes(q.ref)||q.n===3&&q.ref.startsWith('MH'))),...looseNew];
const rest=[...baseParts.filter(filtering),...rev,core];
const inner=[...fitBoards,...rest,...wires].filter(nonHead);
const pairWire=(w,p)=>({136:[126,4],137:[128,4],138:[126,127],139:[127,129],140:[127,130],141:[129],142:[127],143:[130],144:[127],146:[81],147:[88],148:[81],149:[88]}[w.id]||[]).includes(p.id);
const service=(group,obs,path)=>path.slice(1).map((v,i)=>{
 const envelope=group.map(p=>cast(p.name,M.hull([p.body.translate(path[i]),p.body.translate(v)])));
 return distances(envelope,obs,()=>false,10);
});

const use=p=>p.n!==2||!['J1','J201'].includes(p.ref);
const plugs=pcs.flatMap(p=>p.front).filter(use);
const exits=pcs.flatMap(p=>p.exit).filter(use);
const margin=wires.map(w=>({...w,body:w.margin}));
const sameRef=(a,b)=>a.n===b.n&&a.ref===b.ref;
const fitKey=(p,n,ref)=>p.n===n&&p.ref===ref;
function audit(items,caption,min=0){
 for(const [a,b,d,v] of items)assert(Math.abs(v)<.0005&&d>=min,caption+' '+JSON.stringify([a,b,d,v]));
 return items.slice(0,5);
}
function footprint(){
 const physical=[...rest,...fitBoards,...plugs];
 const tested=distances([...fitBoards,...rev,core,...plugs],physical,(a,b)=>off(a,b)||(fitKey(a,2,'R206')&&fitKey(b,2,'R206')),1);
 const checks=audit(tested,'nominal fit');
 const views=pcs.map((group,i)=>{
  const other=[...rest,...fitBoards,...plugs,...wires];
  const pins=distances(group.solders.filter(use),rest,off,8);
  const cases=distances(group.modules.filter(use),rest,off,5);
  const service=distances(group.exit.filter(use),other,(a,b)=>sameRef(a,b)||
   (wires.includes(b)&&b.name.match(new RegExp('\\b'+a.ref+'\\b'))),8);
  return {board:headingOf(i),cases:audit(cases,'on board'),pins:audit(pins,'solder'),
          exit:audit(service,'plug path'),exit_count:group.exit.filter(use).length};
 });
 const compare=distances(pcs[1].solders.filter(p=>!use(p)),rest,off,.6);
 const prior=[cast('旧位',box(-15,.6,-22.2969,38.5,20.5,10.5))];
 const coreClashes=distances(prior,pcs[0].modules,()=>false,.1);
 const coreClear=distances([core],[...fitBoards,...margin,...plugs,...rest],()=>false,3);
 const vol=compare.filter(([a,b,d,v])=>v>.0005);
 assert(vol.length===12&&coreClashes.filter(q=>q[3]>.001).length===2);
 assert(views[1].pins[0][2]>3.4);
 const early=yz.map(y=>cast('原位 M3',cyl(18.6,y,-32.1,3,5.5)));
 const old=distances(early,[cast('PCB1',solids[7])]);
 const now=distances([looseNew[0],looseNew[6]],[cast('PCB1',solids[7])]);
 assert(old.length===2&&old.every(q=>q[3]>.28)&&now.every(q=>q[2]>.49));
 const cap=g=>distances([cast('右压条',g)],pcs[3].modules,()=>false,1.5);
 const r508={old:cap(solids[165]),now:cap(rev[2].body)};
 assert(r508.now.find(q=>q[1]==='PCB4 R508')[2]>.89);
 const maximum=cast('65 × 32 × 25',box(-19,0,-51.8,65,32,25));
 const pack=audit(distances([maximum],[...looseNew,...rev]),'max pack',1.8);
 return {checks,views,excluded_head_tails:compare,coreClashes,coreClear:audit(coreClear,'core',.6),
   frame:{old,now},r508,pack};
}
function headingOf(i){return 'PCB'+(i+1)}
function cableFit(){
 const obstacles=[...rest,...fitBoards,...plugs];
 const owns=(w,p)=>pairWire(w,p)||(plugs.includes(p)&&w.name.match(new RegExp('\\b'+p.ref+'\\b')));
 const joint=box(-42,15,-8,9,10,28);
 const guide=distances([wires[14]],[cast('4.8 mm 槽',solids[163])]);
 const cable=distances(wires,obstacles,owns,2);
 const allowance=distances(margin,obstacles,(w,p)=>owns(w,p)||p.id===163&&w.id===150,2);
 const shared=distances([cast('J1-1',margin[7].body.subtract(joint))],[margin[8]],()=>false,5);
 const each=distances(wires,wires,(a,b)=>a.id>=b.id,5);
 const marginPair=distances(margin,margin,(a,b)=>a.id>=b.id||a.id===143&&b.id===144,5);
 const shell=margin.map(p=>118-Math.max(...p.body.getMesh().vertProperties.reduce((out,x,j,arr)=>{
   if(j%3===0)out.push(Math.hypot(x,arr[j+1],arr[j+2]));return out;
 },[])));
 assert(Math.min(...shell)>1.2);
 assert.equal(guide.length,1);
 return {nominal:audit(cable,'cable'),plus1:audit(allowance,'cable +1'),guide:audit(guide,'slot',.29),
   pair:audit(each,'pair'),pair_plus1:audit(marginPair,'pair+1'),outside_pair_block:audit(shared,'joint'),
   shell_mm:r(Math.min(...shell))};
}
function repairs(){
 const main=[...fitBoards.filter(p=>p.n===1),rest.find(p=>p.id===7)];
 const amp=[...fitBoards.filter(p=>p.n===3&&!looseNew.includes(p)),rest.find(p=>p.id===162)];
 const moving=inner.filter(q=>q.n===4||[131,132].includes(q.id));
 const engine=inner.filter(q=>!parked.includes(q.id)&&!moving.includes(q));
 const service4=service(moving,engine,mast.path).map((v,i)=>audit(v,'PCB4 extraction',i===0?0:1));
 const service1=service([core],engine.filter(p=>p!==core),mast.core).map(v=>audit(v,'core removal',.6));
 const z=service(main,[rev[0],rev[1],...looseNew,...amp],[[0,0,22],[0,0,0]])[0];
 const y=service(amp,[rev[0],rev[1],...main],[[32,0,0],[0,0,0]])[0];
 const driver=[],blocked=[];
 for(const [i,k]of yz.entries()){
   const bolt=looseNew[6*i+3],nut=looseNew[6*i+5];
   const sweep=cast(nut.name+' 插入',M.hull([nut.body,nut.body.translate([-10,0,0])]));
   const tool=cast('底脚上内六角',cyl(anchor,k,-29.1,52,2.95));
   const socket=merge(bore(anchor,k,-88,38.01,8.5),ann(anchor,k,-50,11.45,8.5,6.5));
   const lower=cast('底脚下套筒',socket);
   assert(Math.abs(socket.intersect(looseNew[6*i+2].body).volume())<.0005);
   const front=cast('板前内六角',axial(cyl(0,0,0,35,4),31.0931,k,-23.5));
   const before=[...rev.slice(0,2),...amp,...looseNew.filter(v=>v!==bolt&&v!==nut)];
   driver.push({
     place:audit(distances([sweep],before),'nut placement'),
     bare:audit(distances([tool,lower],before),'bottom tool'),
     front:audit(distances([front],inner.filter(p=>p!==bolt)),'front tool')
   });
   blocked.push(...distances([sweep,tool,lower],inner.filter(p=>!looseNew.includes(p)),()=>false,.1)
    .filter(v=>v[3]>.001));
 }
 assert(blocked.some(q=>q[1]==='PCB1 J104')&&blocked.some(q=>q[1]==='Lower battery tray'));
 return {service4,service1,insertion1:audit(z,'PCB1 lowering'),insertion3:audit(y,'PCB3 slide'),driver,blocked};
}
const fit=footprint(),cables=cableFit(),access=repairs();
const branches=(control?.rows||[]).map((v,i)=>cast(v.name+' · '+v.signal,sync(v.nominal),
 {n:v.n,ref:v.ref,index:i,signal:v.signal,margin:sync(v.margin)}));
const wider=branches.map(v=>({...v,body:v.margin}));
function interlockFit(){
 assert.equal(branches.length,19);
 const lead=(a,b)=>!!b.ref&&(a.ref===b.ref||a.signal==='EN_ECHO'&&b.ref==='J101');
 const own=(a,b)=>(plugs.includes(b)||exits.includes(b))&&lead(a,b);
 const obs=[...rest,...fitBoards,...plugs,...exits];
 const others=wires.filter(q=>q.id!==150);
 const allowance=margin.filter(q=>q.id!==150);
 const slot=rest.find(q=>q.id===163);
 const guide=distances(branches,[slot],()=>false,1);
 // The 4.8 mm exit constrains the array itself. Allow radial excursions
 // elsewhere, never dismiss the rest of the guide or the EC branch.
 const outside=cast('PCB4 托架 · 除线槽局部',slot.body.subtract(box(20.35,-.7,0,8,8,18)));
 const contact=distances(branches,[...obs,...others],own,3);
 const plus=distances(wider,[...obs,...allowance,outside],
   (a,b)=>own(a,b)||b===slot&&a.ref==='J402',2);
 const same=distances(branches,branches,(a,b)=>a.index>=b.index,2);
 const separate=distances(wider,wider,(a,b)=>a.index>=b.index||a.ref===b.ref,2);
 const shell=wider.map(p=>118-Math.max(...p.body.getMesh().vertProperties.reduce((out,x,j,arr)=>{
   if(j%3===0)out.push(Math.hypot(x,arr[j+1],arr[j+2]));return out;
 },[])));
 assert(Math.min(...shell)>2);
 const traps=obstacles=>obstacles.flat().filter(row=>row[3]>.0005).slice(0,5);
 const board=inner.filter(q=>q.n===4||[131,132].includes(q.id));
 const retained=plugs.filter(p=>['J101','J106','J402'].includes(p.ref));
 const attached=[...branches,...retained];
 const keep_board=traps(service(board,attached,mast.path));
 const keep_core=traps(service([core],attached,mast.core));
 assert(guide.length&&contact.length&&same.length&&plus.length&&separate.length);
 return {count:branches.length,modelled:others.length+branches.length,
   pitch:control.pitch,bundle_od:control.bundle_od,slot:control.slot,guide:audit(guide,'guide',.6),
   nominal:audit(contact,'individual',.4),plus1:audit(plus,'individual +1',.1),
   inside:audit(same,'in bundle',.05),different_plus1:audit(separate,'outside +1',.12),
   shell_mm:r(Math.min(...shell)),keep_board,keep_core,
   leads:control.rows.map(({name,signal,far,length,diameter,radius})=>({name,signal,far,length,diameter,radius}))};
}
const details=control?interlockFit():undefined;
function probeFit(){
 const directions=[[0,0],[-1,0],[1,0],[0,-1],[0,1],[0,0]], names=['垂直','后倾','前倾','右倾','左倾','长嘴垂直'];
 const points=Object.entries(boards.PCB1.pads).filter(([k])=>k.startsWith('TPJLC_'));
 assert.equal(points.length,4);
 const result={};
 for(const [k,p]of points){
  const pos=[p.pos[0]-15,p.pos[1],boards.PCB1.board[0]],id=k.slice(6);
  result[id]={net:p.net,at:pos,options:[]};
  for(const [j,[dx,dy]]of directions.entries()){
   const h=j===5?9:5;
   const tool=merge(cyl(0,0,.25,h-.25,.5),cyl(0,0,h,30-h,3)).rotate([-25*dy,25*dx,0]).translate(pos);
   const q=distances([cast(id,tool)],[...inner,...plugs,...margin,...wider],(a,b)=>b.id===7||wires.includes(b),4);
   const free=!q.some(r=>r[3]>.0005);
   const bench=q.filter(r=>r[1].startsWith('PCB1 ')&&!r[1].includes('插线')&&!r[1].includes('to '));
   result[id].options.push({axis:names[j],on_frame:free,board_only:!bench.some(v=>v[3]>.0005),nearest:q[0]});
  }
 }
 return result;
}
const probes=probeFit();

for(const [key,pattern] of Object.entries({
 TP201:'111101',TP202:'010001',TP203:'000000',TP204:'010001'})){
  const axes=probes[key].options;
  assert.equal(axes.map(v=>+v.on_frame).join(''),pattern);
  if(key==='TP203')assert(axes[0].board_only);
}
function blocks(){
 const bits=[];
 for(const q of rev){
   const {min,max}=q.body.boundingBox();
   const part=q.body.translate(min.map(x=>-x)).simplify(.001);
   const file=q.name.replaceAll(' ','-')+'.stl';
   assert.equal(part.decompose().length,1,file);
   const {data,count}=stl(part,file);
   const volume=q.body.volume(),change=Math.abs(part.volume()-volume);
   assert(change<.05,file+' difference '+change);
   if(control)verified('四板装配复核/'+file,sha(data));
   else fs.writeFileSync(path.join(stage,file),data);
   bits.push({file,id:q.id,sha256:sha(data),count,volume_mm3:r(volume),
              at:min.map(r),size:max.map((v,j)=>r(v-min[j]))});
 }
 return bits;
}
const models=blocks();

function view(){
 const objects=[],mapping=[null,
   {J1:12,J101:13,J102:14,J103:15,J104:16,J105:17,J106:18},
   {U200:45,J203:46,R206:228},
   {C401:119,J401:120,J402:121,J403:122,J404:123,J405:124,J406:125},
   {J501:133,J502:134,J503:135}];
 let next=assembled.length;
 function add(item,extra={}){
   const {name,n,ref}=item;
   const id=item.id??next++,g=n?[0,2,3,7,9][n]:assembled[id].g;
   const color=assembled[id]?.color??[.51,.55,.64];
   objects.push({id,name,label:name,g,color,n,ref,...extra,...triangles(item.body)});
 }
 for(const q of rev)add(q);
 add(cast('RT1186 · 38 × 20 × 10 占位',solids[19].translate(coreShift),{id:19}));
 for(const w of wires)if(!control||w.id!==150)add(w);
 for(const w of branches){
   const echo=w.signal==='EN_ECHO';
   const color=echo?[1,.73,.04]:w.ref==='J106'?[.81,.53,.94]:w.ref==='J101'?[.03,.72,.88]:[.32,.78,.47];
   const label=w.name+(echo?' → PCB1 J101-10':'');
   add({...w,id:echo?150:undefined},{kind:'control',color,label,name:label,g:9});
 }
 for(const [i,{modules,solders,screws}] of pcs.entries()){
   for(const q of modules.filter(use)){
     const id=mapping[i+1][q.ref],k=q.ref[0];
     const color={C:[.74,.50,.24],R:[.32,.39,.48],L:[.26,.32,.28],J:[.82,.85,.75],D:[.20,.36,.48]}[k]||[.18,.19,.23];
     add({...q,id},{color,kind:'part'});
   }
   for(const ref of new Set(solders.filter(use).map(p=>p.ref))){
     if(ref==='R206') continue;
     const id=i===1?{J202:225,J203:226,J301:227}[ref]:undefined;
     const q=merge(...solders.filter(p=>p.ref===ref).map(p=>p.body));
     add(cast(headingOf(i)+' '+ref+' · 焊尾占位',q,{n:i+1,ref,id}),{color:[.61,.74,.80],kind:'tail'});
   }
   if(i===1)for(const q of screws)add(q,{kind:'cap'});
 }
 for(const q of looseNew)add(q,{kind:'mount'});
 const connected=['J1','J104','J401','J402','J403','J404','J405','J501','J502','J503'];
 if(control)connected.push('J101','J106');
 for(const q of plugs)if(q.n!==2&&connected.includes(q.ref))add(q,{color:[.6,.69,.84],kind:'plug'});
 assert.equal(new Set(objects.map(q=>q.id)).size,objects.length);
 assert(retired.every(id=>objects.some(p=>p.id===id)));
 const data=JSON.stringify({drive:sha(read(path.join(base,'传动后移试样/后移网格.json'))),objects});
 const file=control?'联锁网格.json':'装配间距网格.json';
 fs.writeFileSync(path.join(stage,file),data);
 return {file,sha256:sha(data),total:next,overlay:objects.length};
}
const envelope=Object.fromEntries(Object.entries(boards).map(([key,b])=>[key,{
 sha256:b.sha256,parts:Object.keys(b.parts).length,heights:Object.groupBy(Object.keys(b.parts),id=>b.parts[id].height)}]));
const report={node_major:parseInt(process.versions.node),version,envelope,fit,cables,access,probes,models,details,viewer:view()};
fs.writeFileSync(path.join(stage,control?'联锁试装报告.json':'四板试装报告.json'),JSON.stringify(report,null,2)+'\n');
console.log(control?'Model C':'Model B',models.map(m=>m.count),'triangles,',report.viewer.total,'meshes,',
  fit.views.reduce((s,v)=>s+v.exit_count,0),'ports,',details?.modelled??wires.length,'lead sweeps');
