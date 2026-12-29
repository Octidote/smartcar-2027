// Full-size nominal fasteners on the 14 degree unpowered drivetrain.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {createHash} from 'node:crypto';
import A from './assembly_view.js';
const [, , input, library] = process.argv;
const base=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'../hardware/结构');
const read=fs.readFileSync;
const sha=x=>createHash('sha256').update(x).digest('hex');
const scene=JSON.parse(read(input));
const {frame,geometry,pitch,angle}=scene;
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
const glb=verified('四板扩边装配-240mm-2mm.glb',scene.base);
const source=A.decode(glb.buffer.slice(glb.byteOffset,glb.byteOffset+glb.byteLength));
const mast=JSON.parse(verified('固定头横梁试样/试装网格.json',scene.mast));
const small=JSON.parse(verified('小磁座试样/方片网格.json',scene.flat));
const assembled=A.trial(source,mast,'straight',null,'service',small);
assert.equal(assembled.length,241);
const r=n=>+n.toFixed(5);
const body=({pos,indices})=>new M(new Mesh({numProp:3,vertProperties:new Float32Array(pos),
                                          triVerts:new Uint32Array(indices)}));
const triangles=({vertices,faces})=>({pos:vertices.flat(),
  indices:faces.flatMap(f=>f.slice(1,-1).flatMap((v,i)=>[f[0],v,f[i+2]]))});
const solids=assembled.map(body);
const objects=[];
for(const [key,item] of Object.entries(scene.parts)){
  const id=+key;
  assert.equal(item.name,source[id].name);
  const geom=triangles(item);
  solids[id]=body(geom);
  objects.push({id,...geom,origin:item.origin,grams:item.grams});
}
function flatten(solid){
  const mesh=solid.getMesh(),pos=[],indices=[],d=new Map();
  const merged=new Map(Array.from(mesh.mergeFromVert,(key,i)=>[key,mesh.mergeToVert[i]]));
  for(let k of mesh.triVerts){
    while(merged.has(k))k=merged.get(k);
    if(!d.has(k)){
      d.set(k,pos.length/3);
      pos.push(...mesh.vertProperties.slice(k*mesh.numProp,k*mesh.numProp+3));
    }
    indices.push(d.get(k));
  }
  return {pos,indices};
}
const maxPack=body(triangles(scene.max_pack));
const face=(side,part)=>{
  const left=part.transform([...frame.u,0,...frame.v,0,...frame.w,0,...frame.origin,1]);
  return side===1?left:left.mirror([0,1,0]);
};
const cyl=(x,y,a,b,d,n=48)=>M.cylinder(b-a,d/2,d/2,n).translate([x,y,a]);
const nut=(x,y,a)=>cyl(x,y,a,a+2.4,11/Math.sqrt(3),6).subtract(cyl(x,y,a-.5,a+3,3.04));
const insert=(x,y,a)=>cyl(x,y,a,a+3.5,3.98).subtract(cyl(x,y,a-.5,a+4,3.04));
const taper=(x,y,start,length)=>M.union([
  M.cylinder(1.3,2.8,1.5,48).translate([x,y,start]),
  cyl(x,y,start+1.29,start+length,3)]);
const button=(x,y,z,l)=>M.union([cyl(x,y,z,z+1.65,5.7),cyl(x,y,z-l,z+.01,3)]);
const additions=[],shorts=[];
function add(name,solid,allow=[],metal='steel'){
  const id=solids.length;
  assert(solid.status()==='NoError'&&solid.decompose().length===1&&solid.volume()>.5,name);
  solids.push(solid);
  const color=metal==='steel'?[.69,.72,.79]:[.88,.58,.18];
  const grams=r(solid.volume()*(metal==='steel'?.00785:.0085));
  objects.push({id,g:10,name,label:name,color,grams,...flatten(solid)});
  additions.push({name,id,allow});
  return id;
}
const sensitive=[];
for(const k of [1,-1]){
  const prefix=k===1?'左':'右',mul=k===1?0:1;
  const side=152+4*mul,yoke=side+3,drive=80+7*mul;
  const mount=part=>face(k,part);
  const plate=solids[side];
  for(const sign of [-1,1]){
    const label=prefix+(sign<0?'后':'前');
    // Plane 16.5 + 0.45 = 16.95.  90 degree seat, 6.50 mm mouth.
    const motor=(du=0)=>mount(taper(pitch+du,sign*8.5,16.95,5));
    const i=add(label+'电机沉头 M3×5',motor(),[drive]);
    // Motor and screw slide together. Pulley, clamping edge and belt
    // must still clear at both ends of the slot.
    const path=M.union([
      M.hull([-.65,.65].map(d=>mount(M.cylinder(1.3,2.8,1.5,48)
        .translate([pitch+d,sign*8.5,16.95])))),
      M.hull([-.65,.65].map(d=>mount(cyl(pitch+d,sign*8.5,18.24,21.95,3))))
    ]);
    sensitive.push({title:label+'电机螺钉全程',shape:path,skip:[drive,i],plate:side});
    // Countersunk screws with 5.6 mm diameter are recessed .65 in
    // the bearing and tray seats (6.90 mm mouth).  Sweep shaft clearance.
    const bolt=mount(taper(0,10*sign,17.15,20));
    add(label+'轴承 M3×20',bolt);
    add(label+'轴承螺母',mount(nut(0,10*sign,33.5)));
  }
  for(const [j,[u,v]] of geometry.earSlots.entries()){
    const label=prefix+'耳'+(j+1);
    add(label+'低头 M3×6',mount(button(u,v,19,6)));
    add(label+'嵌件',mount(insert(u,v,13)) ,[],'brass');
    const x=geometry.trayHoles[j],y=11*k;
    add(prefix+'底'+(j+1)+'沉头 M3×6',taper(x,-y,65.95,6).rotate([180,0,0]));
    add(prefix+'底'+(j+1)+'嵌件',insert(x,y,-72.8),[],'brass');
  }
}
for(const [i,x] of [-34.3,10.5].entries()){
  add((i?'前':'后')+'配重槽 M3×10',button(x,0,-67.1,10));
  add((i?'前':'后')+'配重槽捕获螺母',nut(0,0,-76.75).rotate([0,0,30]).translate([x,0,0]));
}
// Match the supplier STEP check on the inner caster as well. Same
// thickness datum as the head, flipped to face the *inside* of the shell.
const caster=JSON.parse(read(path.join(base,'固定头横梁试样/滚珠座复核.json')));
const datum=caster.dimensions.nominalShoulder;
const rearAngle=Math.asin(52/118)*180/Math.PI;
const pose=p=>p.rotate([0,rearAngle,0]);
const spin=(x,y,z,d,f)=>M.cube([d,f,z[1]-z[0]],true).translate([x,y,(z[0]+z[1])/2]);
const origin=-118,seat=origin+datum;
const axis=[-6.75,6.75];
const ramp=pose(spin(0,0,[seat,origin+10.1],12.065,19.05)
  .subtract(M.union(axis.map(y=>cyl(0,y*6.731/6.75,seat-1,seat+3,2.286))))
  .subtract(cyl(0,0,seat-1,origin+10.2,6.5)));
const cup=pose(M.difference([cyl(0,0,origin+1.5,seat,12.065),
  cyl(0,0,origin+1.4,seat+.1,9.725),
  ...axis.flatMap(y=>[cyl(0,y*6.731/6.75,origin+1,seat+.1,3.53),
    cyl(0,y*6.731/6.75,origin+1,seat-4.97,4.2)])]));
function replace(id,v,name,grams){
  assert(v.status()==='NoError'&&v.volume()>0,name);
  const prior=assembled[id];
  solids[id]=v;
  objects.push({id,g:prior.g,name,label:name,color:prior.color,grams,...flatten(v)});
}
replace(109,ramp,'后滚珠法兰孔示意',.25);
replace(110,cup,'后滚珠杯口示意',0);
const rearSockets=[];
for(const [i,y] of axis.entries()){
  const offset=102+3*i;
  const head=pose(cyl(0,y,seat-7,seat-5,3.8));
  const stem=pose(cyl(0,y,seat-5,seat+9,2)); // M2 x 14, 5 mm standoff
  const m2=pose(cyl(0,y,origin+13.6,origin+15.2,8/Math.sqrt(3),6)
    .subtract(cyl(0,y,origin+13.5,origin+16,2.06)));
  const title='后滚珠 '+(i?'B':'A');
  for(const [j,[s,text]] of [[head,'螺钉头'],[stem,'螺杆'],[m2,'螺母']].entries()){
    replace(offset+j,s,title+text,r(s.volume()*.00785));

  }
  const tube=pose(cyl(0,y,seat-5,seat,3).subtract(cyl(0,y,seat-6,seat+1,2.2)));
  add(title+'套管',tube);
  const driver=pose(cyl(0,y,origin+13.61,origin+50,5.3));
  rearSockets.push(driver);
}
const spacers=[];
for(const k of [1,-1]){
  const side=k===1?'左':'右';
  for(const [name,a,b] of [['带轮侧隔套',16.25,19.025],['内圈隔套',24.025,26.075],['轴环侧隔套',31.075,34.3]]){
    const tube=face(k,cyl(0,0,a,b,6).subtract(cyl(0,0,a-1,b+1,4.1)));
    spacers.push({k,name,from:a,to:b,id:add(side+name,tube)});
  }
}
const expected=new Set(objects.map(q=>q.id));
const label=i=>i===4?'最大电池':objects.find(t=>t.id===i)?.name||assembled[i].name;
function near(a,b,name,tol=.0005){
  const l=a.boundingBox(),h=b.boundingBox();
  if(l.min.some((v,i)=>v>h.max[i]+6||l.max[i]<h.min[i]-6))return 6;
  const gap=a.minGap(b,6);
  assert(Number.isFinite(gap),name);
  if(gap<.0002){
    const volume=Math.abs(a.intersect(b).volume());
    if(volume>tol)shorts.push([name,r(volume)]);
  }
  return gap;
}
const clearances={},roll=[];
for(const [i,b] of solids.entries()){
  assert(b.status()==='NoError'&&b.volume()>0,label(i));
  if(i>=241||i>=102&&i<=107||i===109||i===110){
    const item=additions[i-241]||{name:label(i),allow:[]};
    const nearList=[];
    for(const [j,t] of solids.entries()){
      if(i===j||item.allow.includes(j)||assembled[j]?.shell||assembled[j]?.g===3)continue;
      const distance=near(b,j===4?maxPack:t,item.name+' / '+label(j));
      if(distance<2)nearList.push([label(j),r(distance)]);
    }
    clearances[item.name]=nearList;
  }
  if(expected.has(i)&&i!==0&&i!==2){
    const mesh=objects.find(q=>q.id===i);
    let max=0;
    for(let j=0;j<mesh.pos.length;j+=3)max=Math.max(max,Math.hypot(...mesh.pos.slice(j,j+3)));
    roll.push([label(i),r(118-max)]);
  }
}
const casterReach=118-Math.hypot(118-datum+7,6.75+1.9);
const protrusion=14-5-(10.1-datum)-3.5-1.6;
const sweptTools=axis.map(y=>pose(cyl(0,y,origin-50,seat-6.99,2.16)));
for(const [i,t] of sweptTools.entries())for(const j of [94,108,109,110])near(t,solids[j],'driver '+i+' / '+label(j));
assert(casterReach>.9&&protrusion>.3);
const socketClearances=rearSockets.map(s=>r(s.minGap(solids[94],5)));
assert(socketClearances.every(g=>g>.009));
console.log('rear clearance to 5.3 socket',socketClearances,rearSockets.map(s=>s.intersect(solids[94]).volume()));
const radialStack=[0,.5,1,1.5].map(shim=>{
  const heads=[solids[102],solids[105]].map(s=>s.translate([0,0,1-shim]));
  const distances=heads.map(s=>{
    const data=flatten(s);
    return r(118-Math.max(...Array.from({length:data.pos.length/3},(_,i)=>A.mag(A.vertex(data,i)))));
  });
  return {shim,gap:Math.min(...distances)};
});
const rear={casterReach,protrusion,source:caster.stepSHA256,socketClearances,radialStack};
console.log('Rear caster head clearance (screw only)',radialStack);
const sweeps=[];
for(const item of sensitive){
  const obstacles=[];
  for(const [i,q] of solids.entries()){
    if(item.skip.includes(i)||assembled[i]?.shell||assembled[i]?.g===3)continue;
    const gap=near(item.shape,i===4?maxPack:q,item.title+' / '+label(i));
    if(gap<2)obstacles.push([label(i),r(gap)]);
  }
  sweeps.push({title:item.title,close:obstacles});
}
const oldHit=button(0,0,0,6).rotate([180,0,0]).translate([pitch,8.5,16.5]);
const oldFlange=cyl(pitch,0,7.85,16.25,15.05).subtract(cyl(pitch,0,7.8,16.5,4));
const collision=r(oldHit.intersect(oldFlange).volume());
assert(collision>1);
console.log('Test-case protruding head intersection mm3:',collision,'; conflicts',shorts.length,shorts.slice(0,10));
console.log(sweeps[0],Object.entries(clearances).slice(-3),roll.sort((a,b)=>a[1]-b[1]).slice(0,2));
assert(!shorts.length&&roll[0][1]>=1.2);
// The upper assembly was verified separately. Check all changed parts
// against straight and half mast variants, including the service sweeps.
const parked=[131,132,133,134,135,148,149,150,151,164,165,169,171,176,178];
const box=(x,y,z,a,b,c)=>M.cube([a,b,c],true).translate([x,y,z]);
const tail=[[0,0,20.4],[-8,10,9.9],[-8,-10,9.9]].map(([x,y,w])=>box(x,y,-2.2,w,2.4,1.8));
const loose=[...solids.slice(131,136),...tail],core=[box(-15,.6,-22.2969,38.5,20.5,10.5)];
const fit={};
const tilted=A.trial(source,mast,'half',null,'service',small);
const tiltedSupport=[68,72,73,74,75,...A.span(180,197)].map(j=>body(tilted[j]));
function gapAgainst(i,s,name){
  const gap=near(solids[i],s,label(i)+' / '+name);
  if(gap<6)fit[name]=Math.min(fit[name]??6,r(gap));
}
for(const i of expected){
  for(const j of [20,21,22,23,68,163,...A.span(180,197),...A.span(229,232)])
    gapAgainst(i,solids[j],label(j));
  for(const q of tiltedSupport)gapAgainst(i,q,'half mount');
  for(const q of tail)gapAgainst(i,q,'PCB4 solder tails');
  if(parked.includes(i))continue;
  for(const [path,items,caption] of [[mast.core,core,'core'],[mast.path,loose,'PCB4']]){
    for(let j=1;j<path.length;j++)for(const x of items)
      gapAgainst(i,M.hull([x.translate(path[j-1]),x.translate(path[j])]),caption+' '+j);
  }
}
const variants={};
for(const [setup,shift] of [['rear',-7],['center',0],['front',7]]){
  const stock=solids[77].translate([shift,0,0]);
  const moves=shift===0?[0,0]:shift<0?[24.2,0]:[0,-24.2];
  const combo=[stock,...moves.map((dx,k)=>solids[78+k].translate([dx,0,0]))];
  let limiting=['',6];
  for(const i of expected)for(const p of combo){
    const gap=near(solids[i],p,setup+' / '+label(i));
    if(gap<limiting[1])limiting=[label(i),r(gap)];
  }
  variants[setup]={shift,moves,limiting,allowFull:limiting[1]>=.6};
}
assert(variants.rear.allowFull&&variants.center.allowFull&&!variants.front.allowFull);
assert(Object.values(fit).every(v=>v>=1.2));
assert(!shorts.length,JSON.stringify(shorts.slice(0,4)));
const folder=path.dirname(input);
const save=(name,data,pretty=0)=>fs.writeFileSync(path.join(folder,name),JSON.stringify(data,null,pretty)+'\n','utf8');
save('后移网格.json',{angle,objects,base:scene.base,mast:scene.mast,flat:scene.flat,variants});
save('audit.json',{angle,version,clearances,sweeps,collision,roll,fit,variants,spacers,rear},2);
