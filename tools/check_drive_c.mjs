/* Nominal 14° drive, explicit C wiring and a swept 4 mm shaft. Millimetres. */
import fs from 'node:fs';
import path from 'node:path';
import assert from 'node:assert/strict';
import {fileURLToPath, pathToFileURL} from 'node:url';
import {createHash} from 'node:crypto';
import {stl,triangles} from './mesh_export.mjs';
import A from './assembly_view.js';
import {dualSpacer} from './dual_spacer.mjs';
import {reflectorTrial} from './reflector_c.mjs';

const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const cadRoot=path.resolve(process.env.MANIFOLD_DIR || path.join(root,'tmp/motor-cad/node_modules/manifold-3d'));
const {default:load}=await import(pathToFileURL(path.join(cadRoot,'manifold.js')).href);
const cad=await load();
cad.setup();
const {Manifold:M,Mesh}=cad;
const inputs={};
function file(name){
  const bytes=fs.readFileSync(path.join(root,'hardware/结构',name));
  inputs[name]=createHash('sha256').update(bytes).digest('hex');
  return name.endsWith('json')?JSON.parse(bytes):bytes;
}
const glb=file('四板扩边装配-240mm-2mm.glb');
const source=A.decode(glb.buffer.slice(glb.byteOffset,glb.byteOffset+glb.byteLength));
const mast=file('固定头横梁试样/试装网格.json');
const flat=file('小磁座试样/方片网格.json');
const drive=file('传动后移试样/后移网格.json');
const revision=file('四板装配复核/联锁网格.json');
const model=file('小磁座试样/磁力与轮压估算.json');
const parts=A.trial(source,mast,'straight',null,'service',flat,drive,'rear',revision);
const side=(vector,s)=>[vector[0],vector[1]*s,vector[2]];
const project=(p,axis)=>Array.from({length:p.pos.length/3},(_,i)=>A.dot(axis,Array.from(p.pos.slice(i*3,i*3+3))));
const range=(p,axis)=>{const a=project(p,axis);return [Math.min(...a),Math.max(...a)]};

const solid=({pos,indices})=>new M(new Mesh({numProp:3,vertProperties:new Float32Array(pos),
                                            triVerts:new Uint32Array(indices)}));
const round=n=>+n.toFixed(4);
const fix=(v,places=5)=>v.map(n=>+n.toFixed(places));
const boundaries=parts.map(p=>A.bounds([p]));
const cache=new Map();
function obstacle(i){
  if(!cache.has(i))cache.set(i,solid(parts[i]));
  return cache.get(i);
}
function scan(shape,ignore,limit){
  const bbox=shape.boundingBox();
  const found=[];
  for(const p of parts){
    if(p.shell||ignore.includes(p.id))continue;
    const {lo,hi}=boundaries[p.id];
    if(lo.some((x,i)=>x>bbox.max[i]+limit||hi[i]<bbox.min[i]-limit))continue;
    const other=obstacle(p.id);
    const mm=shape.minGap(other,limit);
    if(mm<limit)found.push({id:p.id,part:p.name,gap_mm:round(mm),overlap_mm3:mm<=1e-5?round(shape.intersect(other).volume()):0});
  }
  return found.sort((a,b)=>a.gap_mm-b.gap_mm||a.id-b.id);
}
function report(s){
  const drive=s===1?80:87,rod=drive+2;
  const p=parts[rod],axis=A.norm(side(model.drive.axis.shaft,s));
  const [lo,hi]=range(p,axis),motor=range(parts[drive],axis);
  assert.match(p.name,/4 mm gearbox shaft$/);
  assert(Math.abs(hi-lo-10)<.001 && Math.abs(hi-motor[0])<.001 && Math.abs(motor[1]-motor[0]-61)<.001);
  // 16T flanges have a 0.05 mm asymmetric hub. Remove their axial offset.
  const belt=A.minus(parts[drive+3].center,parts[drive+4].center);
  const u=A.norm(A.minus(belt,A.mul(axis,A.dot(belt,axis))));
  assert(Math.abs(A.dot(u,axis))<.0001);
  const face=A.plus(p.center,A.mul(axis,5));
  const shaft=(length,radial)=>{
    const pos=Array.from(p.pos);
    for(let i=0;i<pos.length;i+=3){
      const local=A.minus(pos.slice(i,i+3),face);
      const d=A.dot(local,axis),r=A.minus(local,A.mul(axis,d));
      const x=A.plus(face,A.plus(A.mul(axis,d*length/10),A.mul(r,(1+radial/2)/Math.cos(Math.PI/40))));
      pos.splice(i,3,...x);
    }
    return solid({pos,indices:p.indices});
  };
  const rows=[];
  for(const length of [10,12,12.38]){
    for(const tolerance of [0,.2]){
      const piece=shaft(length+tolerance,tolerance);
      const swept=M.hull([piece.translate(A.mul(u,-.65)),piece.translate(A.mul(u,.65))]);
      const near=scan(swept,[drive,rod,drive+3],12);
      rows.push({length,tolerance,volume_mm3:round(swept.volume()),near:near.slice(0,4)});
    }
  }
  const v=A.cross(axis,u);
  const transformed=item=>item.transform([...u,0,...v,0,...axis,0,...face,1]);
  const sweep=item=>M.hull([item.translate(A.mul(u,-.65)),item.translate(A.mul(u,.65))]);
  // Drawing 7.png. The gearbox-face datum, not the shaft tip, is x=0.
  const pilots=[0,.05,.10].map(error=>{
    const radius=(3.5+error)/Math.cos(Math.PI/80),height=2.38+error;
    const pilot=sweep(transformed(M.cylinder(height,radius,radius,80).translate([0,0,-height])));
    const close=scan(pilot,[drive,rod],3);
    const axial=close.find(v=>v.id===drive+3).gap_mm;
    const radial=close.find(v=>v.id===(s===1?152:156)).gap_mm;
    return {error,radial,axial,axialWithPulleyTolerance:round(axial-error)};
  });
  function shell(item){
    const mesh=triangles(item);
    return round(model.drive.inner-Math.max(...Array.from({length:mesh.pos.length/3},
      (_,i)=>A.mag(mesh.pos.slice(3*i,3*i+3)))));
  }
  // Rotor centre to connector shown perpendicular to the mounting-hole line.
  // The hypothetical 9 mm cable-exit segment is clearance only, not a routed bend.
  const exits=[1,-1].map(sign=>{
    const plug=sweep(transformed(M.cube([12,14,8],true).translate([sign*14,0,52])));
    const exit=sweep(transformed(M.cube([9,14,8],true).translate([sign*24.5,0,52])));
    return {sign,plugShell:shell(plug),exitShell:shell(exit),
      nearby:scan(M.union([plug,exit]),[drive,drive+1],8).slice(0,4)};
  });
  return {side:s,axis:fix(axis),face:fix(face),station:fix(u),rows,pilots,exits};
}
const sides=[1,-1].map(report);

assert.equal(drive.angle,14);
assert.equal(revision.drive,inputs['传动后移试样/后移网格.json']);
assert.equal(drive.base,inputs['四板扩边装配-240mm-2mm.glb']);
assert.equal(drive.flat,inputs['小磁座试样/方片网格.json']);
assert.equal(drive.mast,inputs['固定头横梁试样/试装网格.json']);
assert.equal(parts.length,584);
const ledger=file('小磁座试样/估重明细.json');
const listing=ledger.scenarios[5];
assert(listing.station==='rear' && listing.angle===14 && listing.mount==='straight' && listing.small);
const byId=id=>listing.parts.find(p=>p.id===id);
const changed=revision.objects.filter(q=>q.id<=280&&byId(q.id)?.grams).map(q=>q.id).sort((a,b)=>a-b);
// 45 in the original ledger is a combined head MCU+radio allowance. Keep its
// lumped 9 g; its id now denotes U200 alone and cannot locate the radio.
assert.deepEqual(changed,[6,19,45,161,165]);
function massProperties(id){return properties(parts[id],id,obstacle(id));}
function properties(p,id,model){
  const points=[];
  for(let i=0;i<p.pos.length;i+=3)points.push(Array.from(p.pos.slice(i,i+3)));
  let volume=0,m=[0,0,0];
  for(let i=0;i<p.indices.length;i+=3){
    const [a,b,c]=Array.from(p.indices.slice(i,i+3),j=>points[j]);
    const v=A.dot(a,A.cross(b,c))/6;
    volume+=v;
    m=A.plus(m,A.mul(A.plus(A.plus(a,b),c),v/4));
  }
  assert(volume>0 && Math.abs(volume-model.volume())<.001);
  return {id,part:p.name,mm3:round(volume),at:fix(A.mul(m,1/volume))};
}
const revised=[6,19,161,165].map(id=>{
  const was=byId(id),q=massProperties(id);
  return {...q,grams:id===19?was.grams:round(q.mm3*ledger.density_g_cm3.plastic/1000),
          old:{grams:was.grams,at:was.at}};
});
const groups={feed:[138,139,141,142,146,147],
              logic:[140,143,144,145,148,149,151],control:[150,...A.span(281,298)]};
const wires=Object.entries(groups).flatMap(([group,ids])=>ids.map(id=>{
  // 136/137 are battery pigtails. Treat them as part of the weighed battery.
  // C 150 is the new EC lead; never reuse B's combined J402 allowance.
  const count=({138:2,145:4,146:2,147:2,148:4,149:4,151:9})[id]||1;
  return {...massProperties(id),group,count};
}));
assert.equal(wires.length,32);
assert.equal(new Set(wires.map(w=>w.id)).size,32);
assert.equal(wires.filter(w=>w.part.includes('J402')).length,9);
const base={rear:listing.inner,center:ledger.scenarios[4].inner,head:listing.head,
            motors:[byId(80),byId(87)],battery:byId(4),unknownParts:listing.unknown.length};
const reportData={inputs,version:JSON.parse(fs.readFileSync(path.join(cadRoot,'package.json'))).version,
  scope:'C 直装、方片、后档，替换 3 个支架和核心板占位。保留外头 9 g 合并占位。所有质量均为试算。',base,revised,wires,sides};
assert.equal(reportData.version,'3.5.5');

// Symmetric rack. A ribbed cap uses the original tie path over a 23 mm stack.
// Print the continuous flat face on the bed. Flip the part onto the steel.
// The steel is an inspection dummy; neither tie strength nor impact resistance
// can be established from a mesh gap.
const box=(x,y,z,a,b,c)=>M.cube([a,b,c],true).translate([x,y,z]);
const folder=path.join(root,'hardware/结构/传动后移试样');
const rear=-18.75, floor=-96.3;
const fit=[];
assert.deepEqual(fix(boundaries[77].dim),[24,22,23]);
assert.deepEqual(fix(boundaries[77].center,3),[rear,0,-84.8]);
const strapX=[-14.2,-9.3];
const ties=strapX.map(x=>M.union([
  box(x,0,-99,2.5,24.5,1),box(x,0,-72.8,2.5,24.5,1),
  box(x,-11.75,-85.9,2.5,1,27.2),box(x,11.75,-85.9,2.5,1,27.2),box(x,0,-71.8,4.5,5,3)
]));
const mountedTies=M.union(ties);
const tieGaps=scan(mountedTies,[77],4);
assert(!tieGaps.some(v=>v.overlap_mm3>.001));
// Keep every C object fixed apart from moving the existing 24 x 22 x 23
// test block and putting spacer 1 back against the rear wall. No new parts.
const centerMoves=[[77,7],[78,-24.2]];
assert.equal(drive.variants.center.shift,0);
assert.deepEqual(drive.variants.rear.moves,[24.2,0]);
const midStock=obstacle(77).translate([7,0,0]);
const midSpacer=obstacle(78).translate([-24.2,0,0]);
const midSet=M.union([midStock,midSpacer]);
const centerFull={
  moves:centerMoves,steel_spacer_gap_mm:round(midStock.minGap(midSpacer,1)),
  tie_gap_mm:round(midStock.minGap(mountedTies,1)),
  tie_overlap_mm3:round(midSet.intersect(mountedTies).volume()),
  stock:scan(midStock,[77,78],5),spacer:scan(midSpacer,[77,78],5)
};
assert(centerFull.steel_spacer_gap_mm>=.099 && !centerFull.tie_overlap_mm3);
assert(centerFull.tie_gap_mm===0);
assert(![...centerFull.stock,...centerFull.spacer].some(q=>q.overlap_mm3>.001));
reportData.centerFull=centerFull;
function publish(name,data){
  const target=path.join(folder,name);
  if(process.argv.includes('--check')){
    assert(fs.readFileSync(target).equals(Buffer.from(data)),'Regenerate '+name);
  }else fs.writeFileSync(target,data);
}
for(const h of [16,18,20]){
  const tall=23-h;
  const ribs=[-10.6,-4,4.55,9.45];
  const cap=M.union([box(0,0,.6,23.6,21.6,1.2),
    ...ribs.map(x=>box(x,0,tall/2,1.8,21.6,tall)),
    ...[-9.9,9.9].map(y=>box(0,y,tall/2,22.8,1.8,tall))]);
  // Flip about X so that the same X alignment is maintained.
  const placed=cap.rotate([180,0,0]).translate([rear,0,floor+23]);
  const dummy=box(rear,0,floor+h/2,24,22,h);
  const stack=M.union([dummy,placed]);
  const gap=scan(stack,[77],3);
  const tips=scan(placed,[77],3);
  const installed=placed.boundingBox();
  assert.equal(round(installed.min[2]),floor+h);
  assert.equal(round(installed.max[2]),floor+23);
  for(const t of ties){
    assert(t.intersect(stack).volume()<1e-6&&t.minGap(placed,1)<.0001);
  }
  assert(!gap.some(v=>v.overlap_mm3>.001));
  assert(placed.intersect(dummy).volume()<1e-6 && placed.minGap(dummy,.1)<.0001);
  const mesh=triangles(placed);
  const measured=properties(mesh,'rear cap',placed);
  const name='后档'+h+'mm钢片用试配垫.stl';
  const {data,count}=stl(cap,name);
  publish(name,data);
  fit.push({name,h,tall,steel:round(h*24*22*.00785),grams:round(cap.volume()*.00127),at:measured.at,
            faces:count,sha256:createHash('sha256').update(data).digest('hex'),gaps:gap,capGaps:tips});
}
dualSpacer({M,box,scan,obstacle,ties,strapX,midSpacer,properties,round,fit,inputs,version:reportData.version,publish});
const battery=[0,-1,-2,-3,-4].map(dx=>({dx,nearest:scan(obstacle(4).translate([dx,0,0]),[4,5],4).slice(0,3)}));
const locationIds={rearKit:[126,127,129,130],beltKit:[83,84,85,86,90,91,92,93],plugs:A.span(572,583)};
const groupsAt=Object.fromEntries(Object.entries(locationIds).map(([key,ids])=>
  [key,{ids,at:fix(A.mul(ids.reduce((a,i)=>A.plus(a,parts[i].center),[0,0,0]),1/ids.length))}]));
reportData.battery=battery;
reportData.ties=tieGaps;
const strip=reflectorTrial({inputs,version:reportData.version,parts,box,obstacle,scan,M,ties:mountedTies,
  midStock,midSpacer,round});
publish('反光片试放.json',JSON.stringify(strip,null,2)+'\n');
reportData.fits=fit;
reportData.groupsAt=groupsAt;
publish('C版轴端与线束.json',JSON.stringify(reportData,null,2)+'\n');
console.log('C fixture',parts.length,'objects,',wires.length,'wire groups, minimum shaft gap in mm',
            sides.map(side=>Math.min(...side.rows.map(q=>q.near[0].gap_mm))));
console.log('Filler trials for hand fit only',fit.map(q=>[q.h,q.grams,q.at]));
