/* Pololu #950. Measure drill and head room on a local copy of 0J1637.
 * No network use. The third-party solid and external library are not distributed.
 * node tools/check_caster_step.cjs <STEP> <occt-import-js directory> [--write] */
'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),{createHash}=require('node:crypto');
const out=path.resolve(__dirname,'../hardware/结构/固定头横梁试样/滚珠座复核.json');
const input=fs.readFileSync(process.argv[2]);
const stepSHA256=createHash('sha256').update(input).digest('hex');
assert.equal(stepSHA256,'859916355cb72f3a018573e6979bdb4892d103816774da0d846ffe501fe42fd8');
const lib=path.resolve(process.argv[3]);
assert.equal(JSON.parse(fs.readFileSync(path.join(lib,'package.json'))).version,'0.0.23');
const mm=x=>+x.toFixed(6);
const sum=(a,b,t)=>a.map((p,i)=>p+t*(b[i]-p));
function clip(poly,z,sign){
  const result=[];
  for(const [i,a] of poly.entries()){
    const b=poly[(i+1)%poly.length];
    const hit=p=>(p[2]-z)*sign>=0;
    if(hit(a))result.push(a);
    if(hit(a)!==hit(b))result.push(sum(a,b,(z-a[2])/(b[2]-a[2])));
  }
  return result;
}
// Project each triangle clipped to the specified axial interval. Include
// edge minima and triangles containing the screw axis, not just vertices.
function radius(polygon,x){
  if(!polygon.length)return Infinity;
  let r=Infinity,lo=Infinity,hi=-Infinity;
  for(let j=0;j<polygon.length;j++){
    const a=polygon[j],b=polygon[(j+1)%polygon.length];
    const dx=b[0]-a[0],dy=b[1]-a[1],u=a[0]-x,v=a[1];
    const t=Math.max(0,Math.min(1,-(u*dx+v*dy)/(dx*dx+dy*dy||1)));
    r=Math.min(r,Math.hypot(u+t*dx,v+t*dy));
    const det=u*dy-v*dx;
    lo=Math.min(lo,det);hi=Math.max(hi,det);
  }
  return lo>0||hi<0?0:r;
}
function measure(mesh){
  const xyz=mesh.attributes.position.array,ii=mesh.index.array;
  const vertices=Array.from({length:xyz.length/3},(_,i)=>xyz.slice(i*3,i*3+3));
  const faces=Array.from({length:ii.length/3},(_,i)=>ii.slice(3*i,3*i+3).map(k=>vertices[k]));
  const box=[0,1,2].map(i=>[Math.min(...vertices.map(p=>p[i])),Math.max(...vertices.map(p=>p[i]))].map(mm));
  // Local Z+ points from flange to ball. Exclude the flange face only
  // from the seating contact at z=0. No fastener is allowed to cross it.
  function room(x,a,b){
    let r=Infinity;
    for(const t of faces){
      if(t.every(p=>p[2]<a)||t.every(p=>p[2]>b))continue;
      const p=clip(clip(t,a,1),b,-1);
      r=Math.min(r,radius(p,x));
    }
    return mm(r);
  }
  const limits=[];
  for(const x of [-6.75,-6.731,6.731,6.75]){
    const bore=room(x,-1.52,-.01),base=room(x,.00001,2);
    const tube=room(x,.00001,5),lift=room(x,5,7);
    const line=room(x,2,10);
    // Worst distance from this reference (not symmetric play about that axis).
    const shift=mm(1.143+Math.abs(Math.abs(x)-6.731)-1);
    const results={x,bore,base,tube,lift,line,shift,
      flush38:mm(base-1.9),flush30:mm(base-1.5),tube30:mm(tube-1.5),lift38:mm(lift-1.9),
      driver2:mm(line-1),worstTube:mm(tube-1.5-shift),worstLift:mm(lift-1.9-shift)};
    assert(bore>1.12&&bore<1.144&&results.flush38<-.1&&results.worstTube>.11&&results.worstLift>.075);
    limits.push(results);
  }
  return {triangles:faces.length,box,limits};
}
(async()=>{
  const oc=await require(lib)();
  const results=[];
  for(const [linearDeflection,angularDeflection] of [[.008,.14],[.002,.08]]){
    const read=oc.ReadStepFile(input,{linearUnit:'millimeter',linearDeflectionType:'absolute_value',
      linearDeflection,angularDeflection});
    assert(read.success&&read.meshes.length===1);
    results.push({linearDeflection,angularDeflection,...measure(read.meshes[0])});
  }
  const [coarse,fine]=results;
  const changes=coarse.limits.flatMap((a,i)=>['base','bore','tube','lift','line'].map(k=>
    Math.abs(a[k]-fine.limits[i][k])));
  const spread=mm(Math.max(...changes));
  assert(spread<.01);
  const s=26/120,c=Math.sqrt(1-s*s);
  const ballTop=fine.box[2][1],mount=mm(ballTop-fine.box[2][0]);
  assert(Math.abs(mount-10.1)<.04);
  const nutFace=134.8/c+3.1-120;
  const dimensions={actualCADHeight:mount,resetToDrawing:mm(10.1-mount),
    nominalShoulder:mm(ballTop+10.1-mount),nutFace:mm(nutFace),grip:mm(nutFace-ballTop),
    suppliedLength:mm(25.4*7/16),nutHeight:1.6,smallThreadBeyond:mm(ballTop+16-nutFace-1.6),
    tubeThreadBeyond:mm(ballTop+20-5-nutFace-1.6),
    shellLowerBound:mm(Math.hypot(120+ballTop-5-2,6.731-1.9)-120)};
  const report={source:'https://www.pololu.com/file/0J1637/pololu-ball-caster-with-0-375in-ball.step',
    stepSHA256,occtImportJS:'0.0.23',units:'mm',results,spread,dimensions};
  const data=JSON.stringify(report,null,2)+'\n';
  if(process.argv.includes('--write'))fs.writeFileSync(out,data);
  assert.equal(fs.readFileSync(out,'utf8').replace(/\r/g,''),data);
  console.log('Two tessellations, maximum radial difference',spread,'mm',fine.limits.at(-1),dimensions);
})().catch(error=>{console.error(error);process.exitCode=1});
