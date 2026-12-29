/* Provisional mass ledger for the 240 mm four-board GLB, excluding the shell.
 * Replace placeholder dimensions and densities with scale readings before use. */
'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {createHash}=require('node:crypto'),A=require('./assembly_view.js');
const dir=path.resolve(__dirname,'../hardware/结构'),folder=path.join(dir,'小磁座试样');
const source=fs.readFileSync(path.join(dir,'四板扩边装配-240mm-2mm.glb'));
const meta=JSON.parse(source.subarray(20,20+source.readUInt32LE(12)).toString('utf8'));
const base=A.decode(source.buffer.slice(source.byteOffset,source.byteOffset+source.byteLength));
const hash=x=>createHash('sha256').update(x).digest('hex');
const fixture=fs.readFileSync(path.join(dir,'固定头横梁试样/试装网格.json'));
const view=JSON.parse(fixture);
const raw=fs.readFileSync(path.join(folder,'方片网格.json')),flat=JSON.parse(raw);
assert.equal(flat.reference,hash(fixture));assert.equal(view.baseSHA256,hash(source));
const driveData=fs.readFileSync(path.join(dir,'传动后移试样/后移网格.json')),drive=JSON.parse(driveData);
assert.equal(drive.flat,hash(raw));assert.equal(drive.mast,hash(fixture));
const round=n=>+n.toFixed(6),vector=a=>a.map(round);
const density={plastic:1.27,tube:2.7,fastener:7.85,insert:8.5,soft:1.,strap:1.,pcb:1.85};
const bar=i=>[70,71,73,74].includes(i);

function props(q){
  const anchor=q.center;
  let v=0,m=[0,0,0];
  for(let j=0;j<q.indices.length;j+=3){
    const [a,b,c]=[0,1,2].map(t=>A.minus(A.vertex(q,q.indices[j+t]),anchor));
    const volume=A.dot(a,A.cross(b,c))/6;
    v+=volume;m=A.plus(m,A.mul(A.plus(A.plus(a,b),c),volume/4));
  }
  assert(v>0&&Number.isFinite(v),q.name);
  return {center:A.plus(anchor,A.mul(m,1/v)),volume:v};
}
function basis(q,small){
  const i=q.id;
  if(i>=241)return q.name.includes('嵌件')?'insert':'fastener';
  if(Object.hasOwn(q,'grams')&&i>=102&&i<=107)return 'fastener';
  if(Object.hasOwn(q,'grams'))return 'moved';
  if(i===46||i===77)return 'excluded'; // no camera and no extra steel in baseline
  if(i===131)return 'pcb'; // main rectangle was zero in the original GLB
  if(i===132)return 'tab'; // keep the original tab estimate but relocate to its physical centre
  if(small&&bar(i))return 'sample';
  if([20,22,67,68,163].includes(i)||small&&[69,72,234,236,238,240].includes(i))return 'plastic';
  if(i===21||i===23)return 'tube';
  if([204,233,235,237,239].includes(i))return 'soft';
  if([198,199,205,206].includes(i))return 'strap';
  if(i>=180&&i<=224||i>=229&&i<=232)return 'fastener';
  if(i>=225&&i<=228)return 'envelope';
  return 'original';
}
function ledger(key,small,station=null){
  const trial=A.trial(base,view,key,null,'service',small?flat:null,station?drive:null,station);
  return trial.filter(q=>!q.shell).map(q=>{
    const tag=basis(q,small),i=q.id;
    let grams=0,pos=q.origin;
    if(tag==='moved'){
      grams=q.grams;
      if(i===109||i===110)pos=base[i].origin;
    }
    if(tag==='original'||tag==='tab')grams=meta.nodes[i].extras.mass_estimate_g;
    const useVolume=Object.hasOwn(density,tag)||tag==='sample'||tag==='tab';
    let volume=null;
    if(useVolume){
      const solid=props(q);
      volume=solid.volume;pos=solid.center;
      if(tag==='sample')grams=1.52;
      else if(tag!=='tab')grams=solid.volume*density[tag]/1000;
    }
    assert(Number.isFinite(grams)&&grams>=0);
    return {id:i,part:q.name,head:q.g===3,basis:tag,grams:round(grams),at:vector(pos),
          volume:volume===null?null:round(volume)};
  });
}
function summary(rows){
  const grams=rows.reduce((m,t)=>m+t.grams,0);
  const moment=rows.reduce((a,q)=>A.plus(a,A.mul(q.at,q.grams)),[0,0,0]);
  return {grams:round(grams),cg_mm:vector(A.mul(moment,1/grams)),moment_g_mm:vector(moment)};
}
function report(){
  const scenarios=[];
  const mounts=['straight','half'];
  const layouts=[...mounts.flatMap(m=>[[m,false,null],[m,true,null]]),
    ...mounts.flatMap(m=>[[m,true,'center'],[m,true,'rear']])];
  for(const [mount,small,station] of layouts){
    const parts=ledger(mount,small,station);
    const inner=summary(parts.filter(q=>!q.head)),head=summary(parts.filter(q=>q.head));
    const total=summary(parts);
    const unknown=parts.filter(q=>q.grams===0&&['original','moved'].includes(q.basis)).map(q=>q.id);
    scenarios.push({mount,small,angle:station?drive.angle:26,station:station||"center",inner,head,total,unknown,parts});
  }
  const legacy=summary(base.filter(q=>!q.shell&&q.g!==3).map(p=>({
    at:p.origin,grams:meta.nodes[p.id].extras.mass_estimate_g})));
  return {notice:'模型估算。未称量，不含外壳、相机、附加配重。零质量包络未逐项给出，不能作为实测质量。',source:hash(source),
          fixture:hash(fixture),smallMesh:hash(raw),drive:hash(driveData),density_g_cm3:density,legacy,scenarios};
}
if(require.main===module){
  const r=report(),file=path.join(folder,'估重明细.json');
  const bytes=Buffer.from(JSON.stringify(r,null,1)+'\n','utf8');
  if(process.argv.includes('--write'))fs.writeFileSync(file,bytes);
  assert(bytes.equals(fs.readFileSync(file)));
  for(const s of r.scenarios)console.log(s.mount,s.angle,s.station,s.small,s.inner.grams,s.head.grams,s.total.cg_mm,s.total.moment_g_mm);
}
module.exports={props,ledger,summary,report};
