'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const L=require('../tools/lamp_path.js');
const dir=path.resolve(__dirname,'../hardware/结构');
const src=fs.readFileSync(path.join(dir,'PCB2倾角试样/侧拍取点.html'),'utf8');
const geom=vm.runInNewContext(src.split('<script id="geometry">')[1].split('</script>')[0]+'\ngeom');
const model=JSON.parse(fs.readFileSync(path.join(dir,'小磁座试样/磁力与轮压估算.json'),'utf8'));
const t=L(geom,require('../tools/pcb2_gap.js'),require('../tools/head_balance.js'),model);
const mass={...require('./head_balance_check.js').synthetic(),shell:'430',drag:'.075'};
function synthetic(){
  // Only a unit-test fixture. Does not represent an actual measurement.
  const d=JSON.parse(JSON.stringify(t.demo()));
  d.practice=false;d.confirmed=true;d.file='synthetic.webm';
  d.slots.forEach((q,i)=>q.name='合成-组,"'+(i+1)+'"');
  const gap={schema:'pcb2-gap-v1',setup:d.tag,basis:'synthetic',err:'.6',verified:true,
    rows:d.slots.map(({name},i)=>({ref:name,mode:'lost',lock:'225',loss:'210',on:[53,180,142][i].toString(),
      off:[42,173,120][i].toString()})).reverse()};
  return {d,gap};
}
module.exports={synthetic,t,mass};
if(require.main===module){
  const e=t.demo(),ed=t.review(e);
  assert.equal(ed.practice,true);assert(!ed.power_approved);
  assert.throws(()=>t.compareLoad(ed,mass));assert.throws(()=>t.exportsCSV(e,ed));
  const {d,gap}=synthetic(),r=t.review(d),link=t.compareGap(d,r,gap),power=t.compareLoad(r,mass);
  assert.equal(r.tracks.length,3);assert.equal(r.tracks[0].points.length,45);
  assert.equal(r.report.trials[0].energy_samples.length,45);
  assert(r.grade>12&&r.grade<18);
  assert(r.tracks[0].rise[0]<15&&r.tracks[0].rise[1]>15);
  assert.match(link[0].when,/后才/);assert.match(link[1].when,/前灯/);
  assert.match(link[2].when,/重合/);assert(link[2].xMin<0&&link[2].xMax<0);
  assert(Math.abs(link[0].xMin+53.6)<1e-7&&Math.abs(link[0].xMax+41.4)<1e-7);
  assert(power.result[1].row.req.torque>power.result[0].row.req.torque);
  assert(power.result[1].energy[0].work>power.result[0].energy[0].work);
  assert.throws(()=>t.compareLoad(r,{...mass,inside:'520'}));
  assert.throws(()=>t.compareLoad(r,{...mass,tag:' '}));
  assert.throws(()=>t.compareLoad(r,{...mass,checks:mass.checks.map(()=>false)}));
  assert(t.compareLoad(r,mass).ready);
  assert(!t.compareLoad(r,{...mass,touch:mass.touch.map(()=>['','free'])}).ready);
  for(const edit of [
    s=>s.refMs=1000,s=>s.ref.pop(),s=>s.ref[1][0]=50,s=>s.ref[4][0]+=5,s=>s.duration=1000,s=>s.tag='\n',
    s=>s.dimensions[0]='-170',s=>s.errors[0]='-1',s=>s.refMs=null,s=>s.v=5,
    s=>s.slots[1].name=s.slots[0].name,s=>s.slots[1].points=s.slots[0].points,
    s=>s.slots[0].points.splice(0,15),s=>s.slots[0].points.splice(5,1),
    s=>s.slots[2].points[2][1]=44,s=>s.slots[2].points.at(-1)[2]+=10,
    s=>s.slots[0].points.forEach(q=>q[2]=310),s=>s.confirmed=false,
    s=>s.slots[0].points[2][0]=0,
  ]){
    const copy=structuredClone(d);edit(copy);assert.throws(()=>t.review(copy),undefined,String(edit));
  }
  for(const edit of [
    s=>s.rows[0].ref='other',s=>s.setup='other',s=>s.rows[1].on='-600',
    s=>s.rows[0].lock='490',s=>s.rows[0].mode='failed',s=>s.verified=false,
  ]){
    const copy=structuredClone(gap);edit(copy);assert.throws(()=>t.compareGap(d,r,copy));
  }
  const copy=structuredClone(d);copy.slots[2].name='  +1';assert.throws(()=>t.exportsCSV(copy,t.review(copy)));
  if(process.argv.includes('--fixture'))console.log(JSON.stringify({csv:t.exportsCSV(d,r),path:r.report,power}));
  else console.log('Three 45-point paths, optical event coordinates, equivalent loads, malformed and mixed captures OK');
}
