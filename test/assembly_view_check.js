'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {createHash}=require('node:crypto');
const A=require('../tools/assembly_view.js');
const root=path.join(__dirname,'../hardware/结构/');
const model=fs.readFileSync(root+'四板扩边装配-240mm-2mm.glb'),html=fs.readFileSync(root+'装配透视.html','utf8');
const payload=html.match(/id="binary">([A-Za-z0-9+/=]+)</)[1];
assert.equal(Buffer.compare(model,Buffer.from(payload,'base64')),0);
assert(html.includes(createHash('sha256').update(model).digest('hex')));
assert(!/\b(?:fetch|XMLHttpRequest|WebSocket)\s*\(/.test(html));
const parts=A.decode(Uint8Array.from(model).buffer);
assert.equal(parts.length,180);
const eps=(a,b,tol=1e-4)=>assert(Math.abs(a-b)<tol,[a,b]);
const vector=(a,b)=>{assert.equal(a.length,b.length);a.forEach((x,i)=>eps(x,b[i]))};
for(const [key,[,id]] of Object.entries(A.presets)){
  for(const shell of ['cut','clear','none']){
    const seen=parts.filter(p=>A.active(p,key,shell,false));
    assert(seen.some(p=>p.id===id),key);
    assert(!seen.some(p=>p.id===46));
    assert.equal(seen.filter(p=>p.shell).length,shell==='none'?0:2);
    assert(A.bounds(seen).dim.every(v=>Number.isFinite(v)&&v>0));
    if(key==='all')assert.equal(seen.length,shell==='none'?175:177);
    if(key==='body')assert(!seen.some(p=>p.g===3));
    if(key==='contact')assert.equal(seen.filter(p=>!p.shell).length,6);
  }
}
const size=id=>A.minus(parts[id].hi,parts[id].lo);
vector(size(7),[61.9998,39.0002,1.6062]);
vector(size(43),[75.9604,75.9604,1.6062]);
vector(size(162),[1.5862,63.5,40]);
vector(A.bounds([parts[131],parts[132]]).dim,[46,29,1.6]);
for(let i=0;i<8;++i){
  const [x,y,z]=parts[48+i*2].center;
  eps(Math.atan2(y,x)-i*Math.PI/4, i>4?-2*Math.PI:0,.002);
  eps(z,146.9062);
}
const top=A.frame(-Math.PI/2,Math.PI/2,[0,0,0],1);
vector(top.project([12,3,4]),[12,-3,4]);
for(let n=0;n<100;++n){
  const cam=A.frame(n*.511,Math.sin(n)*Math.PI/2,[7,-3,n],n*.07+.01);
  const pt=[3*n,200-n,-6*n];
  vector(cam.point(...cam.project(pt)),pt);
  vector(A.cross(cam.right,cam.up),cam.out);
}
const pick=(i,x,y)=>A.hit([parts[i]],top,x,-y);
assert.equal(pick(43,36.83,0),null);
assert.equal(pick(43,120,0),null);
vector(pick(43,10,0).point,[10,0,146.4062]);
eps(A.mag(A.minus(pick(43,10,0).point,pick(43,-10,0).point)),20);
assert.equal(pick(63,0,0),null);
vector(A.hit([parts[63]],top,0,0,true).point,[0,0,120]);
console.log('Embedded model, 12 views, four board volumes, 8 window axes, 100 transforms and surface picking OK');

const data=JSON.parse(fs.readFileSync(root+'固定头横梁试样/试装网格.json','utf8'));
assert.deepEqual(JSON.parse(html.match(/id="trialGeom">([^<]+)</)[1]),data);
assert.equal(data.baseSHA256,createHash('sha256').update(model).digest('hex'));
assert.deepEqual(data.path,[[0,0,0],[0,0,18],[11,0,18],[11,36,18],[11,36,180]]);
const orders=['original','straight','half'];
for(const key of orders){
  const trial=A.trial(parts,data,key);
  if(key==='original'){assert.equal(trial,parts);continue}
  assert.equal(trial.length,233);
  assert.equal(trial.filter(p=>A.active(p,'all','cut',false)).length,230);
  for(const [i,p] of trial.entries()){
    assert.equal(i,p.id);
    assert(p.pos.every(Number.isFinite)&&p.indices.every(v=>v<p.pos.length/3));
    assert(p.label&&p.group&&p.indices.length%3===0);
  }
  const selected=k=>trial.filter(p=>A.active(p,k,'none',false)).map(p=>p.id);
  assert(selected('tape').includes(199)&&!selected('tape').includes(43));
  assert(selected('caster').includes(208)&&selected('caster').includes(209));
  assert(selected('mast').includes(20)&&selected('magnet').includes(68));
  assert(selected('underside').includes(228)&&!selected('underside').includes(67));
  assert(selected('head').includes(67)&&!selected('body').includes(225));
  assert(selected('body').includes(163)&&!selected('magnet').includes(199));
  const yaw=data[key].yaw*Math.PI/180;
  for(let i=0;i<8;++i){
    const [x,y,z]=parts[48+i*2].center;
    vector(trial[48+i*2].center,[x*Math.cos(yaw)-y*Math.sin(yaw),x*Math.sin(yaw)+y*Math.cos(yaw),z]);
  }
  for(const id of [7,162,132,131])vector(trial[id].center,parts[id].center);
  for(const [j,d] of data.core.entries()){
    const moving=A.trial(parts,data,key,j,'core');
    vector(A.minus(moving[19].center,trial[19].center),d);
    for(const id of [141,142,163,170,179])assert(selected('core').includes(id));
    for(const id of [43,131,132,134,148,149,150,151])assert(!selected('core').includes(id));
  }
  for(const [j,d] of data.path.entries()){
    const moving=A.trial(parts,data,key,j);
    for(const id of A.span(131,135))vector(A.minus(moving[id].center,trial[id].center),d);
    for(const id of [68,163,170,179])vector(moving[id].center,trial[id].center);
    for(const id of [43,63,64,65,66,148,149,150,151,164,165,169,171,176,178])assert(!selected('service').includes(id));
    for(const id of [141,163,166,170,179])assert(selected('service').includes(id));
  }
}
console.log('Two separate fixed-angle trials, 233 meshes each, board underside and twelve extraction poses OK.');

const faced=JSON.parse(html.match(/id="flatGeom">([^<]+)<\/script>/)[1]);
assert.deepEqual(faced,JSON.parse(fs.readFileSync(root+'小磁座试样/方片网格.json')));
for(const k of ['straight','half']){
  const trial=A.trial(parts,data,k,null,'service',faced);
  assert.equal(trial.length,241);
  const items=trial.filter(p=>A.active(p,'small','none'));
  assert.equal(items.length,14);
  assert.deepEqual(items.map(q=>q.id),[69,70,71,72,73,74,...A.span(233,240)]);
  for(const [a,b] of [[70,73],[71,74]]){
    vector(A.minus(trial[a].center,trial[b].center),[0,0,10]);
    eps(trial[a].lo[2]-trial[b].hi[2],8);
  }
  eps(A.mag(A.minus(trial[71].center,trial[70].center)),25);
  for(const id of A.span(233,240)){
    for(const key of ['magnet','mast','all'])assert(A.active(trial[id],key,'cut',false));
    assert.equal(A.active(trial[id],'head','none'),id<237);
    assert.equal(A.active(trial[id],'body','none'),id>=237);
  }
}
console.log('Small dummy mount, 241 meshes: both orientations and spacing confirmed.');

const moved=JSON.parse(html.match(/id="driveGeom">([^<]+)<\/script>/)[1]);
assert.deepEqual(moved,JSON.parse(fs.readFileSync(root+'传动后移试样/后移网格.json')));
const report=JSON.parse(fs.readFileSync(root+'传动后移试样/后移复核.json','utf8'));
for(const [name,hash] of Object.entries(report.sha256)){
  assert.equal(createHash('sha256').update(fs.readFileSync(root+'传动后移试样/'+name)).digest('hex'),hash);
}
for(const k of ['straight','half'])for(const pos of ['rear','center']){
  const q=A.trial(parts,data,k,null,'service',faced,moved,pos);
  assert.equal(q.length,281);
  assert.equal(q.filter(p=>A.active(p,'all','cut',false)).length,278);
  assert.equal(q.filter(p=>A.active(p,'small','none')).length,14);
  assert.equal(q.filter(p=>A.active(p,'fitdrive','none')).length,18);
  assert.equal(q.filter(p=>p.id>=241).length,40);
  assert.equal(q.filter(p=>A.active(p,'axle','none')).length,9);
  assert.equal(q.filter(p=>A.active(p,'rearCaster','none')).length,19);
  assert(q.every((p,i)=>i===p.id&&p.label&&p.group&&p.name&&p.pos.every(Number.isFinite)&&
    p.indices.every(v=>v<p.pos.length/3)));
  eps(q[77].center[0],pos==='rear'?-18.75:-11.75);
  for(const [a,b] of [[80,87],[81,88],[82,89],[83,90],[84,91],[152,156],[155,159]]){
    vector([q[a].center[0],-q[a].center[1],q[a].center[2]],q[b].center);
  }
  eps(A.mag(A.minus(q[83].center,q[84].center)),41.98069);
  for(const a of [0,2,108,24,29,34]){
    const fixed=A.trial(parts,data,k,null,'service',faced);
    vector(q[a].center,fixed[a].center);
  }
  assert.throws(()=>A.trial(parts,data,k,null,'service',faced,moved,'front'));
}
const mass=JSON.parse(fs.readFileSync(root+'小磁座试样/估重明细.json','utf8'));
assert.deepEqual(JSON.parse(JSON.stringify(require('../tools/estimate_mast_mass.js').report())),mass);
assert.equal(mass.scenarios.length,8);
for(const row of mass.scenarios){
  for(const [k,sel] of [['head',t=>t.head],['inner',t=>!t.head],['total',()=>true]]){
    const list=row.parts.filter(sel);
    eps(list.reduce((n,t)=>n+t.grams,0),row[k].grams,.001);
    for(const t of [0,1,2])eps(list.reduce((n,q)=>n+q.grams*q.at[t],0),row[k].moment_g_mm[t],.001);
  }
}
console.log('Centred and rear mass positions, six contacts, new plate, drive symmetry and 8 mass ledgers OK.');

const rev=JSON.parse(html.match(/id="revisionGeom">([^<]+)<\/script>/)[1]);
const audit=JSON.parse(fs.readFileSync(root+'四板装配复核/四板试装报告.json','utf8'));
const bScene=(step=null,mode='service')=>A.trial(parts,data,'straight',step,mode,faced,moved,'rear',rev);
const fitB=bScene();
assert.equal(fitB.length,audit.viewer.total);
assert.equal(fitB.length,546);
assert.throws(()=>A.trial(parts,data,'half',null,'service',faced,moved,'rear',rev));
assert.throws(()=>A.trial(parts,data,'straight',null,'service',faced,moved,'center',rev));
fitB.forEach((p,i)=>assert(p.id===i&&p.indices.every(n=>n*3<p.pos.length)&&p.pos.every(Number.isFinite)));
for(const [k,b] of Object.entries(audit.envelope)){
  const items=fitB.filter(p=>A.active(p,'p'+k[3],'none',false)&&p.kind==='part');
  assert.equal(items.length,b.parts-(k==='PCB2'?10:0));
  assert(items.every(p=>p.n===+k[3]));
  assert.equal(new Set(items.map(p=>p.ref)).size,items.length);
}
assert(A.active(fitB[46],'head','none',false)&&fitB[46].ref==='J203');
assert(!fitB.some(p=>p.n===2&&['J201','J1'].includes(p.ref)));
assert(fitB.filter(p=>A.active(p,'drive','none')).every(p=>p.id<281));
for(const [mode,points] of [['core',data.core],['service',data.path]]){
  for(const [step,d] of points.entries()){
    const scene=bScene(step,mode);
    for(const p of scene.filter(v=>A.active(v,mode,'none'))){
      const moving=mode==='core'?p.id===19:(p.n===4||[131,132].includes(p.id));
      vector(A.minus(p.center,fitB[p.id].center),moving?d:[0,0,0]);
      assert(!(mode==='core'&&p.n===4));
      assert(!(p.kind==='plug'&&(p.ref==='J402'||p.n===4)));
    }
  }
}
for(const row of audit.models){
  const data=fs.readFileSync(root+'四板装配复核/'+row.file);
  assert.equal(createHash('sha256').update(data).digest('hex'),row.sha256);
  assert.equal(data.length,84+50*row.count);
  vector(A.minus(fitB[row.id].hi,fitB[row.id].lo),row.size);
}
vector(fitB[19].center,[-14.25,.05,-21.3969]);
assert.equal(audit.probes.TP203.options.filter(p=>p.on_frame).length,0);
console.log('Board B: 546 meshes, 3 STLs, 12 extraction poses, camera replaced and blocked probe OK.');

const cMesh=JSON.parse(fs.readFileSync(root+'四板装配复核/联锁网格.json','utf8'));
const cFit=JSON.parse(fs.readFileSync(root+'四板装配复核/联锁试装报告.json','utf8'));
const cScene=(step=null,op='service')=>A.trial(parts,data,'straight',step,op,faced,moved,'rear',cMesh);
const fitC=cScene();
assert.equal(fitC.length,cFit.viewer.total);
assert.equal(fitC.length,584);
fitC.forEach((p,i)=>assert(p.id===i&&p.indices.every(n=>n*3<p.pos.length)&&p.pos.every(Number.isFinite)));
assert.deepEqual(cFit.models,audit.models);
assert.deepEqual(cFit.details.leads.filter(q=>q.signal==='EN_ECHO').map(q=>[q.name,q.far]),[['PCB3 J402-7','PCB1 J101-10']]);
assert(cFit.details.leads.every(p=>p.name!==p.far));
assert(fitC[150].name.includes('EN_ECHO')&&fitC[150].name.includes('J101-10'));
for(const key of ['p1','p3','echo','body'])assert(A.active(fitC[150],key,'none'));
assert.equal(fitC.filter(p=>A.active(p,'echo','none')&&p.kind==='control').length,19);
for(const [n,ref]of [[1,'U107'],[3,'U408'],[3,'U409']]){
  assert(fitC.some(p=>p.n===n&&p.ref===ref));
  assert(!fitB.some(p=>p.n===n&&p.ref===ref));
}
for(const [mode,points]of [['core',data.core],['service',data.path]]){
  for(const [j,d]of points.entries()){
    const movedC=cScene(j,mode);
    for(const p of movedC.filter(v=>A.active(v,mode,'none'))){
      vector(A.minus(p.center,fitC[p.id].center),(mode==='core'?p.id===19:p.n===4||[131,132].includes(p.id))?d:[0,0,0]);
      assert(p.kind!=='control'&&!(p.kind==='plug'&&['J101','J106','J402'].includes(p.ref)));
    }
  }
}
for(const key of ['keep_board','keep_core'])assert(cFit.details[key].some(row=>row[1].includes('EN_ECHO')&&row[3]>1));
assert(cFit.details.inside[0][2]>.07&&cFit.details.guide[0][2]>.7);
console.log('C: 584 meshes, EC routing, unplugged service views and two failed attached extractions OK.');
