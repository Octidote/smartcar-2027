'use strict';
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const page=fs.readFileSync(path.join(__dirname,'../hardware/结构/PCB2倾角试样/侧拍取点.html'),'utf8');
const geom=vm.runInNewContext(page.split('<script id="geometry">')[1].split('</script>')[0]+';geom');
const O=require('../tools/overhead.js')(geom),rad=O.rad;
const near=(x,y,t=1e-7)=>assert(Math.abs(x-y)<=t,[x,y]);
function example(){
  const d=O.example();d.practice=false;d.verified=true;d.source='video, "synthetic"';
  d.run='L1';d.notes='模拟数据';
  return d;
}
module.exports={O,example};
if(require.main===module){
  const ex=O.example(),d=example(),c=O.fit(d),q=O.review(d);
  assert.throws(()=>O.exportsCSV(ex));
  near(q.yaw,Math.PI/2);near(q.left,-34.0764971059);
  near(q.separation,30.6936492);near(q.peak,0);near(q.tracking,6.96165326);
  for(const [i,p] of q.rows.entries()){
    const a=Math.PI*i/30;
    near(p.body,a);near(p.head,a-7*rad*Math.sin(2*a));
    near(p.x,405+21.703687453*(1-Math.cos(a)));
    near(p.y,350-21.703687453*Math.sin(a));
  }
  near(O.wrap(358*rad),-2*rad);
  for(const p of [-20,0,10,19.5])for(const k of [-.75,0,.6,1])for(const t of [-90,90,120]){
    const both=[0,1].map(a=>O.pivot(t*rad,p*rad,k,a,10*rad));
    near(both[0].left,0);near(both[1].drag,0);near(both[0].pitchError,-20.943951024);
    near(both[0].halfDiff,both[0].apparentArm*t*rad);
    near(both[1].halfDiff,both[1].apparentArm*t*rad);
  }
  near(O.pivot(Math.PI/2,0,0,0).drag,32.98865375);
  near(O.pivot(Math.PI/2,0,0,1).left,-34.09207253);
  for(const p of [{verified:false},{condition:'crossing'},{run:'=cmd'},{source:''},
    {frames:d.frames.slice(0,2)},{source:'+34'},{cal:{...d.cal,timeErr:'50'}},{condition:'bogus'},
    {cal:{...d.cal,ex:'888'}},{cal:{...d.cal,D:'211'}},{cal:{...d.cal,bodyL:'122'}},{cal:{...d.cal,ax:'foo'}},
    {duration:0},{unknown:'bad'},{practice:0},{file:0},{file:'a\nb'},{width:-2},{refTime:null}]){
    assert.throws(()=>O.exportsCSV({...d,...p}));
  }
  const r=d.frames[0].rim;
  assert.throws(()=>O.centre(c,r.slice(0,6)));
  assert.throws(()=>O.centre(c,r.slice(0,24)));
  assert.throws(()=>O.centre(c,r.map(()=>r[0])));
  assert.throws(()=>O.centre(c,[[r[0][0]+11,r[0][1]],...r.slice(1)]));
  for(const frames of [[...d.frames,d.frames.at(-1)],[d.frames[2],d.frames[1]],
    [{...d.frames[0],marks:[]}],[{...d.frames[0],rim:[[.1,NaN],...r.slice(1)]}]]){
    assert.throws(()=>O.validate({...d,frames}));
  }
  const a=O.frame(c,d.frames[0]),b=O.frame(c,d.frames[1]);
  for(const k of ['body','head'])assert.throws(()=>O.between(a,{...b,[k]:-179*rad},c));
  const csv=O.exportsCSV(d);
  assert.equal(csv.video.trim().split('\n').length,17);
  assert(/"video, ""synthetic"""/.test(csv.head));
  if(process.argv[2]==='--fixture')console.log(JSON.stringify({csv,rows:q.rows,cal:c,raw:d,kin:
    [-16,0,10].flatMap(p=>[-.32,0,.6].flatMap(k=>[0,.5,1].flatMap(a=>[-1.4,.83].map(t=>O.pivot(t,p*rad,k,a)))))}));
  else console.log('Overhead motion, tangent geometry, yaw, margins and input checks passed');
}
