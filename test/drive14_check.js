'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const D=require('../tools/drive14.js'),B=require('../tools/head_balance.js');
const M=JSON.parse(fs.readFileSync(path.join(__dirname,'../hardware/结构/小磁座试样/磁力与轮压估算.json'),'utf8'));
const {synthetic}=require('./head_balance_check.js');
const near=(x,y,t=1e-7)=>assert(Math.abs(x-y)<t,[x,y]);
function fixture(){
  const d=D.blank(),b=synthetic();
  b.shell='432';b.drag='6.2';
  Object.assign(d,{balance:b,forceError:'.003',normalError:'.003',gripError:'.004',
    notes:'合成夹具，不代替测量',tag:'<b>不作为 HTML</b>'});
  d.roll=d.roll.map((_,i)=>[.016+i*.002,.019+i*.003,.015+i*.003,.036+i*.001].map(x=>x.toFixed(3)));
  d.roll[3][2]='.052';
  d.grip=d.grip.map((_,i)=>{
    const n=(Math.floor(i/3)%2?3.1:.39)+.02*(i%3);
    return [n,n*(.39-i/500)].map(x=>x.toFixed(4));
  });
  d.checks.fill(true);return d;
}
module.exports={fixture};
if(require.main===module){
  const p=D.nominal(M),d=fixture(),m=D.sample(d,M),g=D.grips(d),r=D.rolling(d);
  const c=D.cap(p,M,80),c0=D.cap(p,M,0),c1=D.cap(p,M,-80);
  near(c.lift,10.3522789);near(c.pitch,242.787371857);
  near(c.roll,-163.5710813);near(c0.torque,c.torque);
  near(c1.roll,-c.roll);near(c1.lift,c.lift);near(c1.pitch,c.pitch);
  near(c0.lift,15);near(D.height(c,c.X),0);near(D.height(c,0),c.lift);
  near(c0.aligned,214.8507163);near(c0.mu,.211854319);near(c0.speed[2].gear,218.5936762);
  for(const e of [c.edge,150,-150,160]){
    const q=D.cap(p,M,e);assert(!q.active);assert.equal(q.lift+q.torque+q.mu,0);
  }
  for(let e=-143;e<=143;e+=.25){
    const q=D.cap(p,M,e);near(q.torque,c0.torque);near(q.X*q.X+e*e,c.edge*c.edge);
    assert(q.lift>0);
  }
  for(const bad of [NaN,'80',Infinity,null,303])assert.throws(()=>D.cap(p,M,bad));
  const empty=D.blank();assert(D.valid(empty));assert.throws(()=>D.sample(empty,M));
  const csv=D.csv(d);
  assert.deepEqual(D.readRoll(csv),d.roll);
  const reversed=csv.trim().split('\r\n');assert.deepEqual(D.readRoll([reversed[0],...reversed.slice(1).reverse()].join('\n')),d.roll);
  const src=fs.readFileSync(path.join(__dirname,'实验记录/过缝牵引配对_空表.csv'),'utf8');
  assert.deepEqual(D.readRoll(src),empty.roll);
  for(const bad of [csv.slice(1),csv.replace('left,2','left,1'),csv.replace('left,1','left,01'),csv.replace('left,1','bad,2'),
    csv.replace('left,1','left,4'),csv.replace('0.016','=2'),csv.replace('0.016','-1'),csv.replace('0.016','1e3'),csv+'\nextra'])
    assert.throws(()=>D.readRoll(bad));
  for(const bad of [{tag:1},{roll:null},{grip:[[]]},{normalError:0},{balance:{...d.balance,weigh:[]}},
    {schema:'x'},{x:1},{roll:[[null,'','',''],...d.roll.slice(1)]}])assert(!D.valid({...d,...bad}));
  for(const key of ['normalError','gripError','forceError']){
    for(const x of ['0','','-1','0.2s','Infinity']){
      const o={...d,[key]:x};assert.throws(()=>key==='forceError'?D.rolling(o):D.grips(o));
    }
  }
  for(const [cell,v] of [[0,['.003','.2']],[3,['.23','.5']],[5,['.43','.1']],[6,['.5','.004']],[10,['2','']],[10,['2','4N']]]){
    const b=structuredClone(d);b.grip[cell]=v;assert.throws(()=>D.grips(b));
  }
  near(g.range[0].lo,.433);near(g.range[1].hi,3.097);near(g.range[1].mu,(Number(d.grip[20][1])-.004)/.433);
  near(m.shell,432);near(m.head.g,80);assert.equal(m.warnings.length,0);
  assert.equal(r.worst.i,1);assert.equal(r.worst.j,1);assert.equal(r.worst.k,0);near(r.worst.force,.055);
  near(r.peaks[0].top.force,.046);near(r.peaks[0].rows[0].delta,.004);near(r.peaks[0].rows[0].least,-.003);
  const free=D.compare(p,M,1,0),rev=D.compare(p,M,-1,0);
  for(const z of free){
    const motion=B.demand(p.inside,p.head,M.drive,p.shell,z.a);
    near(z.loaded.req.torque,motion.torque);
    const twin=rev.find(q=>q.a===-z.a);
    if(twin)assert.deepEqual(twin.loaded.results,z.loaded.results);
  }
  near(free.find(q=>q.a===.2).mu,.235,.001);
  assert(free.find(q=>q.a===.4).reasons.includes('驱动轮卸载'));
  assert(free.find(q=>q.a===-.2).reasons.includes('后珠卸载'));
  const f=D.compare(m,M,1,.046,g),z=D.compare(m,M,-1,.055,g);
  near(z[0].loaded.req.torque,-.055*120);
  assert(z[1].loaded.req.torque<z[1].freeline.req.torque);
  assert(f[1].margin>0);assert.equal(f[1].reasons.length,0);
  const weak=structuredClone(g);weak.range[0].mu=.001;
  assert(D.compare(m,M,1,.046,weak)[1].reasons.includes('起滑余量不足'));
  weak.range[0].hi=1;assert(D.compare(m,M,1,.046,weak)[1].reasons.includes('超出实测轮压'));
  if(process.argv[2]==='--fixture')console.log(JSON.stringify({csv,r,profile:p,caps:[0,40,-80,100,120,143].map(e=>D.cap(p,M,e)),f,z}));
  else console.log('14 degree flat drive, grip, rolling resistance, cap and input checks passed');
}
