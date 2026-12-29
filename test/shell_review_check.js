'use strict';
const assert=require('node:assert/strict');
const Shell=require('../tools/shell_review.js'),model=require('../hardware/结构/球壳间隙基线.json');
const check=d=>Shell.review(d,model);
const change=(d,k,v)=>Object.assign(structuredClone(d),{[k]:v});
const filled=()=>{
  const d=Shell.blank();
  d.uncertainty='.08';d.limit='.8';
  for(const row of d.seam)row.splice(1,3,'0','0','0');
  d.seam[4][1]='0.12';d.seam[5][2]='-0.08';d.seam[8][3]='0.16';
  return d;
};
const complete=()=>{
  const d=filled();
  Object.assign(d,{label:'fixture',height:'275',heightError:'.2',length:'240',width:'240',planError:'.5',record:'example'});
  [240,2,118,120,45].forEach((x,i)=>d.fit[i].splice(1,3,String(x),String(x),'.02'));
  d.checks.fill(true);
  for(const [i,r] of d.trial.entries())r.splice(0,3,'ok','ok','V'+i);
  return d;
};
const tests=()=>{
  assert.throws(()=>check(Shell.blank()));
  assert.equal(Object.keys(model.options).length,9);
  const small=change(filled(),'shims','small'),result=check(small);
  assert(Math.abs(result.inner-.854)<.000001);
  assert(Math.abs(result.exterior-.995)<.000001);
  assert(check(change(small,'preload','.4')).limits.some(x=>x.includes('连接座')));
  assert(!Shell.validShape(change(small,'wall','3')));
  assert(!Shell.validShape(change(small,'diameter','250')));
  const d=filled(),r=check(d);
  assert.deepEqual(r.worst,[120,150,240]);
  assert.equal(r.limits.length,0);assert(r.warnings.length>0);
  assert.equal(r.rear.find(s=>s.trial).shim,1.5);
  for(const [name,x] of [['inner',.865],['exterior',1.095],['min',.11],['max',.51]])
    assert(Math.abs(r[name]-x)<1e-7,name);
  const a=complete(),report=check(a);
  assert.deepEqual([report.warnings,report.limits],[[],[]]);assert(!report.power_approved&&!report.official_approval);
  assert(Math.abs(report.min-.08)<1e-7);assert(Math.abs(report.max-.54)<1e-7);
  assert(check(change(a,'limit','.51')).limits.length);
  assert(check(change(a,'height','370')).limits.length);
  assert(check(change(a,'width','250')).warnings.length);
  assert(check(change(a,'preload','.32')).limits.length);
  for(const field of ['heightError','planError','preload','uncertainty']){
    for(const value of ['','NaN','-5','Infinity','2e5','0x02']){
      assert.throws(()=>check(change(a,field,value)));
    }
  }
  for(const fn of [b=>b.seam.pop(),b=>b.seam[0][0]='30',b=>b.seam[4][1]='-.5',
                   b=>b.seam[2][3]='-0.1',b=>b.fit[3][2]='10',b=>b.fit[3][3]='',b=>b.fit[2][1]='1100',
                   b=>b.fit[2][2]=b.fit[2][1]='117',b=>b.trial[0][1]='bad',b=>b.checks.pop()]){
    const alt=complete();fn(alt);assert.throws(()=>check(alt));
  }
  for(const k of ['jam','lift','rub']){
    const b=complete();b.trial[0][1]=k;assert(check(b).limits.some(x=>x.includes('左驱动轮')));
  }
  const newlines=complete();newlines.seam[0][1]='0\n9';assert(!Shell.validShape(newlines));
  assert(!Shell.validShape(change(a,'label','s\r1')));
  assert(Shell.validShape(change(a,'notes','one\ntwo')));
  const more=complete();more.seam.push(['143.5','0.88','-1','.2']);
  assert.equal(check(more).worst[1],143.5);assert(check(more).limits.length);
  const b=complete();b.fit[0][2]='290';assert(check(b).limits.length);
  assert.equal(check(change(d,'shims','1')).exterior.toFixed(3),'0.695');
  console.log('Shell geometry, uncertainty, malformed input, contact evidence, dimensions and added angles OK');
};
if(require.main===module)tests();
module.exports={complete,filled};
