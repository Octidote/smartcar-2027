'use strict';
const assert=require('node:assert/strict');
const Gap=require('../tools/pcb2_gap.js');
const rows=['r1','r2','r3'].map(ref=>({ref,mode:'lost',lock:'260',loss:'255',on:'61',off:'56'}));
const example={schema:'pcb2-gap-v1',err:'3',basis:'test',setup:'fixture',verified:true,rows};
const patch=row=>({...example,rows:[{...rows[0],...row},...rows.slice(1)]});
const bad=row=>assert.throws(()=>Gap.analyze(patch(row)));
const res=Gap.analyze(example);
assert.equal(res.max,210);assert.equal(res.definite,3);assert.equal(res.power_approved,false);
assert.equal(res.rows[2].lo,188);
assert.equal(Gap.analyze(patch({off:'-10'})).max,276);
for(const k of ['loss','lock','on','off','ref'])bad({[k]:''});
for(const v of ['','NaN',false,'0xF',' ','Infinity',0,110,-2,null,[]])assert.throws(()=>Gap.analyze({...example,err:v}));
for(const change of [{mode:'together'}, {mode:'__proto__'}, {mode:'failed'}, {mode:'unknown'}, {lock:'250'},
    {loss:'50'},{on:'55'}, {off:'62'}, {ref:' r2 '},{ref:'Ｒ２'},{on:true},{loss:'x'}, {loss:'NaN'}])bad(change);
const skipped={lock:'',loss:'',on:'',off:''};
for(const m of ['unknown','failed']){
  const result=Gap.analyze(patch({...skipped,mode:m}));assert.equal(result.max,null);assert.equal(result.status,m);
}
const same=Gap.analyze({...example,rows:rows.map(r=>({...r,mode:'together',loss:'',on:'260',off:'257'}))});
assert.equal(same.definite,0);assert.equal(same.max,9);assert.equal(same.status,'unresolved');
assert.equal(Gap.analyze(patch({loss:'61'})).rows[0].lo,0);
for(const change of [{verified:false},{schema:'old'},{rows:rows.slice(1)},{basis:''},{setup:null}]){
  assert.throws(()=>Gap.analyze({...example,...change}));
}
// Bounds must enclose every sampled true pair, including signed post-centre positions.
let seed=111;
const rnd=()=>((seed=Math.imul(seed,1664525)+1013904223>>>0)/4294967296);
for(let i=0;i<5000;i++){
  const err=.01+rnd()*5,off=500*rnd()-300,on=off+1+50*rnd(),loss=on+30*rnd(),lock=loss+1+50*rnd();
  const r=Gap.one({...rows[0],lock,loss,on,off},err);
  const actualLoss=loss-err+rnd()*(lock-loss+2*err),actualOff=off-err+rnd()*(on-off+2*err);
  const delta=actualLoss-actualOff;
  if(delta>=0)assert(r.lo-1e-8<=delta&&delta<=r.hi+1e-8);
}
console.log('Gap bounds, missing evidence, relock, no trigger, sign, duplicates, 5000 interval samples OK');
