'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const Face=require('../tools/pcb2_face.js'),Sight=require('../tools/pcb2_sight.js');
const page=fs.readFileSync(path.resolve(__dirname,'../hardware/PCB/PCB2-单路透光打样/灯面遮挡检查.html'),'utf8');
const data=JSON.parse(page.match(/const model=([^\n]+);/)[1]);
const run=Face.make(data,Sight),a=Face.preset(data);
const close=(x,y,eps=1e-7)=>assert(Math.abs(x-y)<eps,JSON.stringify([x,y]));
const defaultCase=run(a,'130, 0, 15\n70 55 12\n-20，12，4');
close(defaultCase.plain.cut,105.99110911793412);
close(defaultCase.safe.cut,130.09070723956626);
assert.equal(defaultCase.disk.length,241);assert.equal(defaultCase.given.length,3);
assert.equal(defaultCase.centerRay.possible,0);assert.equal(defaultCase.given[0].mask,1);
assert.equal(defaultCase.given[2].mask,0);
assert.equal(defaultCase.far.mask,defaultCase.given[0].mask);
for(const [d,p,q] of [[105,false,false],[106,true,false],[130,true,false],[131,true,true]]){
 const r=run({...a,distance:d});
 assert.equal(!!r.far.mask,q);
 assert.equal(!!r.far.possible,p);
 assert.equal(r.status,q?'possible':p?'margin':'blocked');
}
for(const [k,x] of [['diameter',0],['top',90],['cover',0],['margin',-1],['lift',-1],['distance',NaN],
                    ['pitch',16],['trim',7],['azimuth',181],['above',Infinity]]){
 assert.throws(()=>run({...a,[k]:x}));
}
for(const bad of ['0 131 4','1 +2','1 -2 16','1 1 -2','3 4 5 6','<x> 0 0','3 4 5\n\n1 2 3','0 0 1\n'.repeat(65)]){
 assert.throws(()=>run(a,bad));
}
assert.equal(run({...a,distance:0},'0 0 15').given[0].code,'overlap');
assert.equal(run({...a,lift:15,distance:0},'0 0 15').given[0].code,'overlap');
close(run({...a,lift:15}).plain.cut,117.8505478168189);
assert.equal(Face.limit([15,0,120],125,-125),Infinity);
assert.equal(Face.limit([125,0,120],125,-125),0);
assert.throws(()=>Face.limit([1,5,0],125,-125));
let seed=0x7e7b1670;
function r(){seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;}
let total=0,checks=0;
// Bisection of the finite segment's distance to the ball, independent of tangent algebra.
for(let i=0;i<400;i++){
 const params={...a,diameter:190+r()*90,above:20+r()*55,top:r()*50,lift:r()*18,margin:r()*17,
  pitch:30*r()-15,trim:r()*10-5,offset:r()*90-45,azimuth:r()*360-180,distance:330*r(),cover:50+r()*300};
 const result=run(params);
 for(const [band,gap] of [[result.plain,0],[result.safe,params.margin]]){
   const R=params.diameter/2+gap;
   for(const {p,reach} of band.values){
     const u=Math.hypot(p[0],p[1]),z=p[2],v=params.top-result.center;
     if(u>=R||Math.hypot(u,z)<=R)continue;
     let low=0,high=3000;
     for(let j=0;j<52;j++){
       const q=(low+high)/2;
       if(Sight.clearance([u,0,z],[q,0,v],R).gap>0)high=q;else low=q;
     }
     close(high,reach);checks++;
   }
 }
 for(let j=0;j<100;j++){
   const r0=r()*params.cover/2,theta=r()*2*Math.PI;
   const p=result.probe({x:r0*Math.cos(theta),y:r0*Math.sin(theta),h:r()*params.top});
   if(params.distance<=result.plain.cut&&result.plain.cut>0)assert(!p.possible);
   if(params.distance<=result.safe.cut&&result.safe.cut>0)assert(!p.mask);
   if(p.mask)assert((p.mask&p.possible)===p.mask);
   total++;
 }
}
assert(checks>5000);
for(const d of [240,250])for(const lift of [0,15]){
 const x=run({...Face.preset(data,d),lift});
 console.log(d,lift,x.plain.cut.toFixed(3),x.safe.cut.toFixed(3),
             x.disk.filter(v=>v.mask).length,x.disk.filter(v=>v.possible).length);
}
console.log(checks,'finite tangent checks,',total,'bounded source checks');
