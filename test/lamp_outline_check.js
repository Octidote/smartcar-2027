'use strict';
const assert=require('node:assert/strict'),O=require('../tools/lamp_outline.js');
const cal={project:(u,v)=>[(u-300)/1.25,(410-v)/1.25]};
assert.equal(O.radius(cal,[300,160],240).toFixed(3),'150.000');
assert.throws(()=>O.radius(cal,[300,160],0));
assert.throws(()=>O.radius({project:(x,y)=>[x,.55*y]},[10,20],240));
let state=711;
const roll=()=>((state=Math.imul(state,1664525)+1013904223>>>0)/4294967296);
function frame(x,y,r,mode,w=672,h=417){
  const data=new Uint8ClampedArray(w*h*4);
  for(let v=0;v<h;v++)for(let u=0;u<w;u++){
    const dx=u+.5-x,dy=v+.5-y;
    const radius=Math.hypot(dx,dy*(mode==='oval'?.987:1));
    const phase=Math.atan2(dy,dx);
    const a=mode==='shadow'&&phase>1.28&&phase<2.13||mode==='half'&&dy<0;
    const d=mode==='square'?Math.max(Math.abs(dx),Math.abs(dy)):radius;
    const disk=(s,b)=>.5+Math.max(-.5,Math.min(.5,(s-d)/b));
    let value=194+(.5-roll())*8+dx*.04;
    if(mode!=='blank'&&!a)value-=disk(r,2.6)*(mode==='dim'?26:131);
    if(mode==='shine'||mode==='rim'){
      value+=disk(r-(mode==='rim'?3.4:22),1.8)*57;
      if(mode==='shine'&&Math.abs(dx+dy)<13)value=248;
    }
    const j=(u+v*w)*4;
    data[j]=data[j+1]=data[j+2]=value;data[j+3]=255;
  }
  return {width:w,height:h,data};
}
let worst=0,n=0;
for(const mode of ['plain','dim','shadow','shine','oval','rim']){
  for(const r of [40,80,150])for(const k of [0,1]){
    const x=210+roll()*224,y=190+roll()*34;
    const image=frame(x,y,r,mode);
    for(const phi of [.2,1.7,-2.2,3.1]){
      const q=O.suggest(image,[x+Math.cos(phi)*r*.134,y+Math.sin(phi)*r*.134],r*(k?1.023:.98));
      const err=Math.hypot(x-q.x,y-q.y);
      worst=Math.max(worst,err);n++;
      assert(err<1.25,[mode,r,k,phi,err]);
    }
  }
}
// A strong, sharply clipped transition can span several radial samples.
const crisp=frame(705,280,240,'plain',1440,600);
for(let j=0;j<crisp.data.length;j+=4)
  crisp.data[j]=crisp.data[j+1]=crisp.data[j+2]=crisp.data[j]>130?242:43;
const reflection=O.suggest(crisp,[696,281],240);
assert(Math.hypot(reflection.x-705,reflection.y-280)<.45);
for(const mode of ['half','blank','square']){
  assert.throws(()=>O.suggest(frame(310,202,109,mode),[299,207],109),undefined,mode);
}
assert.throws(()=>O.suggest(frame(5,185,106,'real'),[10,192],106));
assert.throws(()=>O.suggest(frame(300,185,92,'shine'),[304,192],139));
assert.throws(()=>O.suggest(frame(300,185,18,'real'),[304,192],18));
console.log('Local outline estimates',n,'synthetic, worst centre offset',worst.toFixed(3),'pixels. Incomplete, wrong size, small, blank, square: rejected.');
