/* No-shell, one-photodiode directional comparison. Synthetic bench records only. */
'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const api=require('../tools/pcb2_bench'),scope=require('../tools/pcb2_scope'),rec=require('../tools/pcb2_records');
const c={kind:'side',channel:'PD0',sideRadius:'300',sideDrop:'0',seam:false,sample:'D1-A',
  frequency:'40000',supply:'3.3',floor:'.1',mode:'manual',checked:true,measured:true};
const reference={dark:.05,blocked:.06,before:10,plus:6,minus:5,after:10};
const keys=api.rowsFor(false,'side');
const three=()=>[0,1,2].map(()=>({...reference}));
test('measured horizontal radius is from board center, D1 lies off axis',()=>{
  assert.deepEqual(keys,['dark','blocked','before','plus','minus','after']);
  assert.deepEqual(api.keys,['dark','blocked','before','clear','seam','after']);
  assert.deepEqual(keys.map(k=>api.peakName(k,'side')),['关灯','挡光','0° 前','+45°','−45°','0° 后']);
  const a=api.sideLayout(c);
  assert.equal(a.frontAngle,0);assert.equal(a.front,263.1733);
  assert.ok(Math.abs(a.x-a.y)<1e-9&&Math.abs(Math.hypot(a.x,a.y)-300)<1e-9);
  const b=api.sideLayout({...c,sideDrop:'251.9062'});
  assert.ok(Math.abs(b.side-373.08001)<.0001&&Math.abs(b.front-364.30333)<.0001);
  assert.ok(Math.abs(b.sideAngle-61.973)<.001&&Math.abs(b.frontAngle-43.747)<.001);
  for(const change of [{sideRadius:''},{sideDrop:' '},{sideRadius:'79'},{sideDrop:-1},{sideDrop:501},{seam:true}]){
    const bad={...c,...change};assert.throws(()=>api.sideLayout(bad));
    assert.deepEqual(api.evaluate(three(),bad).summary,{});
  }
});
test('round references, weak left vs right and incomplete or unstable trials',()=>{
  const data=three(),review=()=>api.evaluate(data,c);
  assert.deepEqual(review().summary.plus,{mid:.6,min:.6,max:.6,repeat:true,above:false});
  data[1].minus=.5;
  assert.equal(review().summary.minus,undefined);assert.equal(review().summary.plus.mid,.6);
  assert.match(review().reasons[0],/−45°/);
  data[1].minus='.501';assert.equal(review().summary.minus.repeat,false);
  delete data[2].after;assert.deepEqual(review().summary,{});assert.match(review().rows[2].message,/0° 后/);
  data[2].after=12;assert.equal(review().rows[2].code,'drift');
  data[2].before=12;assert.match(review().reasons[0],/15%/);assert.deepEqual(review().summary,{});
  data[2].before=data[2].after=11.5;assert.equal(review().summary.plus.mid,.6);
  assert.equal(api.evaluateRow({...reference,before:.5},c).code,'weak');
  assert.equal(api.evaluateRow({...reference,blocked:1.2},c).code,'blocked');
  assert.deepEqual(api.evaluate(three(),{...c,measured:false}).summary,{});
});
async function pack(drop){
  const config={...c,sideDrop:String(drop),mode:'wave'},sources=new Map(),rows=[];
  for(let i=0;i<3;i++){
    const row={details:{}};
    for(const [j,k] of keys.entries()){
      const phase=(6*i+j+(drop?18:0))*.13,lines=['time_s,pd0_v'];
      const amp=k==='plus'&&drop?3:k==='minus'&&drop?.08:reference[k];
      for(let a=0;a<=4001;a++)lines.push([a/1e6,.105+amp*.001*Math.sin(a*2*Math.PI/25+phase)].join(','));
      const raw=lines.join('\n'),file=new Blob([raw]);let samples;
      const t=api.trace(raw,'PD0',40000,x=>{samples=x;});
      row.details[k]={...t,...await rec.identify(file,samples),file:'capture.csv'};
      row[k]=String(+t.peak.toFixed(8));sources.set(rec.rawName(i,k),file);
    }
    rows.push(row);
  }
  const data={schema:'pcb2-lab-1',revision:'test',config,rows};
  const zip=await rec.pack(data,sources,'round\n',api,scope);
  const out=await rec.restore(zip,'test',api,scope);
  assert.equal(out.sources.size,18);assert.deepEqual(out.data,data);
  return out.data;
}
test('two 18-file archives replay, independent halves only, mismatched runs rejected',async()=>{
  const a=await pack(0),b=await pack(251.9),review=api.compareSide([b,a]);
  assert.ok(Math.abs(review.changes.plus.points+30)<.003);
  assert.equal(review.changes.minus.points,null);assert.equal(review.changes.minus.last,undefined);
  assert.throws(()=>api.compareSide([a,a]),/同高/);
  for(const change of [{sample:'B'},{sideRadius:'300.1'},{frequency:'40001'},{measured:false},
      {kind:'bare'},{checked:'true'},{mode:'manual'},{supply:'3.31'},{floor:'.11'}]){
    assert.throws(()=>api.compareSide([a,{...b,config:{...b.config,...change}}]));
  }
  for(const mutate of [
    x=>x.rows[0].details.dark=a.rows[1].details.dark,
    x=>delete x.rows[0].details.plus,
    x=>x.rows[1].details.minus.windowId=a.rows[0].details.dark.windowId,
    x=>x.config.sideDrop='',
    x=>x.config.seam=true,
    x=>x.rows[0].details.after.f=39990
  ]){
    const copy=structuredClone(b);mutate(copy);
    assert.throws(()=>api.compareSide([a,copy]));
  }
});
