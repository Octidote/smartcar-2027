/* Offline regression with the data actually shipped in the field page. */
'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const L=require('../tools/drive_budget.js');
const src=fs.readFileSync(path.resolve(__dirname,'../hardware/结构/电机配重与滚动核对.html'),'utf8');
const {scene,m,current}=JSON.parse(src.match(/<script>const INPUTS=(.+);<\/script>/)[1]);
const eq=(x,y,tol=.00001)=>assert.ok(Math.abs(x-y)<=tol,x+' vs '+y);
const q=L.q0;
const original=JSON.stringify(scene);
const d=L.sweep(scene,m,q),s=L.sensitivity(scene,m,q,d);
assert.equal(d.list.length,48);
assert.equal(d.trial.p.layers,16);
assert.equal(s.trial.p.layers,20);
assert.equal(s.trial.cases.length,5);
eq(s.trial.lo,.647392);
assert.equal(s.rows[4].p.station,'center');
eq(s.rows[4].lo,.4387,.001);
assert.equal(L.firstIssue(m,d.list[47].p,q).degrees,2.4);
assert(L.incline(m,d.list[47].p,q,1).wheel>L.incline(m,d.fixture[3].p,q,1).wheel);
const p=d.fixture[2].p;
eq(p.total,1244.272373);
eq(p.wireMass,(9*1.45282+3*2.33903+1.8*1.68149)*1.15);
eq(p.steel,82.896);
eq(p.fill,1.2616);
eq(p.cg[2],-45.000906);
const other=L.build(scene,d.wires,{...q,left:110},'rear',20);
eq(other.total,p.total+10);
eq(other.inside.my-p.inside.my,10*scene.base.motors[0].at[1]);
const none=L.build(scene,d.wires,q,'rear',0);
eq(p.total-none.total,p.steel+p.fill+q.cap);
// Derive the effective wheel travel directly from the sphere and the two
// lateral contact offsets. This catches accidental use of the full diameter.
const effective=Math.sqrt(118**2-36**2);
eq(m.drive.axis.forward_lever_mm,effective,1e-8);
const shaftTurnsPerM=effective/120*20/16/(Math.PI*.045);
eq(shaftTurnsPerM,8.280063494);
for(const v of [.18,.30,.5]){
  eq(L.speeds(m,v,0).straight,60*v*shaftTurnsPerM);
  const dy=36*Math.sqrt(effective**2-20**2)/effective;
  eq(L.speeds(m,v,1.8).fast,60*v*shaftTurnsPerM+1.8*dy*60*20/16/(Math.PI*45));
}
const motor=L.screen(m,q,p);
eq(motor.rows[0].lower,233.1);
eq(motor.rows[0].torque,65.704555);
eq(motor.demand.straight,248.401905);
eq(motor.demand.fast,282.230527);
assert(motor.rows[0].atCruise>0&&motor.rows[0].straight<0&&motor.rows[0].turn<0);
assert(motor.cap.torque>motor.cap.aligned&&motor.single<motor.rows[0].torque);
assert.equal(L.sensitivity(scene,m,{...q,acc:.2}).trial,null);
assert.equal(L.sensitivity(scene,m,{...q,left:110,right:110}).trial.p.layers,23);
assert.equal(L.sensitivity(scene,m,{...q,control:15}).range,false);
assert.equal(L.sweep(scene,m,{...q,acc:.4}).trial,null);
assert.equal(JSON.stringify(scene),original);
for(const v of [-1,null,NaN,Infinity,"80"])assert.throws(()=>L.sweep(scene,m,{...q,battery:v}));
for(const v of ['  ','x','12e3','0x1','1/2',null,NaN])assert.throws(()=>L.asNum(v));
for(const v of [24,-1,15.3])assert.throws(()=>L.build(scene,d.wires,q,'rear',v));
assert.throws(()=>L.build(scene,d.wires,q,'front',20));
assert.deepEqual(L.quotes('38','6','6','90'),{once:4400,together:8200,apart:8800,maxEach:4200,delta:-800});
assert.deepEqual(L.quotes('','','','90'),{once:null,together:null,apart:null,maxEach:null,delta:null});
assert.deepEqual(L.quotes('48','0','','90'),{once:4800,together:9600,apart:null,maxEach:4500,delta:600});
assert.equal(L.quotes('0.01','6.01','0','90').maxEach,4199);
assert.equal(L.quotes('1','7','8','6').maxEach,null);
for(const price of ['1.111','-1','1e4','.3','12              '])assert.throws(()=>L.quotes(price,'','',''));
const ranges=L.tripWindow(current,'','');
assert.equal(ranges.length,4);
assert(ranges.every(r=>r.lowMargin===null&&r.highMargin===null&&r.state==='待补数据'));
assert(ranges[0].static_trip_range_a[0]>motor.rows[0].stall);
assert.equal(ranges[0].resistor_ohm,3300);
for(const r of ranges){
  const [low,high]=r.static_trip_range_a;
  eq(low,3.3*.98/(r.resistor_ohm*1.01*.00045*1.075));
  eq(high,3.3*1.02/(r.resistor_ohm*.99*.00045*.925));
}
const cases=L.tripWindow(current,'0.75','1.05');
assert.deepEqual(cases.map(r=>r.state),['上端超限','上端超限','仅静态相容','起转余量不足']);
assert(L.tripWindow(current,'0.75','').every(r=>r.state==='待补数据'));
assert(L.tripWindow(current,'','1.05').every(r=>r.state==='待补数据'));
const [lo,hi]=cases[2].static_trip_range_a;
assert.equal(L.tripWindow(current,String(lo),String(hi))[2].state,'起转余量不足');
assert.equal(L.tripWindow(current,String(lo-.01),String(hi))[2].state,'仅静态相容');
assert.equal(L.tripWindow(current,'.85','.95')[2].state,'两端均超界');
for(const arg of [['0','2'],['1','1'],['0.8','0.7'],['1','1.5e0'],[null,'1'],['.7','4.1'],['0.6\n','1']]){
  assert.throws(()=>L.tripWindow(current,...arg));
}
const good=L.rolling(m,['20',100,100,.5]);
assert(good.usable&&!good.single);
eq(good.expected,99.88833,.0001);
eq(good.band,5.99442);
assert(L.rolling(m,[-20,-100,-100,.5]).usable);
const one=L.rolling(m,[20,'',100,.5]);
assert(one.single&&one.usable&&one.delta[0]===null);
assert(L.rolling(m,['20','100','',.5]).single);
for(const issue of [[20,100,-100,.5],[20,0,100,.5],[0,0,0,1],[20,107,100,.5]])assert(!L.rolling(m,issue).usable);
for(const bad of [[20,'','',.5],[20,100,100,0],[20,100,100],[361,100,100,.1],[20,0,3700,1]])assert.throws(()=>L.rolling(m,bad));
const beam=L.firstIssue(m,p,q);
eq(beam.degrees,2);
assert.equal(beam.reason,'驱动轮卸载');
assert(beam.wheel<0&&beam.mu===null);
assert(L.incline(m,p,q,1.9).wheel>0);
for(const x of [-.01,90,Infinity,null])assert.throws(()=>L.incline(m,p,q,x));
eq(L.incline(m,p,{...q,drag:0},motor.cap.slope).torque,motor.cap.torque);
eq(L.incline(m,p,{...q,drag:0},motor.cap.slope).gear,motor.single);
assert.equal(L.incline(m,p,q,motor.cap.slope).reason,'缺近中线解');
// Reconstruct the arc using sphere/plane geometry independently of D.cap.
// Accumulated rolling work uses the arc, not the horizontal displacement.
const coast=L.coast(m,p,q);
const radius=120+(130**2+15**2)/30;
const entry=Math.sqrt(radius**2-(radius-15)**2);
const arc=Math.acos((radius-15)/radius)*radius;
const weight=p.total*.00980665;
eq(coast.entry_mm,entry);
eq(coast.arc_mm,arc);
eq(coast.lift_work_mJ,15*weight);
eq(coast.shell_equivalent_kg,.28003772);
eq(coast.rows.length,6);
assert.equal(coast.tracks.length,0);
eq(coast.rows[2].initial_mJ,68.593954,.0001);
eq(coast.rows[2].remaining_mm,114.1706,.0001);
eq(coast.rows[4].at_crest_margin_mJ,.2954,.0001);
eq(coast.rows[5].at_crest_margin_mJ,-4.7046,.0001);
assert.equal(coast.rows[5].phase,'slope');
assert.equal(coast.rows[4].phase,'crest');
for(const drag of [0,.05,.2,2])for(const velocity of [.01,.18,.3,.50,.8]){
  const r=L.coast(m,p,{...q,velocity,drag});
  assert.equal(r.rows.length,2*new Set([.18,.3,velocity]).size);
  for(const z of r.rows){
    const energy=.5*(p.total+280.037719922)*z.speed_mps**2;
    const x=z.remaining_mm;
    eq(z.initial_mJ,energy);
    eq(z.at_crest_margin_mJ,energy-15*weight-drag*(arc+z.flat_mm));
    assert(x>=0&&x<=entry+z.flat_mm+1e-8);
    if(energy<=drag*z.flat_mm){
      assert.equal(z.phase,'flat');
      eq(x,entry+z.flat_mm-energy/drag);
      eq(z.rise_mm,0);
    }else if(z.at_crest_margin_mJ<0){
      assert.equal(z.phase,'slope');
      eq(z.rise_mm,Math.sqrt(radius**2-x*x)-radius+15);
      eq(energy,z.rise_mm*weight+drag*(z.flat_mm+arc-radius*Math.asin(x/radius)));
    }else{
      assert.equal(z.phase,'crest');
      eq(z.rise_mm,15);eq(x,0);
    }
  }
}
const geom=require('node:vm').runInNewContext(src.split('<script>')[2].split('</script>')[0]+'\ngeom');
const lamp=require('../tools/lamp_path.js')(geom);
const data=lamp.demo();
assert.throws(()=>L.fromPath(lamp,data));
assert.throws(()=>L.fromPath(lamp,lamp.review(data).report));
const synth={...data,practice:false,file:'synthetic',confirmed:true,tag:'synthetic'};
const study=L.fromPath(lamp,synth);
eq(study.grade,lamp.review(data).grade);
const totals=L.coast(m,p,q,study).tracks;
assert.equal(totals.length,3);
for(const [i,actual] of totals.entries()){
  const t=lamp.review(data).tracks[i];
  assert.equal(t.trial,actual.trial);
  assert(actual.lower_mJ>0&&actual.scenario_mJ>=actual.lower_mJ);
  const u=t.energy[actual.index-1];
  eq(actual.scenario_mJ,1000*(weight*u.rise_upper_m+q.drag*u.sampled_travel_upper_m));
  assert(t.energy.every(a=>actual.scenario_mJ+1e-7>=1000*(weight*a.rise_upper_m+q.drag*a.sampled_travel_upper_m)));
}
assert.throws(()=>L.fromPath(lamp,{...synth,confirmed:false}));
assert.throws(()=>L.fromPath(lamp,{...synth,ref:[]}));
console.log('C drive: estimates, budgets, sensitivity and one/two-camera records verified');
