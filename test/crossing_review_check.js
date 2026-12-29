/* Independent geometry, interval arithmetic, raw input and failure-path tests. */
'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path');
const C=require('../tools/crossing_review.js'),L=require('../tools/drive_budget.js');
const R=require('../tools/crossing_record.js'),P=require('../tools/roll_pair.js');
const root=path.resolve(__dirname,'..');
const src=fs.readFileSync(path.join(root,'hardware/结构/限流与过灯验证.html'),'utf8');
const data=JSON.parse(src.match(/<script>const INPUTS=(.+);<\/script>/)[1]);
const {scene,m,current,trial}=data,q=L.q0,strip=trial.strip;
const close=(x,y,e=1e-6)=>assert(Math.abs(x-y)<=e,x+' != '+y+' within '+e);
const includes=(a,x)=>assert(a[0]<=x&&a[1]>=x,a.join('..')+' omits '+x);
const run=(offset=0,flat=0,velocity=.3,shoulder=6.8)=>C.analyze(data,q,'rear20',shoulder,offset,flat,velocity);
const z=run(),a=z.focus;
const before=JSON.stringify(data);
assert.equal(data.current.physical_validation,false);
assert.deepEqual(current.candidates.map(r=>r.resistor_ohm),[10000,13300,9100,3300]);
const trip=current.candidates[0];
close(trip.nominal_trip_a,3.3/4.5);
const rc=C.filter(trip,10,.30,current);
close(rc.on,15);close(rc.period,50);close(rc.tau,100);
close((1-Math.exp(-rc.cross/100))*4.5,3.3);
// Integrate the ideal RC with a short Euler step. Never model an open pad as
// an instantaneous comparator.
let mirror=0,first=0;
for(let n=0;n<25;n++){
  for(let i=0;i<1500;i++)mirror+=(1-mirror)*.01/100;
  if(!n)first=mirror;
  if(n<24)for(let i=0;i<3500;i++)mirror-=mirror*.01/100;
}
close(rc.first,first,.00002);close(rc.periodic,mirror,.00002);
assert.equal(C.filter(trip,0,.30,current).cross,null);
assert.equal(C.filter(current.candidates[3],10,.15,current).cross,null);
assert.throws(()=>C.filter(trip,10,.31,current));assert.throws(()=>C.filter(trip,NaN,.2,current));
assert.deepEqual(C.stock(2,100,1),{shortage:0,packs:0,yuan:0});
assert.deepEqual(C.stock(1,100,.12),{shortage:1,packs:1,yuan:.12});
assert.deepEqual(C.stock(0,1,.03),{shortage:2,packs:2,yuan:.06});
assert.throws(()=>C.stock(1,0,1));assert.throws(()=>C.stock(1,100,.001));
assert.equal(C.windowRange(current,'','.8').band,null);
assert.equal(C.windowRange(current,'.7','.71').band.possible,false);
assert.throws(()=>C.windowRange(current,'1','.99'));
const check=C.windowRange(current,'.6','.84');
assert(check.band.min<=1e4&&check.band.max>1e4);
assert.deepEqual(check.rows.filter(v=>v.state==='仅静态相容').map(v=>v.sku),['C98220']);
assert.equal(C.windowRange(current,'.2','1.0').band.exclusive,false);
const [lo,hi]=trip.static_trip_range_a;
assert.equal(C.windowRange(current,String(lo),String(hi)).rows[0].state,'起转余量不足');
assert.equal(C.windowRange(current,'.5',String(hi)).rows[0].state,'仅静态相容');

const pulse=C.firstPulse(current,trip,.30,12,8,200);
close(pulse.tau,25);
close(pulse.end,1.5*(1-Math.exp(-.6)));
close(pulse.markers[1].maxL,178.79,.01);
for(const [i,t] of pulse.markers.entries()){
  close(1.5*(1-Math.exp(-t.time/25)),[lo,trip.nominal_trip_a,hi][i]);
  close(C.firstPulse(current,trip,.30,12,8,t.maxL).end,[lo,trip.nominal_trip_a,hi][i]);
}
assert.equal(C.firstPulse(current,current.candidates[3],.30,12,8,200).markers[0].time,null);
assert.equal(C.firstPulse(current,trip,.15,12,8,200,.8).markers[1].time,0);
assert(C.firstPulse(current,trip,.15,12,8,200).end<lo);
assert(C.firstPulse(current,trip,.30,12,8,100).end>hi);
assert.throws(()=>C.firstPulse(current,trip,.30,12,0,200));
assert.throws(()=>C.firstPulse(current,trip,.30,12,8,NaN));
// Independent dense sampling over the lower hemisphere and an interpolated
// meridian. This deliberately does not use the tangent optimiser.
for(const h of [5.5,6.8,8]){
  const outline=C.outline(h),surface=C.envelope(outline,120);
  const cloud=[];
  for(let i=0;i<outline.length-1;i++){
    const [x,y]=outline[i],[u,v]=outline[i+1];
    const count=Math.ceil((u-x)/.01);
    for(let j=0;j<=count;j++)cloud.push([x+(u-x)*j/count,y+(v-y)*j/count]);
  }
  for(const rho of [0,2,4,12.34,25,41.233,71,94,102,122,130,134,134.35,141,146,150.60,150.72,154]){
    let best=0;
    for(const [r,y] of cloud){
      const sq=120*120-(r-rho)**2;
      if(sq>=0)best=Math.max(best,Math.sqrt(sq)+y-120);
    }
    close(surface(rho).height,best,.000001);
  }
  for(const offset of [0,25,40,-40,50,80]){
    const p=C.profile(outline,120,offset);
    const edge=130+Math.sqrt(120**2-(120-1.8)**2);
    close(p.entry,Math.sqrt(edge**2-offset**2),.000001);
    close(p.lift,surface(Math.abs(offset)).height);
    assert(p.arc>=p.entry&&p.arc<=p.entry+p.lift+1e-6);
    for(let i=1;i<p.samples.length;i++){
      const prev=p.samples[i-1],v=p.samples[i];
      assert(v.h+1e-10>=prev.h);
      const angle=180/Math.PI*Math.atan2(v.h-prev.h,prev.x-v.x);
      assert(angle<=p.maxAngle+.01);
    }
  }
}
assert.throws(()=>C.profile(C.outline(),120,83));assert.throws(()=>C.outline(Infinity));
assert.throws(()=>C.envelope([[0,2],[5,3]],120));
close(a.path.maxAngle,Math.atan(5/18)*180/Math.PI);
close(a.path.maxSide,0);close(a.path.lift,15);
close(z.smooth.slope,11.961498,.00001);
close(a.budget.gravity,9.80665*z.rows.rear20.p.total*.015);
close(a.budget.margin,-122.02564,.0001);
close(z.stress.shell,397.8995,.0001);close(z.stress.perSide,39.8344,.0001);
close(z.stress.sampleLoad,.67*98.0665);
close(z.stress.upper,220.749944,.00001);
close(a.budget.requiredMass,4.236,.0001);
close(a.budget.balance.x,87.55,.01);
assert.equal(run(0,0,0).focus.budget.requiredMass,null);
assert.equal(run(0,0,0).focus.budget.balance.x,0);
assert(run(0,0,.65).focus.budget.balance.atEntry);
for(const entry of z.paths){
  const {budget,path}=entry,pt=budget.balance;
  assert(pt.diff>=0);
  if(!pt.atEntry){
    const prev=path.samples.find(t=>t.x===pt.previousX);
    assert(C.residual(path,budget.weight,q.drag,budget.K,prev,.30).diff<0);
  }
}
for(const entry of Object.values(z.rows)){
  const {inside:i,head:h}=entry.p;
  for(let j=-150;j<=150;j++){
    const r=j*Math.PI/18000;
    const moment=.00980665*Math.hypot(i.mx+h.mx*Math.cos(r)+h.mz*Math.sin(r),i.mz+h.mz*Math.cos(r)-h.mx*Math.sin(r));
    if(entry===z.rows.rear20)assert(moment<=z.stress.upper+1e-6);
    assert(moment<z.stress.shell);
  }
}
close(run(0,100).focus.budget.margin,a.budget.margin-5);
assert.equal(run(0,100,0).focus.budget.phase,'入坡前耗尽');
assert.equal(run(0,0,.30).focus.budget.phase,'上升段耗尽');
assert(z.compare.at(-1).margin<0&&run(0,0,.5).smooth.margin>0);
const left=run(40),right=run(-40);
assert.deepEqual(left.focus.budget,right.focus.budget);
assert(left.focus.budget.sideTorque>110);
close(left.focus.path.lift,13.899,.002);
close(z.rows.rear20.reach,130+Math.sqrt(2*15*120-15**2));
close(z.rows.rear20.floor,4.55952,.0001);
assert.deepEqual(Object.values(z.rows).map(t=>t.first.degrees),[2,2.1,2.4,2,2.3]);
const {dual20:rear,center20:middle}=z.rows;
close(middle.p.total,rear.p.total);
close(middle.p.inside.mz,rear.p.inside.mz);
close(middle.p.inside.mx-rear.p.inside.mx,
      7*(rear.p.steel+data.spacer.solid_grams)-24.2*1.32608);
close(rear.p.total,z.rows.rear20.p.total-data.spacer.rear_original_grams+data.spacer.solid_grams);
close(rear.spread,.647244,.00001);close(middle.spread,.295157,.00001);
assert(middle.point.wheel>rear.point.wheel&&middle.point.mu<rear.point.mu);
close(z.stress.steelAnywhere,246.30825,.0001);close(z.stress.steelCellAnywhere,299.12284,.0001);
for(const update of [{},{left:110},{battery:112,head:66},{extra:7,acc:.3}]){
  const opts={...q,...update};
  for(const key of ['dual20','center20','rear23']){
    const alt=C.analyze(data,opts,key,6.8,25,0,.3),model=alt.rows[key],{inside:i,head:h}=model.p;
    const fixedX=i.mx+h.mx-model.p.steel*(key==='center20'?-11.75:-18.75);
    const fixedZ=i.mz+h.mz-model.p.steel*(-96.3+model.p.layers/2);
    for(let j=0;j<360;j++){
      const a=j*Math.PI/180;
      const arm=model.p.steel*m.drive.inner;
      const direct=.00980665*Math.hypot(fixedX+Math.cos(a)*arm,fixedZ+Math.sin(a)*arm);
      assert(direct<=alt.stress.steelAnywhere);
    }
    assert(alt.stress.upper<=alt.stress.steelAnywhere&&alt.stress.steelAnywhere<=alt.stress.steelCellAnywhere);
  }
}
assert.equal(C.build(data,{...q,feed:30},'center20').spread,null);
assert(Object.values(z.rows).every(t=>t.checkAtFloor.mu===null));
assert(z.rows.center23.point.mu<z.rows.rear23.point.mu);

// All clockings sampled independently in 0.1° increments plus a direct
// mathematical inequality for the extrema. Touching an axis is not a hit.
for(const offset of [-80,-50,-40,-25,-13.5,0,12,15,25,40,40.5,50,80]){
  const g=C.guarantee(offset,42,6);
  let largest=0;
  for(let k=0;k<=1200;k++){
    const r=C.ports(strip,offset,k/10,6);
    const nearest=Math.min(...r.rows.map(p=>Math.abs(p.y-offset)));
    largest=Math.max(largest,nearest);
    assert(nearest<=g.bound+1e-8);
    if(g.leeway>=0)assert(r.rows.some(p=>p.withError));
    for(const p of r.rows){
      close(p.x*p.x+p.y*p.y,54**2);
      close(p.end-p.start,14);
      close((p.start+p.end)/2-25,p.x);
    }
  }
  close(g.bound,largest,1e-4);
}
assert.equal(C.guarantee(0,42,6).leeway,9);
assert.equal(C.guarantee(40,42,6).leeway,22);
assert.equal(C.guarantee(13.5,40,0).leeway,-.5);
const oldStrip={x:-26,y:0,dx:18,dy:80};
assert(!C.ports(oldStrip,13.5,90,0).rows.some(r=>r.hit));
assert(C.ports(strip,13.5,90,1).rows.some(r=>r.withError));
assert.throws(()=>C.ports(strip,0,361,1));
const front=trial.front;
for(const offset of [0,25,-25,40,50]){
  const rearTimes=C.clockScan(strip,offset,6),frontTimes=C.clockScan(front,offset,6);
  assert.equal(rearTimes.count,1200);assert.equal(frontTimes.count,1200);
  // Only compare the SAME port. Extra lateral coverage can change which port comes first.
  for(let angle=0;angle<=120;angle+=3){
    const f=C.ports(front,offset,angle,6).rows;
    C.ports(strip,offset,angle,6).rows.forEach((a,i)=>{
      close(a.start-f[i].start,77);close(a.end-f[i].end,77);
      assert(!a.withError||f[i].withError);
    });
  }
  for(const k of [0,15,-15]){
    const phi=k*Math.PI/180,fa=C.projected(front,k),ra=C.projected(strip,k);
    close(fa.dx,14*Math.cos(phi));close(fa.x-ra.x,77*Math.cos(phi)+18*Math.sin(phi));
  }
}
assert.throws(()=>C.projected(front,15.1));
assert.equal(C.clockScan(strip,13.5,6).count,1093);
assert.equal(C.clockScan(front,13.5,6).count,1200);
assert.equal(C.clockScan(front,-13.5,6).count,1200);
assert.equal(C.guarantee(13.5,48,6).leeway,1.5);
for(let i=-500;i<=500;i++)assert(C.guarantee(i/10,front.dy/2,6).leeway>=1.5);
for(let i=-560;i<=560;i++)assert(C.guarantee(i/10,strip.dy/2,0).leeway>=1.5);
for(const [y,angle] of [[13.5,90],[-13.5,30]]){
  const a=C.ports(strip,y,angle,6),b=C.ports(front,y,angle,6);
  assert(a.rows.some(r=>r.hit)&&!a.rows.some(r=>r.withError));
  assert(b.rows.some(r=>r.withError));
}
// Independent radial tangent check: solve by bisection on distance to a
// finite segment instead of reusing the analytic quadratic in pcb2_face.
const optics=require('../tools/pcb2_sight.js').make(data.optics);
function maxBlind(rows,margin,h,nodes){
  let best=Infinity;
  for(const {p} of rows)for(const [r,top] of nodes){
    const u=Math.hypot(p[0],p[1]),w=p[2],dy=top-120-h-w;
    let lo=0,hi=3000;
    for(let iter=0;iter<38;iter++){
      const x=(lo+hi)/2,dx=x-u;
      const t=Math.min(1,Math.max(0,-(u*dx+w*dy)/(dx**2+dy**2)));
      if(Math.hypot(u+t*dx,w+t*dy)<120+margin)lo=x;else hi=x;
    }
    best=Math.min(best,lo-r);
  }
  return best;
}
for(const runCase of [z,run(-25),run(50,20,.30,7.6)])for(const pitch of [0,-15,9,15]){
  for(const margin of [0,5]){
    const rows=optics.prepare({diameter:240,center:120,height:data.optics.presets[240],
      light:15,pitch,trim:0,distance:400,azimuth:0,margin})().rows;
    const out=C.lossCase(data,runCase,q,.30,pitch,margin),{path,e,budget}=runCase.focus;
    assert(rows.length===8);
    for(const mode of ['flat','surface']){
      const nodes=mode==='surface'?runCase.nodes:[[130,15]];
      const candidate=out[mode];
      const delta=t=>Math.hypot(t.x,e)-maxBlind(rows,margin,t.h,nodes);
      if(!candidate){assert(delta(path.samples.at(-1))>0);continue}
      const gap=delta(candidate);
      assert(gap<1e-6&&gap>-.30);
      if(!candidate.atEntry){
        const i=path.samples.findIndex(t=>t.x===candidate.x);
        assert(i>0&&delta(path.samples[i-1])>=-1e-6);
      }else close(gap,0);
      close(candidate.work,(path.lift-candidate.h)*budget.weight+q.drag*(path.arc-candidate.s));
      close(candidate.diff+candidate.work,budget.K);
    }
    assert((out.surface?.x??0)>=(out.flat?.x??0));
  }
}
const upper=C.lossCase(data,z,q,.30);
close(upper.flat.x,111.13,.01);close(upper.flat.diff,-40.39,.01);
close(upper.surface.x,120.33,.01);close(upper.surface.diff,-58.66,.01);
assert.throws(()=>C.lossCase(data,z,q,.30,-16));

// Verify the reported exclusion by independent 3D segment distances. Include
// intermediate contour points, forward/lateral headings and both signs of pitch.
const mounts=C.mountReview(data.optics,z,q,.3,0,0);
close(mounts[0].nominal.x,135.216,.001);
close(mounts[1].nominal.x,124.123,.001);
close(mounts[2].nominal.diff,-42.86,.01);
close(mounts[3].nominal.diff,-52.56,.01);
assert.equal(mounts[0].nominal.mask,1);
assert.equal(mounts[1].nominal.mask,0);
assert.throws(()=>C.mountReview(data.optics,z,q,.15,0,0));
assert.throws(()=>C.mountReview(data.optics,z,q,.30,10,0));
const litAt=(win,xyz,R)=>{
  const v=xyz.map((x,i)=>x-win[i]),dot=(a,b)=>a.reduce((sum,x,i)=>sum+x*b[i],0);
  const t=Math.max(0,Math.min(1,-dot(win,v)/dot(v,v)));
  return Math.hypot(...win.map((x,i)=>x+t*v[i]))>=R;
};
const heads=[[0,0],[-50,0],[25,-10],[-35,9],[80,15],[0,-15]];
let rejected=0;
for(const [off,pitch] of heads){
  const sample=run(off),{focus,nodes}=sample,{path:curve,budget}=focus;
  const list=C.mountReview(data.optics,sample,q,.30,off,pitch);
  if(off===-50)assert(list[0].nominal.x+10<list[1].nominal.x);
  for(const {mount,up,shift,nominal,reserve} of list){
    if(nominal)assert(reserve&&reserve.x>=nominal.x);
    const lenses=optics.prepare({diameter:240,center:120,height:data.optics.presets[240]+up,
      pitch,light:15,shift,trim:0,distance:500,azimuth:0,margin:0},mount)().rows;
    for(const [pt,R] of [[nominal,120],[reserve,125]]){
      if(!pt)continue;
      close(pt.diff,budget.K-budget.weight*(curve.lift-pt.h)-q.drag*(curve.arc-pt.s));
      const {mask}=pt;
      assert(!pt.pair);
      for(let i=0;i<8;i++){
        if(mask&(1<<i))continue;
        assert.equal(typeof pt.planes[i],'number');
        const lens=lenses[i].p;
        for(const [d,h] of [[pt.x,pt.h],[0,curve.lift],[pt.x/2,(pt.h+curve.lift)/2]]){
          for(const k of [1,9,18,20,21,22]){
            const [r0,H0]=nodes[k-1],[r1,H1]=nodes[k];
            for(const ratio of [0,.4,1]){
              const r=r0+(r1-r0)*ratio,H=H0+(H1-H0)*ratio;
              for(let a=0;a<360;a+=15){
                const angle=a*Math.PI/180;
                const lamp=[d+r*Math.cos(angle),r*Math.sin(angle)-off,H-120-h];
                assert(!litAt(lens,lamp,R));
                rejected++;
              }
            }
          }
        }
      }
      for(let i=0;i<8;i++)assert(!((mask>>i)&(mask>>((i+1)%8))&1));
    }
  }
}
assert(rejected>260000);

// No exercise data, saved flags, repeated clips, or failed lamps can
// silently become measured evidence. The following frames are synthetic.
const geom=require('node:vm').runInNewContext(src.split('<script>')[2].split('</script>')[0]+'\ngeom');
const gap=require('../tools/pcb2_gap.js'),reader=require('../tools/lamp_path.js')(geom,gap);
const synthetic={...reader.demo(),file:'test',practice:false,tag:'synthetic',confirmed:true};
const events={schema:'pcb2-gap-v1',err:'1',setup:'synthetic',basis:'synth',verified:true,
  rows:synthetic.slots.map(r=>({ref:r.name,mode:'lost',lock:'210',loss:'200',on:'30',off:'22'}))};
const join=(d,g)=>C.comparePaths(reader,gap,d,g,z.rows.rear20,.05);
assert.throws(()=>join(reader.demo(),events));
assert.equal(join(synthetic,null).status,'no_record');
assert.equal(join(synthetic,events).status,'bounded');
assert.throws(()=>join(synthetic,{...events,setup:'other'}));
const bad=structuredClone(events);bad.rows[0]={...bad.rows[0],mode:'failed',lock:'',loss:'',on:'',off:''};
let study=join(synthetic,bad);assert.equal(study.status,'failed');assert.equal(study.out[0].mode,'failed');
bad.rows[0].mode='unknown';assert.equal(join(synthetic,bad).status,'unknown');
bad.rows[0].ref='new';assert.throws(()=>join(synthetic,bad));
const prior=C.prior({version:'SG-ROLL-2',params:{...q,left:105},amps:['.55','.81']},current);
assert.equal(prior.q.left,105);assert.throws(()=>C.prior({version:'SG-ROLL-1',params:{}},current));
const testRows=[{ref:'A1',stage:'lip',lamp:'off'},{ref:'A2',stage:'clear',lamp:'miss'},{ref:'A3',stage:'clear',lamp:'off'}];
const f={...R.fields,kind:'dummy',surface:'lamp',control:'yes',specimen:'unpowered test'};
const record=R.pack(q,f,testRows,current);
assert.equal(record.summary.cleared,2);assert.equal(record.summary.both,1);
assert.equal(R.evaluate({...f,control:'no'},testRows).both,null);
assert.throws(()=>R.evaluate({...f,kind:'paper'},testRows));
assert.throws(()=>R.evaluate(f,[testRows[0],testRows[1],{...testRows[2],ref:'ａ１'}]));
for(const strip of ['strip','front'])assert.throws(()=>R.evaluate({...f,kind:'shell',strip},testRows));
record.power_approved=true;record.summary.both=3;
assert.equal(R.load(record,current).summary.both,1);assert.equal(R.load(record,current).power_approved,false);
assert.throws(()=>R.load({...record,fields:{...f,offset:'NaN'}},current));
const flat={...f,method:'roll',stable:'smooth',surface:'flat',control:'unknown',comment:'time and error',
  before:'0',beforeMs:'325',after:'2000',afterMs:'2500',dx:'.5',dt:'4'};
const coast=R.pair(flat,z.rows.rear20,a.budget.rotation);
includes(coast.before,100/325);includes(coast.after,.20);
const truth=500*(z.rows.rear20.p.total/1000+a.budget.rotation)*((100/325)**2-.04);
includes(coast.loss,truth);includes(coast.drag,truth/500);
for(const patch of [{stable:'touch'},{dx:''},{dt:'0'},{after:'326'},{before:'400'},{method:'push'}]){
  assert.throws(()=>R.pair({...flat,...patch},z.rows.rear20,a.budget.rotation));
}

// Simulate times analytically using known net accelerations. No drive code.
function ramp(mass=1.244,eff=2.45,F=.12,speed=.3){
  const d=P.blank();
  Object.assign(d.setup,{tag:'synthetic',basis:'regression',rise:'12',dt:'1',dh:'.1',dx:'.1',dl:'.5',
    weight:String(1000*mass),dw:'2'});
  d.confirmed=true;
  for(const [i,row] of d.rows.entries()){
    const acc=(mass*9.80665*.012*(i%2?-1:1)-F)/eff;
    const time=.4/speed,v0=speed-acc*time/2;
    const middle=.4/(v0+Math.sqrt(v0*v0+2*acc*.2));
    row.ref='synthetic_'+i;row.t=['0',(middle*1000).toFixed(5),(time*1000).toFixed(5)];
  }
  return d;
}
let cases=0;
for(const m of [1.1,1.244,1.4])for(const eff of [2.1,2.45,3.3])for(const force of [.05,.08,.12]){
  const d=ramp(m,eff,force);
  const r=P.analyze(d);assert.equal(r.status,'bounded');
  includes(r.effective,eff);includes(r.drag,force);
  for(const p of r.pairs){
    includes(p.down.acc,(m*9.80665*.012-force)/eff);
    includes(p.up.acc,(-m*9.80665*.012-force)/eff);
  }
  cases++;
}
const d=ramp(),broad=ramp();
let fit=P.analyze(d);
const compareMarks={...upper,straight:mounts[0].nominal,half:mounts[1].nominal};
const later=P.compare(fit,z.rows.rear20,z,0,.3,compareMarks);
for(const key of ['flat','surface','straight','half']){
  const b=compareMarks[key],a=later.later[key];
  includes(a.needed,1.244*9.80665*b.lift+.12*b.arc);
  includes(a.kinetic,500*2.45*.09);
  assert(a.margin[0]>later.margin[0]);
}
assert(later.later.flat.margin[0]>later.later.surface.margin[0]);
assert(later.later.straight.margin[1]<later.later.half.margin[1]);
assert(P.compare(fit,z.rows.rear20,z,0,.30).margin[1]<0);
assert.throws(()=>P.compare(fit,z.rows.rear23,z,0,.30));
assert.throws(()=>P.compare(fit,z.rows.rear20,z,0,.4));
broad.setup.dt='10';includes(P.compare(P.analyze(broad),z.rows.rear20,z,0,.30).margin,0);
const partial=ramp();partial.rows.splice(2,4,...P.blank().rows.slice(2));
assert.equal(P.analyze(partial).status,'partial');assert.throws(()=>P.compare(P.analyze(partial),z.rows.rear20,z,0,.30));
for(const patch of [{dh:'13'},{rise:'21'},{dt:'0'},{weight:''},{dx:'99'},{tag:''},{basis:''}]){
  assert.throws(()=>P.analyze({...d,setup:{...d.setup,...patch}}));
}
assert.throws(()=>P.analyze({...d,confirmed:false}));
assert.throws(()=>P.analyze({...d,rows:d.rows.slice().reverse()}));
assert.throws(()=>P.analyze({...d,rows:[d.rows[1],...d.rows.slice(1)]}));
const spread=ramp();spread.rows.splice(0,2,...ramp(1.244,4.3).rows.slice(0,2));
assert.equal(P.analyze(spread).status,'spread');
assert.equal(JSON.stringify(data),before);
console.log('OK: PCB3 static and RC, '+rejected+' direct-ray exclusions, two profiles, 13 × 1201 clockings, raw paths and failures, '+cases+' passive roll cases.');
