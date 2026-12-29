'use strict';
const assert=require('node:assert/strict'),path=require('node:path'),fs=require('node:fs');
const B=require('../tools/head_balance.js');
const M=JSON.parse(fs.readFileSync(path.join(__dirname,'../hardware/结构/小磁座试样/磁力与轮压估算.json'),'utf8'));
const eps=(x,y,e=.00001)=>assert(Math.abs(x-y)<e,[x,y]);
function synthetic(){
  const d=B.blank();
  Object.assign(d,{tag:'=demo',notes:'合成数据，禁作实测',inside:'690',head:'80',werr:'.02',serr:'0.06',gap:'8',gapTol:'.05',gerr:'.05',ferr:'.01'});
  for(const [i,[v,g]] of [[.4,690],[-47,690],[-1.9,80],[137,80]].entries()){
    for(let j=0;j<3;j++){
      const a=Math.floor(v)-34-j,b=Math.ceil(v)+36+j,L=(b-v)*g/(b-a);
      d.weigh[3*i+j]=[a,b,23,23+L,19,19+g-L].map(x=>x.toFixed(5));
    }
  }
  for(let k=0;k<d.pull.length;k++){
    const i=Math.floor(k/3);
    d.pull[k]=[B.groups[i][2],.16,[2.2,1.97,1.68,1.28,1.21][i]+.16+.01*(k%3)].map(x=>x.toFixed(4));
  }
  d.touch.forEach(row=>row.fill('contact'));d.checks.fill(true);
  return d;
}
module.exports={synthetic};
if(require.main===module){
  const fresh=B.blank();assert(B.valid(fresh));assert.throws(()=>B.run(fresh,M));
  const d=synthetic(),s=B.run(d,M);assert.equal(s.validCorners,192);assert.equal(s.corners,192);
  assert.equal(s.impossible,0);assert.deepEqual(s.warnings,[]);
  eps(s.measurements.head.z.mid,137);eps(s.measurements.inside.x.mid,.4);
  eps(s.p.low,1.19);eps(s.p.high,2.24);eps(s.left,689.98*.00980665-2.24);
  assert(!B.valid({...d,unknown:1}));assert(!B.valid({...d,tag:4}));
  for(const [key,val] of [['station','front'],['unit','kg'],['checks',[]],['weigh',[[]]],['touch',[[1,2]]]])
    assert(!B.valid({...d,[key]:val}));
  for(const x of ['0x3','2e4','1.2.3','','-Infinity','NaN','<svg>','1,3','-1.1','  '])
    assert.throws(()=>B.run({...d,gerr:x},M));
  const gf=synthetic();gf.unit='gf';
  gf.ferr=(.01/.00980665).toFixed(9);gf.pull=gf.pull.map(([a,b,c])=>[a,(+b/.00980665).toFixed(9),(+c/.00980665).toFixed(9)]);
  const f=B.run(gf,M);eps(f.p.low,s.p.low);eps(f.p.high,s.p.high);
  for(const [key,v] of Object.entries(s.limits))for(const k of ['lo','hi'])eps(f.limits[key][k],v[k]);
  for(const mut of [d=>d.weigh[0][5]='4',d=>d.weigh[0][2]='250',d=>d.weigh[0][0]='-57',
    d=>d.weigh[5][0]='200',d=>d.pull[0][0]='8.3',d=>d.head='57',d=>d.ferr='0']){
    const bad=synthetic();mut(bad);assert.throws(()=>B.run(bad,M));
  }
  const bad=synthetic();bad.touch[0][1]='free';bad.checks.fill(false);
  bad.pull[0][2]='10';bad.pull[13][2]='.1';bad.gapTol='.7';
  const q=B.run(bad,M);assert(q.warnings.length>=6);assert(q.left<0&&q.p.low<0);
  assert.equal(B.solve({g:10,mx:0,mz:3},{g:22,mx:0,mz:2},M.pitch.nominal),null);
  for(const item of M.cases)for(const [key,target] of Object.entries(item.cases)){
    const {inside,head}=item,s=B.solve(inside,head,M.pitch[key]);
    for(const [k,id] of Object.entries({pitch:'pitch_deg',slip:'slip_deg',wheel:'each_wheel_n',rear:'rear_n',
      front:'head_front_n',back:'head_each_back_n'}))eps(s[k],target[id],.00012);
    assert.equal(s.possible,target.contact_set_possible);
  }
  for(const i of [2,3,4,5,6,7]){
    const a=M.cases[i],s=B.demo(M,a.ballast_g,a.extra_g,-71,a.station);
    eps(s.load.nominal.rear,a.cases.nominal.rear_n,.0001);
  }
  for(const station of ['rear','center'])for(const extra of [0,20,50,100])for(const x of [-71,-32,0,35])
    for(let g=0;g<=95;g++){
      const {load}=B.demo(M,g,extra,x,station);
      for(const v of Object.values(load))if(v)assert(Math.abs(v.r)<.0001);
    }
  console.log('Balance worksheet: 27 independent Python comparisons, 3072 slider settings, 192 corners, tare and invalid data OK.');
}

if(require.main===module){
  const d=synthetic();d.shell='420';d.drag='.12';
  const {free,loaded}=B.driving(d,M);
  assert.equal(free.length,9);
  free.forEach((q,i)=>eps(loaded[i].req.torque-q.req.torque,14.4));
  assert.equal(free[8].req.acc,0);
  assert(free[8].req.grade>.2&&free[8].req.grade<.21);
  const {inside,head}=M.cases[4];
  const rows=B.motion(inside,head,M,M.drive.shell_g);
  assert.equal(rows[0].contacts,3);
  eps(rows[0].nominal.pitch,M.cases[4].cases.nominal.pitch_deg,.0002);
  assert(rows[4].issues.includes('轮胎离壳'));
  assert(rows[7].issues.includes('后珠离壳'));
  assert.equal(rows[8].contacts,0);assert.equal(rows[8].worstMu,null);
  assert.throws(()=>B.driving({...d,shell:''},M));
  assert.throws(()=>B.driving({...d,drag:'-0.1'},M));
  assert.throws(()=>B.demand(inside,head,M.drive,420,.2,0,.1));
  for(const key of ['tag','gerr','head','drag'])assert(!B.valid({...d,[key]:'1\r\n2'}));
  d.weigh[0][1]='3\n6';assert(!B.valid(d));
  console.log('Signed inertia demand, load loss checks, resistance, trial fields and imports OK.');
}
