'use strict';
const fs=require('node:fs'),L=require('./drive_budget.js');
const {scene,m,current}=JSON.parse(fs.readFileSync(0,'utf8'));
const base=L.q0;
const trials=[
  ['厂家系列单重',{}],['原模型电机',{left:110,right:110}],['滚阻翻倍',{drag:.1}],
  ['后部减轻',{rearKit:10}],['重头',{head:95}],['前部增件',{extra:20,x:35,z:0}],
  ['起停提高',{acc:.2}],['轮环斜坡对照',{acc:.4}],['旧加速参数对照',{acc:.8}]
];
const check=(p,settings)=>{
  const {cap,single,demand,rows}=L.screen(m,settings,p);
  return {shell_pivot_mNm:cap.torque,combined_gravity_bound_mNm:cap.aligned,
          each_shaft_mNm:single,required_rpm:demand,estimates:rows};
};
const d=L.sweep(scene,m,base);
const out={
  physical_validation:false,
  static_trip_estimates:current,
  scenario:'直走起停，三组磁场、三档加速度和三档有符号滚阻对照。数值是估算，不能作为动力放行。',
  nominal:base,metres:d.wires,angle:14,drive:m.drive,shaft:check(d.fixture[2].p,base),
  ideal_coast:L.coast(m,d.fixture[2].p,base),
  steady_climb:[...d.fixture,d.list[47]].map(({p})=>({station:p.station,h:p.layers,first_flag_grid_deg:L.firstIssue(m,p,base)?.degrees??null,
    examples:[1,1.9,2,L.screen(m,base,p).cap.slope].map(deg=>L.incline(m,p,base,deg))})),
  models:trials.map(([name,patch])=>{
    const q={...base,...patch},r=L.sweep(scene,m,q),s=L.sensitivity(scene,m,q,r);
    return {name,patch,all_sizes:r.pick&&[r.pick.p.station,r.pick.p.layers],
      fixture_mm:r.trial?.p.layers??null,with_spread_mm:s.trial?.p.layers??null,
      support:[r.list[0],...r.fixture,r.list[47]].map(row=>{
        const {samples,p,...stats}=row,spread=s.rows.find(x=>x.p===p);
        return {station:p.station,layers:p.layers,steel_g:p.steel,filler_g:p.fill,inside_cg_mm:p.cg,
                total_g:p.total,loom_g:p.wireMass,minimum_contact_with_spread_N:spread?.lo??null,...stats};
      })};
  }),
};
process.stdout.write(JSON.stringify(out,(_,v)=>typeof v==='number'?+v.toFixed(6):v,2)+'\n');
