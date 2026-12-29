'use strict';
const fs=require('node:fs'),C=require('./crossing_review.js'),L=require('./drive_budget.js');
const inputs=JSON.parse(fs.readFileSync(0,'utf8'));
const {current,trial}=inputs,q=L.q0;
const section=C.analyze(inputs,q,'rear20',6.8,0,0,.30);
const summary={
  physical_validation:false,power_approved:false,
  notes:'断电静态和被动滑行算例。转矩单位 mN·m，长度 mm，功 mJ。弧长仅在导出时保留三位小数，计算使用未舍入值。未计冲击、侧滑、姿态或传动状态变化。',
  sources:trial.inputs,params:q,trial:trial.strip,front_trial:trial.front,dual_spacer_sha256:inputs.spacer.sha256,current,
  pcb2_sha256:inputs.optics.ordered,
  filter_1A_first_on:current.candidates.map(r=>({ohm:r.resistor_ohm,
    empty:C.filter(r,0,current.max_duty,current),
    optional_10nF:C.filter(r,10,current.max_duty,current)})),
  first_pulse_example:current.candidates.map(r=>({ohm:r.resistor_ohm,not_measured:true,
    reference_V:12,resistance_ohm:8,inductance_uH:200,
    jog:C.firstPulse(current,r,current.jog_duty,12,8,200),bench:C.firstPulse(current,r,current.max_duty,12,8,200)})),
  support:Object.fromEntries(Object.entries(section.rows).map(([k,v])=>[k,{
    mass_g:v.p.total,inside_cg_mm:v.p.cg,lowest_start_stop_N:v.spread,first_sample_issue:v.first,at_1_5deg:v.point,
    conditional_minimum_peak_deg:v.floor,at_minimum_peak:v.checkAtFloor
  }])),
  center_climb_mNm:section.stress,smooth:section.smooth,meridian_model_r_h_mm:section.nodes,
  paths:section.paths.map(({e,path,budget})=>{
    const {samples,...info}=path;
    const startTop=samples.find(x=>x.h>1.80001);
    return {offset_mm:e,...info,inner_rise_start_sample_mm:startTop?.x,budget,
      projected_axis:C.guarantee(e,trial.strip.dy/2,6),
      projected_axis_front:C.guarantee(e,trial.front.dy/2,6),
      first_touch_x_mm:{rear:C.clockScan(trial.strip,e,6),front:C.clockScan(trial.front,e,6)},
      no_direct_light:[0,5].map(margin=>C.lossCase(inputs,{...section,focus:{e,path,budget}},q,.3,0,margin)),
      pair_cut_fixed_pose:C.mountReview(inputs.optics,{...section,focus:{e,path,budget}},q,.30,e,0),
      energy:section.compare.map(r=>C.energy(path,inputs.m,section.rows.rear20.p,q,0,r.v))};
  }),
  shoulder_sensitivity:[5.5,6.3,6.8,7.3,8].map(h=>{
    const curve=C.profile(C.outline(h),inputs.m.drive.outer,0);
    return {h100_mm:h,peak_deg:curve.maxAngle,entry_mm:curve.entry,arc_mm:curve.arc};
  }),
};
function coupon(){
  const {strip,bond}=trial;
  const cx=126.5,cy=85,ballX=137.5,base=141,R=inputs.m.drive.outer;
  const stations=section.nodes;
  const centerline=stations.slice(1).reverse().map(([r,h])=>[ballX-r,178-h])
    .concat(stations.map(([r,h])=>[ballX+r,178-h]));
  const rim=centerline.map(p=>p.map(v=>+v.toFixed(4)).join(',')).join(' ');
  const holes=C.ports(strip,0,90,6).rows;
  const svg=['<svg xmlns="http://www.w3.org/2000/svg" width="275mm" height="188mm" viewBox="0 0 275 188" role="img" aria-label="A4 横向实际大小纸样，先核对一百毫米">'];
  const label=(x,y,s,size=3.2,anchor='start',color='#123845',heavy=false)=>{
    svg.push('<text x="'+x+'" y="'+y+'" font-size="'+size+'" text-anchor="'+anchor+'" fill="'+color+'" font-weight="'+(heavy?700:400)+'">'+s+'</text>');
  };
  const line=(x1,y1,x2,y2,color='#23404b',dashed=false,width=.25)=>{
    svg.push('<path d="M'+x1+' '+y1+' L'+x2+' '+y2+'" stroke="'+color+'" stroke-width="'+width+'" '+(dashed?'stroke-dasharray="2 1"':'')+'/>');
  };
  svg.push('<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="none">');
  label(7,8,'硅基彼岸    /    断电试样',5,'start','#103645',true);
  label(7,14,'球与信标相遇时，哪里先碰到？',3.8);
  label(7,21,'A4 横向，实际大小，关闭页眉页脚。',3.1);
  label(7,26,'先量右边标尺。长度不对请改为手画。',3.1);
  label(266,6,'校验线  100 mm',3.2,'end');
  line(166,13,266,13);
  for(let i=0;i<=100;i++)line(166+i,13,166+i,13-(i%10===0?4:i%5===0?2.5:1),'#23404b',false,.16);
  label(166,17,'0',2.7,'middle');label(266,17,'100',2.7,'middle');
  svg.push('<path d="M'+(ballX-R)+' '+base+' A'+R+' '+R+' 0 0 1 '+(ballX+R)+' '+base+' Z" stroke="#132f39" stroke-width=".33"/>');
  label(8,43,'01   沿大圆弧描出半球',3.6,'start','#0c615a',true);
  label(8,49,'半径 120 mm。转到弧朝下，',3);
  label(8,54,'沿灯罩外形平移，不强压。',3);
  label(267,38,'02   三孔俯视示意',3.5,'end','#0c615a',true);
  label(267,44,'孔心圆直径 108 mm，三孔等分。',3,'end');
  label(267,49,'双圈直径 15 和 16 mm。',3,'end');
  label(267,54,'只定位孔心，触发看真灯。',3,'end');
  svg.push('<circle cx="'+cx+'" cy="'+cy+'" r="54" stroke="#337a79" stroke-width=".25" stroke-dasharray="2 1"/>');
  for (const d of [-50,-40,-25,0,25,40,50]){
    const y=cy-d;
    line(cx-56,y,cx+56,y,d===0?'#14333c':Math.abs(d)===40?'#b14615':'#6f9293',d!==0);
    if(d===50)label(cx-61,y-2,'+50',2.8,'end');
    else if(d===40)label(cx-49,y-1.6,'+40',2.8,'end');
    else {
      const x=d===-25?96:75;
      svg.push('<rect x="'+(x-4.2)+'" y="'+(y-2)+'" width="8.4" height="4" fill="white"/>');
      label(x,y+1,(d>0?'+':'')+d,2.8,'middle');
    }
  }
  for(const {x,y} of holes){
    const a=cx+x,b=cy-y;
    for(const r of [7.5,8])svg.push('<circle cx="'+a+'" cy="'+b+'" r="'+r+'" stroke="#123845" stroke-width=".18"/>');
    line(a-2,b,a+2,b);line(a,b-2,a,b+2);
  }
  for(const [a,b] of [[35,61],[78,88],[94,112],[123,137]])line(cx,a,cx,b,'#37696d',true);
  label(cx,66,'球心路线沿横线，向右移动  →',3.2,'middle');
  label(cx,77,'0  /  ±25  /  ±40  /  ±50 mm',3.1,'middle');
  label(cx,92,'深色线为灯心线，橙线只作加测',3,'middle');
  label(cx,116,'A 短条贴底托　B 纸舌装前壁',3,'middle');
  label(cx,121,'扫到孔心也可能不灭灯',3,'middle');
  const sx=54,sy=56,mx=sx+strip.dx/2,my=sy+strip.dy/2;
  svg.push('<rect x="'+sx+'" y="'+sy+'" width="'+strip.dx+'" height="'+strip.dy+'" stroke="#14333c" stroke-width=".3"/>');
  for(const y of [my-bond.dy/2,my+bond.dy/2])line(sx,y,sx+strip.dx,y,'#0c615a',true);
  line(mx-2,my,mx+2,my);line(mx,my-2,mx,my+2);
  label(mx,68,'A · 14',3,'middle');
  label(mx,82,'白面向灯',2.8,'middle');
  label(mx,94,'固定区',3,'middle');
  label(mx,106,'14 × 24',2.85,'middle');
  label(mx,121,'总长',3,'middle');label(mx,127,'84 mm',3.2,'middle');
  // Separate outlines. B is flipped over to expose the unprinted face.
  svg.push('<path d="M183 44 H197 V84 H242 V100 H197 V140 H183 Z" stroke="#14333c" stroke-width=".3"/>');
  line(228,84,228,100,'#b14615',true);
  line(188,92,192,92);line(190,90,190,94);
  label(190,57,'B · 14',3,'middle');label(190,75,'白面向灯',2.8,'middle');
  label(190,118,'总长',3,'middle');label(190,124,'96 mm',3.2,'middle');
  label(212.5,90,'连接段 31 × 16',2.9,'middle');
  label(212.5,96,'← 车前',3.1,'middle','#0c615a',true);
  label(235,90,'下折',3,'middle');label(235,96,'14',3,'middle');
  label(201,65,'03   试片二选一',3.3,'start','#0c615a',true);
  label(201,72,'浅色薄卡另描一份。',2.9);
  label(201,78,'含固定层 ≤ 0.5 mm。',2.9);
  label(201,114,'A 贴在底托下，居中固定。',2.9);
  label(201,121,'B 沿橙虚线下折，贴前壁。',2.9);
  label(201,128,'先试裸壳，干涉就撤。',2.9);
  label(201,135,'只作断电慢推试样。',2.9);
  line(ballX,139,ballX,144);
  label(ballX,147,'球心   ·   Ø240 mm',3.2,'middle');
  label(7,155,'04   灯罩外形假设',3.8,'start','#0c615a',true);
  label(7,161,'按图估读外表，未展开 R3 圆角。',3.1);
  label(7,166,'纸样只练取点，不验证摩擦或灭灯。',3.1);
  label(267,155,'单位 mm    /    灯罩总宽 260    /    中高 15',3.2,'end');
  label(267,161,'外沿宽 12，高 1.8。距心 100 处暂按 6.8。',3.1,'end');
  svg.push('<polygon points="7.5,178 '+rim+' 267.5,178" stroke="#102f39" stroke-width=".3"/>');
  for(const x of [7.5,19.5,37.5,137.5,237.5,255.5,267.5])line(x,178,x,181);
  label(ballX,185,'灯心   ·   不作制板和加工依据',3.1,'middle');
  svg.push('</g></svg>');
  return svg.join('\n');
}
// Plan projection only. All positions taken from the two closures that
// were checked against the C assembly. The strap positions do not move.
function fixture(){
  const d=inputs.spacer;
  const svg=['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="490" viewBox="0 0 960 490" role="img" aria-label="同一块上垫，钢片前移七毫米，两只限位块各放一端。示意不按打印比例。">',
    '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif">'];
  const label=(x,y,s,size=17,color='#143844',a='start',weight=400)=>
    svg.push('<text x="'+x+'" y="'+y+'" text-anchor="'+a+'" font-size="'+size+'" font-weight="'+weight+'" fill="'+color+'">'+s+'</text>');
  const box=(x,y,w,h,fill,stroke='none',r=0,alpha=1)=>svg.push('<rect x="'+x+'" y="'+y+'" width="'+w+'" height="'+h+'" fill="'+fill+'" stroke="'+stroke+'" rx="'+r+'" opacity="'+alpha+'"/>');
  box(1,1,958,488,'#f6f9f9','#d7e5e2',12);
  label(26,39,'同一组零件 · 俯视',24,'#123642','start',700);
  label(932,38,'前进方向  →',19,'#075e52','end',700);
  const scale=10;
  for(const [idx,tag] of ['rear','center'].entries()){
    const s=d.stations[tag],cx=s.block_center_mm[0],x0=246+468*idx;
    const X=x=>x0+(x+11.75)*scale;
    const title=idx?'中档 · 限位块各一端':'后档 · 两块限位都在前端';
    label(x0-201,83,title,20,'#075e52','start',700);
    box(x0-201,102,402,238,'#dae4e7','#81949b',6);
    box(x0-192,110,384,222,'#fafbfc');
    for(const x of (idx?[-27.35,3.85]:[-3.15,3.85])){
      box(X(x)-34,151,68,140,'#f4d698','#aa6b1e',3);
      label(X(x),217,'限位',16,'#6d4310','middle',700);
      label(X(x),240,'7',17,'#6d4310','middle');
    }
    box(X(cx)-120,111,240,220,'#295761');
    box(X(cx)-118,113,236,216,'#dfefea','#719798');
    for(const y of [113,317])box(X(cx)-114,y,228,12,'#7daea3');
    for(const x of d.rib_centers_mm){
      const used=s.columns.includes(x);
      box(X(cx+x)-8,113,16,216,used?'#005b4c':'#7daea3');
    }
    for(const strap of d.strap_x_mm){
      box(X(strap)-12.5,97,25,248,'#2877b8','#194869',2,.32);
      svg.push('<path d="M'+X(strap)+' 96 v250" stroke="#f8fdff" stroke-dasharray="8 5" stroke-width="2.2"/>');
    }
    label(x0,372,'钢片中心 X = '+cx+' mm',17,'#183c48','middle',700);
  }
  for(const [x,f,s] of [[45,'#7daea3','支撑筋'],[183,'#005b4c','绑带下方的筋'],[395,'#5c93c0','两条绑带原位'],[615,'#f4d698','7 mm 限位块']]){
    box(x,399,23,16,f);label(x+32,414,s);
  }
  label(45,458,'钢片 24 × 22 × 20，通用上垫 23.6 × 21.6 × 3。平面朝上，筋面朝下。',17);
  label(920,459,'示意图 · 只作断电试装',15,'#7e4016','end');
  svg.push('</g></svg>');
  return svg.join('\n');
}
// Round distances only when serializing the report, after all energy calculations.
function reportValue(key,value){
  if((key==='arc'||key==='arc_mm')&&Number.isFinite(value))return Number(value.toFixed(3));
  return value;
}
process.stdout.write(JSON.stringify({summary,sheet:coupon(),diagram:fixture()},reportValue));
