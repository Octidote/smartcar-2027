/* Bench worksheet. All input quantities are decimal strings; no examples
 * are loaded into a measured field. Pitch equilibrium uses the table from
 * check_head_balance.py instead of inferring a field from a pull reading. */
const Balance = (()=>{
  'use strict';
  const groups=[
    ['tight','近距对中',7.5,0,0],
    ['nominal','装车面距对中',8,0,0],
    ['wide','远距对中',8.5,0,0],
    ['left','远距向左偏',8.5,20,1],
    ['right','远距向右偏',8.5,-20,1],
  ];
  const labels={inside:'车架',head:'外头',x:'前后 X',z:'高度 Z'};
  const supports=['inside','head'].flatMap(body=>['x','z'].map(axis=>[body,axis]));
  const contacts=['左轮','右轮','后滚珠','外头前珠','外头左后珠','外头右后珠'];
  const checks=['实际装配为 240 × 2 mm 直装小磁座，四块同批，极性有复核记录',
    '试块和软垫固定，没有裸露磁片，称重时用相同位置、质量的无磁替身',
    '秤已校准，夹具无卡滞，绳、限位与定距框不随上托盘提起',
    '六点均做正反向手推检查，无打滑、擦壳、卡缝和接触丢失',
    '外头偏航回正、侧滑回正和拉开后复位均有独立实物记录'];
  const filled=(n,m)=>Array.from({length:n},()=>Array(m).fill(''));
  const blank=()=>({schema:'wzu-balance-1',tag:'',notes:'',unit:'N',werr:'',serr:'',ferr:'',gerr:'',
    inside:'',head:'',station:'rear',shell:'',drag:'',gap:'',gapTol:'',
    weigh:filled(12,6),pull:filled(15,3),touch:filled(6,2),checks:checks.map(()=>false)});
  const requireOk=(ok,msg)=>{if(!ok)throw Error(msg)};
  function valid(d){
    const ref=blank();
    const matches=(a,b)=>Array.isArray(b)?Array.isArray(a)&&a.length===b.length&&a.every((v,i)=>matches(v,b[i])):
      typeof a===typeof b&&(typeof a!=='string'||a.length<=1000);
    return !!d&&typeof d==='object'&&!Array.isArray(d)&&Object.keys(d).length===Object.keys(ref).length&&
      Object.entries(ref).every(([k,v])=>Object.hasOwn(d,k)&&matches(d[k],v))&&d.schema===ref.schema&&
      ['rear','center'].includes(d.station)&&['N','gf'].includes(d.unit)&&
      d.touch.flat().every(x=>['','contact','free','unknown'].includes(x))&&d.tag.length<=80&&
      ![d.tag,...d.weigh.flat(),...d.pull.flat(),d.inside,d.head,d.shell,d.drag,d.gap,d.gapTol,
        d.werr,d.serr,d.ferr,d.gerr].some(v=>/[\r\n]/.test(v))&&
      ['werr','serr','ferr','gerr','inside','head','shell','drag','gap','gapTol'].every(k=>d[k].length<=32)&&
      [...d.weigh.flat(),...d.pull.flat()].every(x=>x.length<=32);
  }
  function num(s,name,low,high){
    requireOk(typeof s==='string'&&s.length<=32&&/^-?(?:\d+\.?\d*|\.\d+)$/.test(s.trim()),
              name+' 请填十进制数');
    const x=Number(s);
    requireOk(Number.isFinite(x)&&x>=low&&x<=high,name+' 超出范围 '+low+' 至 '+high);
    return x;
  }
  function scaleAxis(name,rows,mass,error,coordError){
    const pairError=2*error;
    let lo=-Infinity,hi=Infinity;
    const center=rows.map((row,i)=>{
      const tip=name+' 第 '+(i+1)+' 组';
      const [a,b,ea,la,eb,lb]=row.map((s,j)=>num(s,tip+' 第 '+(j+1)+' 项',j<2?-500:0,j<2?500:20000));
      requireOk(b-a>2*coordError,tip+' 支点坐标需从小到大且能分辨间距');
      const left=la-ea,right=lb-eb,total=left+right;
      requireOk(Math.min(left,right)>pairError,tip+' 净读数太小，检查去皮和两点接触');
      requireOk(Math.abs(total-mass)<=5*error+1e-9,tip+' 两点合计与独立称重不符');
      const point=a+(b-a)*right/total,err=coordError+(b-a)*pairError/total;
      lo=Math.max(lo,point-err);hi=Math.min(hi,point+err);
      return point;
    });
    requireOk(lo<=hi+1e-9,name+' 三次重心区间不重合，复查坐标与夹具');
    const mid=center.slice().sort((a,b)=>a-b)[1];
    return {mid:Math.max(lo,Math.min(hi,mid)),lo,hi,center};
  }
  function weigh(d){
    const e=num(d.werr,'单次称重误差',.0001,20),k=num(d.serr,'支点坐标误差',.0001,10);
    const result={};
    for(const body of ['inside','head']){
      const g=num(d[body],labels[body]+'质量',2,4000);
      requireOk(g>5*e,labels[body]+'质量与秤误差过于接近');
      result[body]={g,low:g-e,high:g+e};
    }
    supports.forEach(([body,axis],i)=>{
      result[body][axis]=scaleAxis(labels[body]+' '+labels[axis],d.weigh.slice(i*3,i*3+3),result[body].g,e,k);
    });
    const {inside:a,head:b}=result;
    requireOk(Math.hypot(a.x.mid,a.z.mid)<118,'车架重心超出内球面，请以球心为原点');
    requireOk(Math.abs(b.x.mid)<60&&b.z.mid>=110&&b.z.mid<179,'外头重心应在球心上方，请检查夹具坐标');
    return result;
  }
  function pull(d){
    const unit=d.unit==='gf' ? .00980665 : 1;
    const e=num(d.ferr,'单次拉力误差',.0001,5/unit)*unit;
    const k=num(d.gerr,'夹具面距误差',.0001,.5);
    const gap=num(d.gap,'装配实测面距',4,15),tol=num(d.gapTol,'装配面距误差',.0001,2);
    const rows=groups.map(([id,title,target],i)=>{
      const records=d.pull.slice(i*3,i*3+3).map(([gap,tare,peak],j)=>{
        const name=title+' 第 '+(j+1)+' 次';
        const face=num(gap,name+' 面距',4,15),weight=num(tare,name+' 自重',.0001,20/unit)*unit;
        const force=num(peak,name+' 峰值',.0001,40/unit)*unit-weight;
        requireOk(Math.abs(face-target)+k<=.2+1e-9,name+' 面距偏离本档超过 0.20 mm（含误差）');
        return {face,weight,force};
      });
      const raw=records.map(p=>p.force),positions=records.map(p=>p.face);
      return {id,title,target,records,min:Math.min(...raw)-2*e,max:Math.max(...raw)+2*e,
        median:raw.slice().sort((a,b)=>a-b)[1],lowGap:Math.min(...positions)-k,highGap:Math.max(...positions)+k};
    });
    const [near,center,far]=rows;
    const low=Math.min(...rows.map(q=>q.min)),high=Math.max(...rows.map(q=>q.max));
    const warnings=[];
    if(low<=0)warnings.push('至少一组扣除自重和误差后不能确认有吸力');
    if(near.highGap>gap-tol||Math.min(...rows.slice(2).map(q=>q.lowGap))<gap+tol)
      warnings.push('近、远距没有完整覆盖装配面距区间');
    if(near.max<center.min||center.max<far.min)warnings.push('对中拉力随间距增加反而增大，请复查装夹与零点');
    return {rows,low,high,gap,tol,warnings};
  }
  const deg=Math.PI/180,G=.00980665;
  function field(table,a){
    const abs=Math.abs(a);
    requireOk(abs<=1.50000001,'超出近中线插值范围');
    const i=Math.min(Math.floor(abs*40),59),u=abs*40-i;
    const f=k=>table[i][k]*(1-u)+table[i+1][k]*u;
    return {fx:Math.sign(a)*f('fx'),fz:f('fz'),my:Math.sign(a)*f('my')};
  }
  function support(h,v,u,z){
    const a=20/118,b=52/118,c=Math.sqrt(1-a*a-(36/118)**2),d=Math.sqrt(1-b*b),D=a*d+b*c;
    const e=26/120,f=Math.sqrt(1-e*e);
    return {wheel:(d*h+b*v)/(2*D),rear:(a*v-c*h)/D,front:(z/f+2*u/e)/3,back:(z/f-u/e)/3};
  }
  // Project the two tangential reactions on the wheel rolling direction.
  // Positive acceleration is forward on a horizontal floor. The grade
  // scenario has constant speed. The effective weight is expressed in N/g.
  function demand(inside,head,drive,shell,acc=0,drag=0,grade=0){
    requireOk([shell,acc,drag,grade].every(Number.isFinite)&&shell>0&&shell<=6000&&
      Math.abs(acc)<=5&&drag>=0&&drag<=20&&Math.abs(grade)<1&&!(grade&&acc),'检查球壳质量和运动条件');
    const R=drive.outer,r=drive.inner,load=(inside.g+head.g+shell)*.001;
    const rotation=.4*shell*.001*(R**5-r**5)/(R**3-r**3)/R**2;
    const torque=R*((load+rotation)*acc+load*G*1000*grade+drag);
    const weight=Math.hypot(G,acc/1000),offset=Math.atan2(acc/1000,G);
    const traction=torque/(2*drive.axis.forward_lever_mm);
    const [tx,,tz]=drive.axis.f;
    return {acc,drag,grade,torque,weight,offset,traction,tx,tz,load,rotation};
  }
  const still={torque:0,weight:G,offset:0,traction:0,tx:0,tz:0};
  function solve(inside,head,table,drive=still){
    const {torque,weight,offset,traction,tx,tz}=drive;
    const state=slip=>{
      const {fx,fz,my}=field(table,slip);
      const a=slip*deg,c=Math.cos(a),s=Math.sin(a);
      const mx=inside.mx+head.mx*c+head.mz*s,mz=inside.mz-head.mx*s+head.mz*c;
      const limit=weight*Math.hypot(mx,mz);
      if(!(mz<0&&limit>Math.abs(torque)))return null;
      // Follow the local branch with negative gravitational moment slope.
      const pitch=Math.atan2(mx,-mz)-Math.asin(torque/limit),phi=pitch+a;
      const r=my+weight*(Math.cos(phi)*head.mx+Math.sin(phi)*head.mz);
      const h=weight*inside.g*Math.sin(pitch)-fx+2*traction*tx;
      const v=weight*inside.g*Math.cos(pitch)+fz-2*traction*tz;
      const u=-weight*head.g*Math.sin(phi)-(c*fx-s*fz),z=weight*head.g*Math.cos(phi)-(s*fx+c*fz);
      const q=support(h,v,u,z),possible=Math.min(...Object.values(q))>0;
      return {pitch:(pitch+offset)/deg,slip,r,...q,possible,mu:possible?Math.abs(traction)/q.wheel:null};
    };
    let lo=-1.5,hi=1.5;
    if(!(state(lo)?.r>0&&state(hi)?.r<0))return null;
    for(let i=0;i<26;i++){
      const m=(lo+hi)/2,p=state(m);
      if(!p)return null;
      if(p.r>0)lo=m;else hi=m;
    }
    return state((lo+hi)/2);
  }
  function motion(inside,head,m,shell,drag=0){
    // This is not a transient simulation. Use zero and an optional
    // forward resistance at both ends of the acceleration range.
    return [[0,0],[.1,0],[.2,0],[.4,0],[.8,0],[-.1,0],[-.2,0],[-.7,0],[0,m.drive.cap_sine]].map(([a,s])=>{
      const req=demand(inside,head,m.drive,shell,a,drag,s);
      const solutions=Object.values(m.pitch).map(t=>solve(inside,head,t,req));
      const nominal=solve(inside,head,m.pitch.nominal,req);
      const valid=solutions.filter(q=>q?.possible);
      const issues=[];
      if(solutions.some(q=>!q))issues.push('无近中线解');
      if(solutions.some(q=>q&&q.wheel<=0))issues.push('轮胎离壳');
      if(solutions.some(q=>q&&q.rear<=0))issues.push('后珠离壳');
      if(solutions.some(q=>q&&(q.front<=0||q.back<=0)))issues.push('外头离壳');
      if(solutions.some(q=>q&&Math.abs(q.pitch)>30))issues.push('俯仰超 30°');
      return {req,nominal,issues,contacts:valid.length,
        worstMu:valid.length===solutions.length?Math.max(...valid.map(q=>q.mu)):null};
    });
  }
  function driving(d,m){
    requireOk(valid(d),'记录格式有误');
    const q=weigh(d);
    const shell=num(d.shell,'球壳称重',5,5000);
    const drag=d.drag.trim()?num(d.drag,'前进阻力上界',0,20):0;
    const run=force=>motion(mid(q.inside),mid(q.head),m,shell,force);
    return {shell,drag,free:run(0),loaded:drag>0?run(drag):null};
  }
  function boxed(q){
    const out=[];
    for(const g of [q.low,q.high])for(const x of [q.x.lo,q.x.hi])for(const z of [q.z.lo,q.z.hi])
      out.push({g,mx:g*x,mz:g*z});
    return out;
  }
  const mid=q=>({g:q.g,mx:q.g*q.x.mid,mz:q.g*q.z.mid});
  function run(d,m){
    requireOk(valid(d),'文件格式不符');
    const measurements=weigh(d),p=pull(d);
    const {inside,head}=measurements;
    const warnings=[...p.warnings];
    const left=G*inside.low-p.high;
    if(left<=0)warnings.push('记录中的最大上拉力可能卸掉内车全部竖向载荷');
    if(p.low<=G*head.high)warnings.push('最弱记录低于外头自重或与其重叠，按项目自定的保守量级提醒复查');
    // These are corner samples, not a rigorous interval enclosure.
    const cases=[];
    for(const a of boxed(inside))for(const b of boxed(head))for(const table of Object.values(m.pitch))
      cases.push(solve(a,b,table));
    const ok=cases.filter(Boolean);
    const limits={};
    if(ok.length)for(const q of ['wheel','rear','front','back','pitch','slip']){
      const values=ok.map(o=>o[q]);
      limits[q]={lo:Math.min(...values),hi:Math.max(...values)};
    }
    if(ok.length!==cases.length)warnings.push('部分质量组合没有求到近中线恢复解，禁止外推');
    if(ok.some(q=>!q.possible))warnings.push('模型至少一处反力不为正，可能失去接触');
    const measuredPull=p.rows.slice(0,3);
    if(measuredPull.some((row,i)=>{
      const [low,high]=m.force_samples[groups[i][0]];
      return low>row.max||high<row.min;
    }))warnings.push('实测净拉力和预设磁场样例不完全吻合，模型不能代替轮压实测');
    const nominal=solve(mid(inside),mid(head),m.pitch.nominal);
    const netX=mid(inside).mx+mid(head).mx;
    const contact=d.touch.every(row=>row.every(s=>s==='contact'));
    if(!contact)warnings.push('六点正反向实测尚未全部确认持续接触');
    if(!d.checks.every(Boolean))warnings.push('还有未核实的实体条件');
    if(!d.tag.trim()||!d.notes.trim())warnings.push('请记录试件编号、配重、视频或照片编号与异常情况');
    return {measurements,p,left,nominal,netX,limits,validCorners:ok.length,corners:cases.length,
      impossible:ok.filter(q=>!q.possible).length,contact,warnings};
  }
  function demo(m,grams,extra,at,station='rear'){
    requireOk([grams,extra,at].every(Number.isFinite)&&grams>=0&&grams<=m.max_steel_g&&
      extra>=0&&extra<=100&&at>=-71&&at<=35&&['rear','center'].includes(station),'模型输入超界');
    const row=m.cases.find(p=>p.id===(station==='rear'?'moved_empty':'center_max'));
    const before=row.ballast_g,x=station==='rear'?-18.75:-11.75;
    const q=row.inside,g=q.g+grams-before+extra;
    const inside={g,mx:q.mx+(grams-before)*x+extra*at,mz:q.mz+(grams-before)*m.reference_z_mm+extra*2};
    const load={};
    for(const [id,t] of Object.entries(m.pitch))load[id]=solve(inside,row.head,t);
    return {inside,head:row.head,load};
  }
  return {blank,groups,labels,supports,contacts,checks,valid,num,scaleAxis,weigh,pull,field,support,solve,run,demo,demand,motion,driving};
})();
if(typeof module!=='undefined')module.exports=Balance;
