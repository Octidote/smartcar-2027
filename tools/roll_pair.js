/* Differential, passive rolling experiment. Same chassis-forward travel on
 * both passes. Turn the whole rig around, not the drive shaft. No power.
 * Horizontal camera view rectified to distances measured ALONG a straight board.
 */
const RollPair = (L=>{
  'use strict';
  const G=9.80665,check=(b,t)=>{if(!b)throw Error(t)};
  const num=(v,a,b,t)=>{
    const n=L.asNum(v);
    check(n>=a&&n<=b,t+' 应在 '+a+' 到 '+b+' 之间');return n;
  };
  const text=(s,n)=>typeof s==='string'&&s.length<=n&&!/[\x00-\x1f]/.test(s);
  const plus=(x,y)=>[x[0]+y[0],x[1]+y[1]];
  const minus=(x,y)=>[x[0]-y[1],x[1]-y[0]];
  const mul=(x,y)=>{
    const vals=x.flatMap(a=>y.map(b=>a*b));
    return [Math.min(...vals),Math.max(...vals)];
  };
  const div=(x,y)=>{check(y[0]>0,'分母区间含零');return mul(x,[1/y[1],1/y[0]])};
  const point=x=>[x,x],band=(x,e)=>[x-e,x+e],center=x=>(x[0]+x[1])/2;
  const intersection=arr=>[Math.max(...arr.map(q=>q[0])),Math.min(...arr.map(q=>q[1]))];
  const span=arr=>[Math.min(...arr.map(q=>q[0])),Math.max(...arr.map(q=>q[1]))];
  const vars={length:'1000',rise:'',spacing:'200',dh:'',dl:'',dx:'',dt:'',weight:'',dw:'',tag:'',basis:''};
  const blank=()=>({version:'SG-RAMP-1',setup:{...vars},confirmed:false,rows:Array.from({length:6},()=>({ref:'',t:['','','']}))});
  const blankRow=r=>!r.ref.trim()&&r.t.every(v=>!v.trim());
  function checkedFile(d){
    check(d?.version==='SG-RAMP-1'&&typeof d.confirmed==='boolean'&&d.setup&&
      Array.isArray(d.rows)&&d.rows.length===6,'请用往返页保存的六行记录');
    const setup={};
    for(const k of Object.keys(vars)){
      const s=d.setup[k];check(text(s,['tag','basis'].includes(k)?180:24),'往返参数格式有误');
      setup[k]=s;
    }
    const rows=d.rows.map(r=>{
      check(text(r?.ref,90)&&Array.isArray(r?.t)&&r.t.length===3&&r.t.every(s=>text(s,24)),'检查三条线的时刻');
      return {ref:r.ref,t:r.t.slice()};
    });
    return {version:d.version,setup,confirmed:d.confirmed,rows,physical_validation:false,power_approved:false};
  }
  function setup(s){
    const length=num(s.length,450,3000,'板长'),rise=num(s.rise,.5,40,'端点实测高差');
    const spacing=num(s.spacing,80,500,'相邻线距'),dx=num(s.dx,.01,10,'单条线位置误差');
    const dt=num(s.dt,.01,80,'单次计时误差'),dh=num(s.dh,.01,10,'高差误差');
    const dl=num(s.dl,.01,20,'板长误差'),mass=num(s.weight,500,4000,'实称质量');
    const dw=num(s.dw,.01,100,'称重误差');
    check(length-dl>2*spacing+4*dx&&rise>dh,'板长不足或高差无法分辨');
    const sine=div(band(rise,dh),band(length,dl));
    check(sine[1]<=.02,'只用于实测倾斜不超过 2% 的缓坡');
    const weight=mul(band(mass,dw),point(G/1000));
    return {sine,weight,mass,spacing,dx,dt};
  }
  // Two equal spatial intervals, unequal durations. Under constant net
  // acceleration the interval means equal the speeds at *temporal* midpoints.
  function pass(times,settings){
    const {spacing:w,dx,dt}=settings;
    const [a,b,c]=times.map(x=>num(x,0,3.6e6,'过线时刻'));
    const X=band(w,2*dx),t=band(b-a,2*dt),u=band(c-b,2*dt);
    check(t[0]>0&&u[0]>0,'请按前进顺序填时刻，误差不能重叠');
    const v1=div(X,t),v2=div(X,u),elapsed=band(c-a,2*dt);
    const acc=div(mul(minus(v2,v1),point(2000)),elapsed);
    const mean=div(band(2*w,2*dx),elapsed);
    check(Math.max(v1[1],v2[1])<=1,'只对照低速慢滚，检查视频时间单位');
    const start=minus(v1,mul(acc,mul(t,point(.0005))));
    const end=plus(v2,mul(acc,mul(u,point(.0005))));
    check(start[0]>0&&end[0]>0,'可能中途停住，检查时刻、速度变化和误差');
    return {v1,v2,mean,acc};
  }
  function pair(down,up,settings){
    const {sine,weight}=settings;
    const ad=down.acc,au=up.acc;
    const delta=minus(ad,au),sum=plus(ad,au);
    const ratio=div(down.mean,up.mean);
    check(ratio[0]>=.90&&ratio[1]<=1.10,'两轮平均速度含误差相差超过 10%，请匹配同档视频');
    check(delta[0]>0,'加速度差含零，无法把等效质量与阻力分开');
    const effective=div(mul(mul(weight,sine),point(2)),delta);
    // A positive dissipative force must oppose both directions.
    const drag=mul(mul(effective,sum),point(-.5));
    check(drag[1]>=0,'算出负损耗，检查手推、风、坡向、摆动和打滑');
    const mass=div(weight,point(G));
    check(effective[1]>=mass[0],'等效质量小于实重，检查打滑和姿态变化');
    return {down,up,effective,drag};
  }
  function predict(band,weight,path,lead,v){
    check([path?.lift,path?.arc,lead,v].every(x=>Number.isFinite(x)&&x>=0),'过灯输入无效');
    const kinetic=mul(band.effective,point(500*v*v));
    const needed=plus(mul(weight,point(path.lift)),mul(band.drag,point(path.arc+lead)));
    const margin=minus(kinetic,needed);
    return {kinetic,needed,margin,
      result:margin[1]<0?'即使取有利端，也有能量缺口':margin[0]<=0?'区间包含零，不能区分':'仅在假设内有账面余量'};
  }
  function analyze(raw){
    const d=checkedFile(raw),s=setup(d.setup),refs=new Set(),pairs=[];
    check(d.confirmed&&d.setup.tag.trim()&&d.setup.basis.trim(),'写明试件和误差依据，确认测试条件');
    d.rows.forEach((row,i)=>{
      if(blankRow(row))return;
      const ref=row.ref.trim().normalize('NFKC').toLowerCase();
      check(ref&&!refs.has(ref),'第 '+(i+1)+' 段视频编号为空或重复');refs.add(ref);
    });
    for(let i=0;i<6;i+=2){
      const two=d.rows.slice(i,i+2);
      if(two.every(blankRow))continue;
      try{
        check(two.every(a=>!blankRow(a)),'同一对需要下坡和上坡');
        const [down,up]=two.map(r=>pass(r.t,s));
        pairs.push({index:i/2+1,...pair(down,up,s)});
      }catch(e){throw Error('第 '+(i/2+1)+' 对，'+e.message)}
    }
    check(pairs.length,'还没有往返记录');
    const out={pairs,s,physical_validation:false,power_approved:false};
    if(pairs.length!==3)return {...out,status:'partial'};
    const velocities=pairs.flatMap(p=>[p.up.mean,p.down.mean]);
    const speeds=span(velocities);
    const masses=pairs.map(p=>p.effective),forces=pairs.map(p=>p.drag);
    const effective=span(masses),drag=span(forces);
    if(speeds[1]>speeds[0]*1.1)return {...out,status:'speed'};
    for(const a of [masses,forces]){
      const [l,h]=intersection(a);
      if(l>h)return {...out,status:'spread'};
    }
    if(drag[0]<=0||effective[0]<s.weight[1]/G)return {...out,status:'uncertain'};
    return {...out,status:'bounded',effective,drag,speeds,mean:center(speeds)};
  }
  function compare(result,model,z,lead,v,light=null){
    check(result.status==='bounded','只有三对可比的读数才能带入');
    check(model.p.total>=result.s.weight[0]*1000/G-1e-6&&model.p.total<=result.s.weight[1]*1000/G+1e-6,
      '实重和配重页整车质量不一致，先核实配置');
    const min=result.speeds[1]/1.1,max=result.speeds[0]*1.1;
    check(v>=min&&v<=max,'比较速度超出全部往返读数的共同 ±10% 对照范围');
    const path=z.focus.path,fromStart=predict(result,result.s.weight,path,lead,v);
    if(light){
      fromStart.later={};
      for(const k of ['flat','surface','straight','half']){
        const pt=light[k];
        if(!pt)continue;
        const rest={lift:path.lift-pt.h,arc:path.arc-pt.s};
        fromStart.later[k]=predict(result,result.s.weight,rest,0,v);
      }
    }
    return fromStart;
  }
  return {blank,vars,checkedFile,setup,pass,pair,analyze,predict,compare};
})(typeof module!=='undefined'?require('./drive_budget.js'):DriveBudget);
if(typeof module!=='undefined')module.exports=RollPair;
