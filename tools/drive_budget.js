/* C fixture sensitivity screen. All masses, loads and speed points are hypotheses. */
const DriveBudget = ((D,B)=>{
  'use strict';
  const q0={left:100,right:100,battery:80,head:80.063919,shell:427.095751344,feed:9,logic:3,control:1.8,
            slack:15,extra:0,x:-15,z:0,rearKit:20,beltKit:20,plugs:8,drag:.05,acc:.1,cap:.6,voltage:11.1,velocity:.5,yaw:1.8};
  const bands={left:[50,170],right:[50,170],battery:[40,150],head:[30,180],shell:[200,900],
    feed:[0,30],logic:[0,20],control:[0,15],slack:[0,70],extra:[0,100],x:[-85,55],z:[-65,65],
    rearKit:[0,65],beltKit:[0,65],plugs:[0,50],drag:[0,2],acc:[.01,.8],cap:[0,5],voltage:[8,12.6],velocity:[.01,.8],yaw:[0,3]};
  function valid(q){
    for(const [k,[a,b]] of Object.entries(bands)){
      if(!Number.isFinite(q[k])||q[k]<a||q[k]>b)throw Error(k+' 超出试算范围 '+a+'–'+b);
    }
    return q;
  }
  function harness(scene) {
    const wires={};
    for(const w of scene.wires){
      const row=wires[w.group]??={m:0,at:[0,0,0]};
      const metres=w.length*w.count/1000;
      row.m+=metres;
      for(let i=0;i<3;i++)row.at[i]+=metres*w.at[i];
    }
    for (const w of Object.values(wires)) w.at=w.at.map(v=>v/w.m);
    return wires;
  }
  const layer=24*22*.00785;
  function build(scene,wires,q,station,layers) {
    valid(q);
    if(!['rear','center'].includes(station)||!Number.isInteger(layers)||layers<0||layers>23)throw Error('配重不合法');
    const {base,revised}=scene,raw=base[station];
    const inside={g:raw.grams,mx:raw.moment_g_mm[0],my:raw.moment_g_mm[1],mz:raw.moment_g_mm[2]};
    function add(grams,at){
      inside.g+=grams;
      inside.mx+=grams*at[0];inside.my+=grams*at[1];inside.mz+=grams*at[2];
    }
    for(const row of revised){
      add(-row.old.grams,row.old.at);
      add(row.grams,row.at);
    }
    for(const [i,name] of ['left','right'].entries())add(q[name]-base.motors[i].grams,base.motors[i].at);
    add(q.battery-base.battery.grams,base.battery.at);
    let wireMass=0;
    for(const [key,w] of Object.entries(wires)){
      const mass=w.m*q[key]*(1+q.slack/100);
      add(mass,w.at);
      wireMass+=mass;
    }
    for(const key of ['rearKit','beltKit','plugs'])add(q[key],scene.groupsAt[key].at);
    add(q.extra,[q.x,0,q.z]);
    const at=station==='rear'?-18.75:-11.75;
    add(layers*layer,[at,0,-96.3+layers/2]);
    // Trial caps 16/18/20 use their exact solid volumes and centres. Other partial
    // stacks use interpolated mass only; there is no CAD release for those.
    const fit=station==='rear'?scene.fits.find(x=>x.h===layers):null;
    const fill=fit?.grams??(layers>0 && layers<23 ? .4537+.2693*(23-layers) : 0);
    if(layers>0){
      add(fill,fit?.at??[at,0,-96.3+(23+layers)/2]);
      add(q.cap,[-11.75,0,-84.8]);
    }
    const h=base.head;
    const head={g:q.head,mx:q.head*h.moment_g_mm[0]/h.grams,mz:q.head*h.moment_g_mm[2]/h.grams};
    const cg=[inside.mx,inside.my,inside.mz].map(v=>v/inside.g);
    return {inside,head,cg,station,layers,steel:layer*layers,wireMass,shell:q.shell,
            fill,total:inside.g+head.g+q.shell};
  }
  function evaluate(p,m,q){
    let lowest=Infinity,wheel=Infinity,rear=Infinity,head=Infinity,gear=0,mu=0,pitch=0;
    const reasons=new Set();
    const samples=[];
    for(const a of [-q.acc,0,q.acc])for(const drag of new Set([-q.drag,0,q.drag])){
      const r=D.line(p,m,a,drag);
      const units=[r.wheel,r.rear,r.front,r.back];
      const finite=units.every(Number.isFinite);
      const weakest=finite?Math.min(...units):null;
      let key=finite?['驱动轮','后珠','头前','头后'][units.indexOf(weakest)]:'无解';
      samples.push({a,drag,min:weakest,key,wheel:r.wheel,rear:r.rear,gear:r.gear,mu:r.mu});
      r.reasons.forEach(z=>reasons.add(z));
      if(finite){
        wheel=Math.min(wheel,r.wheel);
        rear=Math.min(rear,r.rear);
        head=Math.min(head,r.front,r.back);
        lowest=Math.min(lowest,weakest);
        pitch=Math.max(pitch,...r.results.map(v=>Math.abs(v.pitch)));
      }else lowest=-Infinity;
      gear=Math.max(gear,r.gear);
      if(r.mu!==null)mu=Math.max(mu,r.mu);
    }
    const n=v=>Number.isFinite(v)?v:null;
    return {p,samples,reasons:[...reasons],wheel:n(lowest)===null?null:n(wheel),rear:n(lowest)===null?null:n(rear),head:n(lowest)===null?null:n(head),lo:n(lowest),
      mu:reasons.size?null:mu,gear,pitch:lowest===-Infinity?null:pitch};
  }
  function choose(list){
    const ok=list.filter(r=>!r.reasons.length&&r.lo>0);
    const score=(r)=>Math.min(r.wheel,r.rear,r.head);
    if(!ok.length)return null;
    const best=Math.max(...ok.map(score));
    // Prefer the lightest option within 0.02 N of the best worst-case normal force.
    return ok.filter(r=>score(r)>=best-.02).sort((a,b)=>a.p.steel-b.p.steel||b.lo-a.lo)[0];
  }
  function sweep(scene,m,q){
    const wires=harness(scene);
    const list=['rear','center'].flatMap(station=>Array.from({length:24},(_,i)=>
      evaluate(build(scene,wires,q,station,i),m,q)));
    const fixture=list.filter(row=>row.p.station==='rear'&&[16,18,20,23].includes(row.p.layers));
    return {wires,list,pick:choose(list),fixture,trial:choose(fixture)};
  }

  // The four corners vary wire weights together, and the aft cluster independently.
  function sensitivity(scene,m,q,current=sweep(scene,m,q)){
    const wires=current.wires;
    const possibilities=[...new Set([Math.max(0,q.rearKit-5),q.rearKit+5])].flatMap(rearKit=>
      [.8,1.2].map(f=>({...q,feed:q.feed*f,logic:q.logic*f,control:q.control*f,rearKit})));
    if(possibilities.some(k=>Object.entries(bands).some(([name,[a,b]])=>k[name]<a||k[name]>b))){
      return {rows:[],trial:null,range:false};
    }
    const rows=[...current.fixture,current.list[47]].map(r=>{
      const cases=[r,...possibilities.map(v=>evaluate(build(scene,wires,v,r.p.station,r.p.layers),m,v))];
      const lost=cases.some(a=>a.lo===null);
      return {p:r.p,lo:lost?null:Math.min(...cases.map(a=>a.lo)),cases,
              reasons:[...new Set(cases.flatMap(a=>a.reasons))],
              wheel:lost?null:Math.min(...cases.map(a=>a.wheel)),
              head:lost?null:Math.min(...cases.map(a=>a.head)),
              rear:lost?null:Math.min(...cases.map(a=>a.rear)),
              mu:cases.some(a=>a.mu===null)?null:Math.max(...cases.map(a=>a.mu))};
    });
    return {rows,trial:choose(rows.slice(0,4)),range:true};
  }
  const motors=[
    {name:'1285 · 21.3∶1',free:399,rated:280,kgcm:.67,amps:.33,stall:1.5,box:19},
    {name:'1260 · 21.3∶1',free:280,rated:220,kgcm:.50,amps:.45,stall:1.3,box:19},
    {name:'1285 · 35∶1',free:242,rated:175,kgcm:1.10,amps:.33,stall:1.5,box:21}
  ];
  function speeds(m,v,yaw){
    const straight=D.rate(m,v).gear;
    const turn=D.ratio*60*Math.abs(yaw*m.drive.axis.spin_lever_mm)/(2*Math.PI*D.tire);
    return {straight,turn,fast:straight+turn,slow:straight-turn};
  }
  function screen(m,q,p){
    const demand=speeds(m,q.velocity,q.yaw);
    const cap=D.cap(p,m);
    const single=cap.torque*D.tire/(2*m.drive.axis.forward_lever_mm*D.eta*D.ratio);
    const rows=motors.map(motor=>{
      const torque=motor.kgcm*98.0665;
      // Transparent derating scenario. A rated point is not a measured curve.
      const low12=motor.rated*.90;
      const lower=low12*Math.min(1,q.voltage/12);
      return {...motor,torque,low12,lower,straight:lower-demand.straight,turn:lower-demand.fast,
        atCruise:lower-speeds(m,.3,0).fast,atCross:lower-speeds(m,.18,0).fast};
    });
    return {cap,single,rows,demand};
  }
  // Energy comparison only. Coast from the flat, with the mass distribution
  // held level. The shell centre follows a radius L (not the lamp radius).
  // All distances below are mm. 1 N mm = 1 mJ. No speed is commanded.
  function coast(m,p,q,study=null){
    valid(q);
    const c=D.cap(p,m);
    const {load,rotation}=B.demand(p.inside,p.head,m.drive,p.shell);
    const alpha=Math.atan2(c.X,c.b),arc=c.L*alpha;
    const kinetic=v=>500*(load+rotation)*v*v;
    function sample(v,lead){
      const K=kinetic(v),atEntry=K-q.drag*lead;
      const residual=atEntry-c.work-q.drag*arc;
      const state={speed_mps:v,flat_mm:lead,initial_mJ:K,at_crest_margin_mJ:residual};
      if(atEntry<=0){
        const rest=lead-K/q.drag;
        return {...state,phase:'flat',remaining_mm:c.X+Math.max(0,rest),rise_mm:0};
      }
      if(residual>=0)return {...state,phase:'crest',remaining_mm:0,rise_mm:c.h};
      // Parameter t increases from 0 to alpha. Gravitational work and
      // constant resistance are non-decreasing on this interval.
      const lift=t=>2*c.L*Math.sin(alpha-t/2)*Math.sin(t/2);
      let lo=0,hi=alpha;
      for(let i=0;i<55;i++){
        const t=(lo+hi)/2;
        if(c.weight*lift(t)+q.drag*c.L*t<=atEntry)lo=t;else hi=t;
      }
      return {...state,phase:'slope',remaining_mm:c.L*Math.sin(alpha-lo),rise_mm:lift(lo)};
    }
    const rows=[...new Set([.18,.30,q.velocity])].sort((a,b)=>a-b)
      .flatMap(v=>[0,100].map(d=>sample(v,d)));
    // For real footage the reference is the first measured point of each
    // pass, not the ideal entry above. No inter-frame trajectory is inferred.
    const tracks=(study?.tracks??[]).map(t=>{
      const points=t.energy.map(a=>1000*(c.weight*a.rise_upper_m+q.drag*a.sampled_travel_upper_m));
      const peak=Math.max(...points);
      return {trial:t.trial,lower_mJ:c.weight*t.rise[0],scenario_mJ:peak,
              index:points.indexOf(peak)+1};
    });
    return {entry_mm:c.X,arc_mm:arc,lift_work_mJ:c.work,arc_drag_mJ:q.drag*arc,
            mass_kg:load,shell_equivalent_kg:rotation,rows,tracks};
  }

  // Quasi-static forward climb only. Never mix plane and grade acceleration.
  // A lost contact invalidates the requested equilibrium, not all motion.
  function incline(m,p,q,degrees){
    if(!Number.isFinite(degrees)||degrees<0||degrees>=90)throw Error('坡角范围错误');
    const sine=Math.sin(degrees*Math.PI/180);
    if(sine>=1)throw Error('坡角过陡，请复核取点');
    const req=B.demand(p.inside,p.head,m.drive,p.shell,0,q.drag,sine);
    const results=Object.values(m.pitch).map(t=>B.solve(p.inside,p.head,t,req));
    const lost=results.some(t=>!t);
    const low=k=>lost?null:Math.min(...results.map(row=>row[k]));
    const reason=lost?'缺近中线解':low('wheel')<=0?'驱动轮卸载':low('rear')<=0?'后珠卸载':
      Math.min(low('front'),low('back'))<=0?'外头卸载':
      results.some(r=>Math.abs(r.pitch)>30)?'俯仰超 30°':'还须实测抓地';
    return {degrees,wheel:low('wheel'),rear:low('rear'),reason,torque:req.torque,
      mu:lost||results.some(t=>!t.possible||Math.abs(t.pitch)>30)?null:Math.max(...results.map(t=>t.mu)),
      gear:Math.abs(req.traction)*D.tire/D.ratio/D.eta};
  }
  function firstIssue(m,p,q){
    // Never interpolate an isolated boundary or assume global monotonicity.
    for(let i=0;i<=120;i++){
      const point=incline(m,p,q,i/10);
      if(point.mu===null)return point;
    }
    return null;
  }
  function fromPath(pathReader,data){
    if(!data||data.practice!==false)throw Error('请读取侧拍页保存的真实取点进度，练习和摘要不可代替');
    const view=pathReader.review(data);
    return {tag:data.tag.trim(),grade:view.grade,tracks:view.tracks};
  }
  // Compares a documented measurement window with the Python-computed
  // static bands. Even a match is not a safe instantaneous current limit.
  function tripWindow(current,peak,ceiling){
    const input=[peak,ceiling].map(v=>{
      if(typeof v!=='string'||v.length>24||/[\r\n\t]/.test(v))throw Error('请核对电流字段');
      if(!v.trim())return null;
      const n=asNum(v);
      if(n<=0||n>4)throw Error('请填大于 0 且不超过 4 A 的电流，超出范围请重新核对功率级');
      return n;
    });
    const [p,c]=input;
    if(p!==null&&c!==null&&p>=c)throw Error('所需峰值不小于允许上限，暂时没有可用窗口');
    return current.candidates.map(k=>{
      const [lo,hi]=k.static_trip_range_a;
      const lowMargin=p===null?null:lo-p,highMargin=c===null?null:c-hi;
      const state=input.includes(null)?'待补数据':lowMargin<=0&&highMargin<0?'两端均超界':
        highMargin<0?'上端超限':lowMargin<=0?'起转余量不足':'仅静态相容';
      return {...k,lowMargin,highMargin,state};
    });
  }
  function cents(v){
    if(String(v).length>12)throw Error('金额字段过长');
    const x=String(v).trim();
    if(x==='')return null;
    if(!/^\d{1,5}(?:\.\d{1,2})?$/.test(x))throw Error('金额请填非负数，最多两位小数');
    return Math.round(Number(x)*100);
  }
  function quotes(unit,first,second,budget){
    const [a,b,c,limit]=[unit,first,second,budget].map(cents);
    const once=a===null||b===null?null:a+b;
    const together=once===null?null:once+a;
    const apart=together===null||c===null?null:together+c;
    const maxEach=b===null||limit===null||limit<b?null:Math.floor((limit-b)/2);
    const delta=together===null||limit===null?null:together-limit;
    return {once,together,apart,maxEach,delta};
  }
  function asNum(s){
    if(!['string','number'].includes(typeof s)||!String(s).trim()||
       !/^-?(?:\d+\.?\d*|\.\d+)$/.test(String(s).trim())||!Number.isFinite(Number(s)))throw Error('请填有限十进制数，空白项不按零处理');
    return Number(s);
  }
  // Unwrapped side-view angles in degrees, shell and wheel BOTH relative to
  // the chassis. User normalises signs to forward travel on each side.
  // Opposite camera viewpoints reverse the apparent sense of rotation.
  function rolling(m,row){
    if(!Array.isArray(row)||row.length!==4)throw Error("核对读数列数");
    const v=row.map((x,i)=>(i===1||i===2)&&typeof x==='string'&&!x.trim()?null:asNum(x));
    const wheels=v.slice(1,3).filter(x=>x!==null);
    if(!wheels.length)throw Error('请至少填一侧轮角');
    if(Math.abs(v[0])>360||wheels.some(x=>Math.abs(x)>3600)||v[3]<=0||v[3]>10)
      throw Error('记录每段不超过一圈球壳，标记读数误差应大于 0 且不超过 10°');
    const [shell,l,r,error]=v;
    const lever=m.drive.axis.forward_lever_mm,expected=shell*lever/D.tire;
    const band=2*error*(lever/D.tire+1);
    const consistent=wheels.every(x=>Math.abs(x-expected)<=band);
    let note='与直线滚动相容，仍需检查视频';
    if(Math.abs(shell)<=2*error)note='相对壳角不足，换较长片段';
    else if(wheels.some(x=>Math.abs(x)<=2*error))note='有轮未见转动，检查卡滞或读数';
    else if(wheels.some(x=>x*shell<0))note='方向相反，查标记与正向约定';
    else if(!consistent)note='轮壳行程不符，复查滑移、视差和轮径';
    return {expected,band,delta:[l,r].map(x=>x===null?null:x-expected),note,
      single:wheels.length===1,side:l===null?'仅右轮，':r===null?'仅左轮，':'',
      usable:consistent&&Math.abs(shell)>2*error&&wheels.every(x=>x*shell>0&&Math.abs(x)>2*error)};
  }
  return {q0,bands,valid,harness,layer,build,evaluate,choose,sweep,sensitivity,speeds,screen,coast,tripWindow,quotes,asNum,rolling,incline,firstIssue,fromPath};
})(typeof module!=='undefined'?require('./drive14.js'):Drive14,
   typeof module!=='undefined'?require('./head_balance.js'):Balance);
if(typeof module!=='undefined')module.exports=DriveBudget;
