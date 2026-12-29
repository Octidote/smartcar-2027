/* Passive tests only. No device access. Distance in mm, work in mJ and torque in mN m. */
const CrossingReview = ((L,D,B,SightModel,Face)=>{
  'use strict';
  const deg=180/Math.PI, G=9.80665;
  const check=(ok,msg)=>{if(!ok)throw Error(msg)};
  const between=(x,lo,hi,label)=>{
    check(Number.isFinite(x)&&lo<=x&&x<=hi,label+' 应在 '+lo+' 到 '+hi+' 之间');
    return x;
  };
  const stock=(free,pack,price)=>{
    for(const [n,x] of [[free,'余量'],[pack,'每包只数']]){
      check(Number.isInteger(n)&&n>=(x==='余量'?0:1)&&n<=1e6,x+' 请填有效整数');
    }
    between(price,0,1e5,'每包价格');
    check(Math.abs(100*price-Math.round(100*price))<1e-7,'整包价格请精确到分');
    const shortage=Math.max(0,2-free), packs=Math.ceil(shortage/pack);
    return {shortage,packs,yuan:packs*Math.round(price*100)/100};
  };
  function windowRange(setup,peak,limit){
    const rows=L.tripWindow(setup,peak,limit);
    // The calibrated sense-error model itself is applicable only if the full
    // predicted band is within 0.4 to 4 A.
    const basis=rows.find(r=>r.resistor_ohm===10000);
    const [a,b]=basis.static_trip_range_a.map(x=>x*basis.resistor_ohm);
    if(rows.some(r=>r.lowMargin===null||r.highMargin===null))return {rows,band:null};
    const min=b/Math.min(4,L.asNum(limit)),upper=a/L.asNum(peak);
    const max=Math.min(a/.4,upper);
    return {rows,band:{min,max,exclusive:upper<=a/.4,possible:min<max||(min===max&&upper>a/.4)}};
  }
  // Ideal IPROPI node with off-state current set to zero. This is NOT the
  // motor or a DRV8874 transient simulation. All periods start from steady off
  // except for 'periodic', which is the peak of the asymptotic periodic solution.
  function filter(r,capNF,duty,setup,stepA=1){
    between(capNF,0,100,'电容');between(duty,.01,setup.max_duty,'占空比');
    between(stepA,.4,4,'示意阶跃');
    const tau=r.resistor_ohm*capNF*.001, period=1e6/setup.hz, on=period*duty;
    if(!capNF)return {on,period,tau:null,first:null,periodic:null,cross:null};
    const first=-Math.expm1(-on/tau), periodic=first/-Math.expm1(-period/tau);
    const cross=stepA>r.nominal_trip_a?-tau*Math.log1p(-r.nominal_trip_a/stepA):null;
    return {on,period,tau,first,periodic,cross};
  }
  // Reference first pulse only. Threshold is a marker, not a limiter on the
  // reported current; the waveform is an RL extrapolation before regulation.
  function firstPulse(setup,row,duty,volts,resistance,inductance,initial=0,emf=0){
    between(duty,.01,setup.max_duty,'占空比');between(volts,1,15,'端电压');
    between(resistance,.1,100,'电阻');between(inductance,1,1e5,'电感');
    between(initial,0,4,'初始电流');between(emf,0,volts,'反电势');
    const on=1e6/setup.hz*duty,tau=inductance/resistance,dc=(volts-emf)/resistance;
    const end=initial+(dc-initial)*-Math.expm1(-on/tau);
    const [lo,hi]=row.static_trip_range_a;
    const markers=[lo,row.nominal_trip_a,hi].map(i=>{
      if(i<=initial)return {time:0,maxL:null};
      if(i>=dc)return {time:null,maxL:null};
      const ratio=-Math.log1p(-(i-initial)/(dc-initial));
      return {time:ratio*tau,maxL:resistance*on/ratio};
    });
    return {on,tau,dc,end,markers};
  }
  // Revolved, monotone polyline driven by the drawing's dimensions. The
  // radius-100 outer height is an estimate, not the 5 mm inside dimension.
  function outline(shoulder=6.8){
    between(shoulder,5.5,8,'距心 100 mm 处外表高度');
    return [...Array.from({length:21},(_,i)=>[5*i,15-(15-shoulder)*(i/20)**2]),[118,1.8],[130,1.8]];
  }
  // Max-plus convolution with the lower hemisphere. The nearest point of
  // any given radius lies on the centre azimuth, including offset passes.
  function envelope(nodes,R){
    between(R,50,300,'球半径');
    check(nodes.length>1&&nodes[0][0]===0,'轮廓缺中心');
    const lines=nodes.slice(1).map(([b,y],i)=>{
      const [a,z]=nodes[i],s=(y-z)/(b-a);
      check(Number.isFinite(b)&&b>a&&Number.isFinite(s)&&s<=0&&y>=0&&z<R,'轮廓应向外递减');
      return {a,b,z,s,h:s*R/Math.hypot(1,s)};
    });
    return rho=>{
      let height=0,grade=0,contact=null;
      for(const {a,b,z,s,h} of lines){
        const u=Math.max(a,Math.min(b,rho+h)), d=rho-u;
        if(Math.abs(d)>R)continue;
        const possible=z+s*(u-a)+Math.sqrt(Math.max(0,R*R-d*d))-R;
        if(possible>height){
          height=possible;grade=d/R;contact=u;
        }
      }
      return {height,grade,contact};
    };
  }
  function profile(nodes,R,offset){
    between(offset,-80,80,'横偏');
    const e=Math.abs(offset), at=envelope(nodes,R);
    const [radius]=nodes.at(-1), height=nodes[0][1];
    let lo=0,hi=radius+Math.sqrt(height*(2*R-height));
    for(let i=0;i<55;i++){
      const rho=(lo+hi)/2;
      if(at(rho).height>0)lo=rho;else hi=rho;
    }
    const entry=Math.sqrt(lo*lo-e*e), steps=Math.ceil(entry/.1);
    let arc=0,prev=0,maxAngle=0,maxGrade=0,maxSide=0,where=null;
    const samples=[];
    for(let i=0;i<=steps;i++){
      const x=entry*(1-i/steps),rho=Math.hypot(x,e);
      const {height,grade,contact}=at(rho);
      const side=rho?grade*e/rho:0,fore=rho?grade*x/rho:0;
      const angle=Math.atan2(fore,Math.sqrt(1-grade*grade))*deg;
      if(i)arc+=Math.hypot(entry/steps,height-prev);
      prev=height;
      if(angle>maxAngle){maxAngle=angle;where=x}
      maxGrade=Math.max(maxGrade,grade);
      maxSide=Math.max(maxSide,side);
      samples.push({x,h:height,s:arc,angle,contact});
    }
    return {entry,arc,lift:prev,maxAngle,maxGrade,maxSide,where,samples};
  }
  // Only the remaining ascent, in the same illustrative model as energy().
  // Positive distances are BEFORE the high section, not a run command.
  function ascent(curve,point){
    return {lift:Math.max(0,curve.lift-point.h),arc:Math.max(0,curve.arc-point.s)};
  }
  function residual(curve,weight,drag,K,pt,v){
    const remain=ascent(curve,pt);
    const work=weight*remain.lift+drag*remain.arc;
    return {...remain,work,diff:K-work,requiredMass:v>0?work/(500*v*v):null};
  }
  // First *sample* whose remaining work is at most K. This asks which
  // part of a recorded lift is critical, never when to change motor state.
  function balancePoint(curve,weight,drag,K,v){
    let lo=0,hi=curve.samples.length-1;
    const calc=i=>residual(curve,weight,drag,K,curve.samples[i],v);
    while(lo<hi){
      const i=(lo+hi)>>1;
      if(calc(i).diff<0)lo=i+1;else hi=i;
    }
    const pt=curve.samples[lo];
    return {x:pt.x,h:pt.h,atEntry:lo===0,previousX:lo?curve.samples[lo-1].x:null,...calc(lo)};
  }
  // Straight, level heading through the centre. One contact, vertical
  // support, two equally loaded gears, no acceleration. The bound uses
  // |head rotation - body rotation| <= 1.5 deg as in head_balance.js:
  // ||Rot(d) H-H|| <= 2 ||H|| sin(0.75 deg), independent of body pitch.
  function stress(input,model,q,center){
    const {m,scene}=input;
    const {head}=model.p;
    const T=center.budget.radialTorque+q.drag*m.drive.outer;
    const h=Math.hypot(head.mx,head.mz);
    const bound=model.cap.aligned+2*h*.001*G*Math.sin(.75/deg);
    const perSide=T*D.tire/(2*m.drive.axis.forward_lever_mm*D.eta*D.ratio);
    const motor=L.screen(m,q,model.p).rows[0];
    // Optimistic upper bound only. Allow every gram of the existing
    // ballast to occupy any point on the inner radius, even impossible
    // positions. The same check with the battery is NOT a mounting option.
    const {p}=model;
    const bx=p.station==='rear'?-18.75:-11.75,bz=-96.3+p.layers/2;
    const [ax,,az]=scene.base.battery.at;
    const slip=2*h*Math.sin(.75/deg);
    const moved=(x,z,g)=>.001*G*(Math.hypot(x,z)+slip+g*m.drive.inner);
    const ix=p.inside.mx+head.mx-p.steel*bx,iz=p.inside.mz+head.mz-p.steel*bz;
    const steelAnywhere=moved(ix,iz,p.steel);
    const steelCellAnywhere=moved(ix-q.battery*ax,iz-q.battery*az,p.steel+q.battery);
    return {shell:T,upper:bound,perSide,sampleLoad:motor.torque,steelAnywhere,steelCellAnywhere,
      ratio:D.ratio,assumedEfficiency:D.eta,motor:motor.name};
  }
  function energy(curve,m,p,q,flat,v){
    between(flat,0,2000,'入坡前平路');between(v,0,.8,'对照速度');
    const {load,rotation}=B.demand(p.inside,p.head,m.drive,p.shell);
    const weight=load*G,K=500*(load+rotation)*v*v;
    const need=weight*curve.lift+q.drag*(flat+curve.arc);
    const margin=K-need;
    const stop=curve.samples.find(d=>d.h*weight+q.drag*(flat+d.s)>K);
    const onFlat=K<q.drag*flat;
    return {v,flat,weight,rotation,K,need,margin,gravity:weight*curve.lift,
      requiredMass:v>0?need/(500*v*v):null,
      balance:balancePoint(curve,weight,q.drag,K,v),
      idealDrop:need/weight,radialTorque:weight*m.drive.outer*curve.maxGrade,
      sideTorque:weight*m.drive.outer*curve.maxSide,
      shortBy:onFlat?curve.entry+flat-K/q.drag:stop?stop.x:0,
      phase:onFlat?'入坡前耗尽':stop?'上升段耗尽':'仅够到最高点的账面功'};
  }
  const positions={rear20:['rear',20],rear23:['rear',23],center23:['center',23],
    dual20:['rear',20],center20:['center',20]};
  function assembly(input,q,key){
    check(Object.hasOwn(positions,key),'只比较已核对的试件');
    const {scene,spacer}=input,[station,height]=positions[key];
    const p=L.build(scene,L.harness(scene),q,station,height);
    if(key!=='dual20'&&key!=='center20')return p;
    // Reuse the mass ledger. Replace its original or interpolated filler
    // with the mass and centroid of the ONE common spacer at either stop.
    const old=station==='rear'?scene.fits.find(f=>f.h===height).at:[-11.75,0,-96.3+(23+height)/2];
    const next=spacer.stations[station].at,grams=spacer.solid_grams;
    for(const [j,k] of ['mx','my','mz'].entries()){
      p.inside[k]+=grams*next[j]-p.fill*old[j];
    }
    p.inside.g+=grams-p.fill;p.total+=grams-p.fill;p.fill=grams;
    p.cg=[p.inside.mx,p.inside.my,p.inside.mz].map(v=>v/p.inside.g);
    return p;
  }
  function spread(input,q,key,p){
    const samples=[L.evaluate(p,input.m,q)];
    for(const rearKit of [...new Set([Math.max(0,q.rearKit-5),q.rearKit+5])])for(const f of [.8,1.2]){
      const a={...q,feed:q.feed*f,logic:q.logic*f,control:q.control*f,rearKit};
      if(Object.entries(L.bands).some(([k,[lo,hi]])=>a[k]<lo||a[k]>hi))return null;
      samples.push(L.evaluate(assembly(input,a,key),input.m,a));
    }
    if(samples.some(s=>s.lo===null||s.reasons.length))return null;
    return Math.min(...samples.map(s=>s.lo));
  }
  function build(input,q,key='rear20'){
    const {m}=input,p=assembly(input,q,key);
    const cap=D.cap(p,m);
    const first=L.firstIssue(m,p,q),point=L.incline(m,p,q,1.5);
    // Any radius-130 cover bounded by 15 mm, with a supported 15 mm high
    // centre, must lift the centre over no more than this horizontal distance.
    const reach=cap.a+Math.sqrt(cap.h*(2*cap.R-cap.h));
    const floor=Math.atan2(cap.h,reach)*deg;
    const checkAtFloor=L.incline(m,p,q,floor);
    return {p,first,point,cap,reach,floor,checkAtFloor,spread:spread(input,q,key,p)};
  }
  function analyze(input,q,key,shoulder,offset,flat,v){
    const {m}=input,rows={};
    for(const k of Object.keys(positions))rows[k]=build(input,q,k);
    check(Object.hasOwn(rows,key),'未知配重档位');
    const {p,cap}=rows[key],nodes=outline(shoulder);
    const paths=[...new Set([0,25,40,50,Math.abs(offset)])].sort((a,b)=>a-b).map(e=>{
      const path=profile(nodes,cap.R,e), budget=energy(path,m,p,q,flat,v);
      return {e,path,budget};
    });
    const focus=paths.find(t=>t.e===Math.abs(offset));
    const smooth=D.cap(p,m,Math.abs(offset));
    const radius=Math.sqrt(smooth.L**2-offset**2);
    const smoothArc=radius*Math.atan2(smooth.X,smooth.b);
    const margin=focus.budget.K-smooth.work-q.drag*(smoothArc+flat);
    const compare=[...new Set([.15,.18,.30,.50,v])].sort((a,b)=>a-b)
      .map(s=>energy(focus.path,m,p,q,flat,s));
    return {key,rows,nodes,paths,focus,compare,stress:stress(input,rows[key],q,paths[0]),smooth:{...smooth,smoothArc,margin}};
  }
  // At any clocking of an equilateral three-port pattern, one port has
  // |y|<=r/2, and one on the selected side has y in [r/2,r]. Thus the
  // minimum of the following two bounds is valid for all clockings.
  function guarantee(offset,halfWidth,uncertainty,r=54){
    const b=Math.abs(between(offset,-80,80,'偏移量'));
    between(uncertainty,0,40,'偏移误差');between(halfWidth,0,80,'半宽');
    const bound=Math.min(b+r/2,Math.max(Math.abs(b-r/2),Math.abs(r-b)));
    return {bound,leeway:halfWidth-bound-uncertainty};
  }
  // Straight pass with a level, centred body. The section through a port is a
  // vertical ray, NOT an optical response or controller trigger prediction.
  function ports(strip,offset,clock,uncertainty){
    between(clock,0,360,'灯罩转角');
    const g=guarantee(offset,strip.dy/2,uncertainty);
    const rows=[0,120,240].map((a,i)=>{
      const x=54*Math.cos((a+clock)/deg),y=54*Math.sin((a+clock)/deg);
      const start=x-strip.x-strip.dx/2,end=x-strip.x+strip.dx/2;
      const margin=strip.dy/2-Math.abs(y-offset);
      return {id:i+1,x,y,start,end,margin,hit:margin>=-1e-9,withError:margin>=uncertainty-1e-9};
    });
    return {g,rows};
  }
  // The two pitch angles are independent snapshots. No coupled dynamics.
  function projected(strip,pitch=0){
    const theta=between(pitch,-15,15,'内车前倾')/deg;
    const x=strip.x*Math.cos(theta)+(strip.top-strip.thickness)*Math.sin(theta);
    return {...strip,x,dx:strip.dx*Math.cos(theta)};
  }
  // Necessary bound for any direct path, using the actual eight window
  // centres and generously putting the entire lamp at the highest point.
  // 'surface' additionally limits sources to the estimated cover surface.
  // For a straight affine segment the minimum occurs at an endpoint.
  function occlusion(optics,nodes,focus,headPitch=0,margin=0){
    between(headPitch,-15,15,'外头前倾');between(margin,0,10,'球面裕量');
    const {e,path}=focus,R=120;
    const lenses=SightModel.make(optics).prepare({diameter:240,center:R,height:optics.presets[240],
      light:15,pitch:headPitch,trim:0,distance:400,azimuth:0,margin})().rows;
    const rays=lenses.map(({p})=>{
      const at=Face.limit(p,R+margin,15-R);
      const k=Face.limit(p,R+margin,14-R)-at;
      return {at,k,flat:at-130,surface:Math.min(...nodes.map(([r,h])=>at+k*(15-h)-r))};
    });
    const bound=kind=>{
      // From entry to crest: decreasing centre distance, increasing lift.
      const gap=pt=>Math.hypot(pt.x,e)-Math.min(...rays.map(r=>r[kind]+r.k*pt.h));
      let l=0,h=path.samples.length;
      while(l<h){
        const j=(l+h)>>1;
        if(gap(path.samples[j])<=0)h=j;else l=j+1;
      }
      if(l===path.samples.length)return null;
      if(l===0){
        const limit=Math.min(...rays.map(r=>r[kind]));
        const x=Math.sqrt(Math.max(0,limit**2-e**2));
        return {x,h:0,s:path.entry-x,atEntry:true};
      }
      const {x,s,h:rise}=path.samples[l];
      return {x,h:rise,s,atEntry:false};
    };
    return {flat:bound('flat'),surface:bound('surface'),headPitch,margin};
  }
  function lossCase(input,z,q,v,headPitch=0,margin=0){
    const b=occlusion(input.optics,z.nodes,z.focus,headPitch,margin);
    const {path:p,budget:a}=z.focus;
    for(const kind of ['flat','surface']){
      const pt=b[kind];
      if(!pt)continue;
      const K=500*(z.rows[z.key].p.total/1000+a.rotation)*v*v;
      Object.assign(pt,residual(p,a.weight,q.drag,K,pt,v));
    }
    return b;
  }
  // All clockings sampled in 0.1 degree steps over a full repeat. Using the
  // SAME port for every error value is sufficient but not necessary.
  // At a horizontal cut above the equator, every line from a lens to a
  // ring at (r,H) meets a disk of radius t*r, t the path fraction. If
  // the WHOLE disk is inside the shell there, no direction can reach it.
  // For the remaining climb use both extremes of x and h independently.
  // At fixed height the interpolated centres and radii between consecutive
  // contour points use the same positive fractional weights, so checking
  // their endpoints suffices. A surviving lens is NOT a visibility claim.
  function cutMask(lenses,nodes,pt,crest,offset,margin=0){
    const planes=[],lifts=[pt.h,crest];
    let mask=0;
    for(const [i,p] of lenses.entries()){
      const [a,b,w]=p;
      let blocked=null;
      for(let level=0;level<=115;level+=5){
        if(level>=w)break;
        const limit=Math.sqrt((120+margin)**2-level*level)-1e-7;
        let blockedAll=true;
        for(const [r,H] of nodes){
          for(const lift of lifts){
            const t=(w-level)/(w+120+lift-H);
            const rest=limit-t*r;
            const x0=(1-t)*a,x1=x0+t*pt.x,y=(1-t)*b-t*offset;
            if(rest<=0||Math.max(x0*x0,x1*x1)+y*y>=rest*rest){
              blockedAll=false;break;
            }
          }
          if(!blockedAll)break;
        }
        if(blockedAll){blocked=level;break}
      }
      if(blocked==null)mask|=1<<i;
      planes.push(blocked);
    }
    return {mask,planes,pair:!!(mask&((mask<<1)|(mask>>7)))};
  }
  function pairCut(optics,nodes,focus,offset,headPitch,mount=0,shift=0,up=0,margin=0){
    const {path}=focus;
    check(focus.e===Math.abs(offset),'灯和球心的横向位置与所选路径不符');
    between(shift,-20,20,'桌面夹具平移');between(up,0,20,'桌面夹具抬高');
    const lenses=SightModel.make(optics).prepare({diameter:240,center:120,
      height:optics.presets[240]+up,light:15,pitch:headPitch,trim:0,shift,
      distance:400,azimuth:0,margin},mount)().rows.map(w=>w.p);
    const cut=pt=>cutMask(lenses,nodes,pt,path.lift,offset,margin);
    const crest=path.samples.at(-1);
    if(cut(crest).pair)return null;
    // One level/plane can certify each lens independently. A certified
    // region only shrinks with the remaining lift and advance to the crest.
    let low=0,high=path.samples.length-1;
    while(low<high){
      const i=(low+high)>>1;
      if(cut(path.samples[i]).pair)low=i+1;else high=i;
    }
    let {x,h,s}=path.samples[low];
    if(!low){
      let far=1500;
      check(cut({x:far,h:0}).pair,'找不到远端对照');
      for(let i=0;i<20;i++){
        const m=(x+far)/2;
        if(cut({x:m,h:0}).pair)far=m;else x=m;
      }
      s=path.entry-x;h=0;
    }
    return {x,h,s,...cut({x,h})};
  }
  // These are alternative bench poses at the SAME vehicle mass. Neither
  // the PCB shift nor a higher bracket has a mechanical fit approval.
  function mountReview(optics,z,q,v,offset,headPitch){
    const {focus,nodes}=z,{path,budget}=focus;
    between(v,0,.8,'比较速度');
    check(Math.abs(budget.v-v)<1e-9,'滑行能量和比较速度不一致');
    const positions=[
      ['直装',0,0,0],['半档',-22.5,0,0],
      ['夹具前移 10',0,10,0],['夹具抬高 10',0,0,10]
    ];
    return positions.map(([label,mount,shift,up])=>{
      const inspect=margin=>{
        const pt=pairCut(optics,nodes,focus,offset,headPitch,mount,shift,up,margin);
        return pt&&{...pt,...residual(path,budget.weight,q.drag,budget.K,pt,v)};
      };
      return {label,mount,shift,up,nominal:inspect(0),reserve:inspect(5)};
    });
  }
  function clockScan(strip,offset,err){
    const starts=[];
    for(let i=0;i<1200;i++){
      const rows=ports(strip,offset,i/10,err).rows.filter(q=>q.withError);
      if(rows.length)starts.push(Math.min(...rows.map(q=>q.start)));
    }
    return {count:starts.length,earliest:starts.length?Math.min(...starts):null,
      latest:starts.length?Math.max(...starts):null};
  }
  // Estimate the change in specific energy over measured, horizontal, equally
  // instrumented gates. Only a passive roll with no contact or rebound counts.
  function coastPair(row,weight,rotation,load){
    const vals=['width','before','beforeMs','after','afterMs','dx','dt','separation']
      .map(k=>L.asNum(row[k]));
    const [w,b,bt,a,at,dx,dt,d]=vals;
    between(w,10,300,'测速段宽度');between(dx,.01,20,'单点位置误差');
    between(dt,.01,100,'单点时间误差');between(d,100,3000,'两段中心间距');
    check(w>2*dx&&d>w+4*dx,'两段位置无法分辨');
    check([b,a,bt,at].every(v=>v>=0&&v<=3.6e6)&&a-bt>2*dt&&bt-b>2*dt&&at-a>2*dt,
      '四个过线时刻必须递增，且误差区间不能重叠');
    const speed=t=>[(w-2*dx)/(t+2*dt),(w+2*dx)/(t-2*dt)];
    const [u0,u1]=speed(bt-b),[v0,v1]=speed(at-a);
    check(u1<=2&&v1<=2,'测速超出量程，核对单位和视频帧率');
    check([load,rotation,weight].every(t=>Number.isFinite(t)&&t>0),'先核对质量');
    const k=500*(load+rotation), loss=[k*(u0*u0-v1*v1),k*(u1*u1-v0*v0)];
    const ratios=loss.flatMap(f=>[f/(d-2*dx),f/(d+2*dx)]);
    return {before:[u0,u1],after:[v0,v1],loss,
      drag:[Math.min(...ratios),Math.max(...ratios)],drop:loss.map(x=>x/weight)};
  }
  function prior(data,current){
    check(['SG-ROLL-1','SG-ROLL-2'].includes(data?.version)&&data.params&&
      typeof data.params==='object'&&!Array.isArray(data.params),'需提供电机配重页保存的原始 JSON');
    const q=L.valid(Object.fromEntries(Object.keys(L.q0).map(k=>[k,data.params[k]])));
    const amps=data.version==='SG-ROLL-2'?data.amps:['',''];
    check(Array.isArray(amps)&&amps.length===2,'电流数据缺失');
    L.tripWindow(current,...amps);
    return {q,amps};
  }
  function comparePaths(reader,Gap,pathData,gapData,model,drag){
    const {tracks,tag,grade}=L.fromPath(reader,pathData);
    const w=model.cap.weight;
    const out=tracks.map(t=>({trial:t.trial,lo:t.rise[0],hi:t.rise[1],
      peak:t.angle,first:t.points[t.above].x,workLow:w*t.rise[0],
      workScenario:Math.max(...t.energy.map(z=>1000*(w*z.rise_upper_m+drag*z.sampled_travel_upper_m)))}));
    if(!gapData)return {tag,grade,out,status:'no_record'};
    const g=Gap.analyze(gapData);
    check(gapData.setup.trim()===tag&&out.every(t=>g.rows.some(r=>r.ref===t.trial)),
      '两份记录试件和三个原始编号必须分别一致');
    if(g.status==='failed'||g.status==='unknown'){
      for(const a of out)a.mode=g.rows.find(r=>r.ref===a.trial).mode;
    }else{
      const both=reader.compareGap(pathData,reader.review(pathData),gapData);
      out.forEach((o,i)=>Object.assign(o,both[i]));
    }
    return {tag,grade,out,status:g.status};
  }
  return {outline,envelope,profile,assembly,build,windowRange,ascent,residual,balancePoint,firstPulse,energy,analyze,filter,stock,ports,guarantee,projected,occlusion,lossCase,cutMask,pairCut,mountReview,clockScan,coastPair,prior,comparePaths};
})(typeof module!=='undefined'?require('./drive_budget.js'):DriveBudget,
   typeof module!=='undefined'?require('./drive14.js'):Drive14,
   typeof module!=='undefined'?require('./head_balance.js'):Balance,
   typeof module!=='undefined'?require('./pcb2_sight.js'):Sight,
   typeof module!=='undefined'?require('./pcb2_face.js'):LampFace);
if(typeof module!=='undefined')module.exports=CrossingReview;
