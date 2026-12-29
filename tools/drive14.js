/* Straight, quasi-steady samples for ONE chassis. No controller or motor commands. */
const Drive14 = (B=>{
  'use strict';
  const G=9.80665, DEG=180/Math.PI;
  const sites=['left','right','rear'],names=['左轮','右轮','后珠'];
  const fields=['contact','trial','forward_smooth_n','forward_seam_n','reverse_smooth_n','reverse_seam_n'];
  const directions=['前向力','后向力'],loads=['轻','重'];
  const gripGroups=names.slice(0,2).flatMap((site,i)=>directions.flatMap((dir,j)=>
    loads.map((load,k)=>({site,dir,load,i,j,k}))));
  const checks=[
    '同一车架、配重、轮胎、壳、地面和接缝状态。轮压记录与视频可追溯。',
    '牵引带未夹壳，电机引线开路。视频能区分三处过缝，正反向速度相近。',
    '起滑试验已扣除夹具和载台阻力，法向载荷可测，方向按壳对轮的反力填。'];
  const fail=(ok,msg)=>{if(!ok)throw Error(msg)};
  const arr=(n,m)=>Array.from({length:n},()=>Array(m).fill(''));
  const blank=()=>({schema:'wzu-drag-1',balance:null,tag:'',notes:'',forceError:'',normalError:'',
    gripError:'',roll:arr(9,4),grip:arr(24,2),checks:checks.map(()=>false)});
  function valid(d){
    const eq=(a,b)=>Array.isArray(b)?Array.isArray(a)&&a.length===b.length&&a.every((v,i)=>eq(v,b[i])):
      typeof a===typeof b;
    const ref=blank();
    return !!d&&typeof d==='object'&&!Array.isArray(d)&&d.schema===ref.schema&&
      Object.keys(ref).length===Object.keys(d).length&&
      Object.entries(ref).every(([k,x])=>Object.hasOwn(d,k)&&(k==='balance'?d[k]===null||B.valid(d[k]):eq(d[k],x)))&&
      d.notes.length<=900&&d.tag.length<=80&&!/[\n\r]/.test(d.tag)&&
      [d.forceError,d.normalError,d.gripError,...d.roll.flat(),...d.grip.flat()].every(x=>x.length<=32&&!/[\n\r]/.test(x));
  }
  function readRoll(str){
    const rows=str.replace(/^\uFEFF/,'').trim().split(/\r?\n/);
    fail(rows.length===10&&rows.shift()===fields.join(','),'需要表头和三处各 3 对，数字用英文小数点');
    const out=Array(9).fill(null);
    rows.forEach((s,i)=>{
      const [site,t,...values]=s.split(',').map(q=>q.trim());
      const j=sites.indexOf(site)*3+Number(t)-1;
      fail(j>=0&&/^[123]$/.test(t)&&!out[j]&&values.length===4,'CSV 行 '+(i+2)+' 的接触点、序号或列数有误');
      values.forEach(x=>{if(x)B.num(x,'CSV 行 '+(i+2),0,19)});
      out[j]=values;
    });
    return out;
  }
  function csv(d){
    fail(valid(d),'记录损坏');
    return [fields,...d.roll.map((r,i)=>[sites[Math.floor(i/3)],i%3+1,...r.map(x=>{if(x.trim())B.num(x,'牵引',0,19);return x.trim()})])]
      .map(r=>r.join(',')).join('\r\n')+'\r\n';
  }
  function rolling(d){
    fail(valid(d),'检查记录格式');
    const e=B.num(d.forceError,'牵引单次误差',.0001,1);
    const r=d.roll.map((row,i)=>row.map(s=>B.num(s,names[Math.floor(i/3)]+' 第 '+(i%3+1)+' 对牵引',0,19)));
    const peaks=[0,1].map(j=>{
      let top={force:-1};
      const rows=sites.map((site,i)=>{
        const [smooth,seam]=[0,1].map(k=>{
          let val=-1;
          for(let t=0;t<3;t++){
            const force=r[3*i+t][j*2+k]+e;
            val=Math.max(val,force);
            if(force>top.force)top={force,i,t,k,j};
          }
          return val;
        });
        const diff=r.slice(3*i,3*i+3).map(x=>x[2*j+1]-x[2*j]).sort((a,b)=>a-b);
        return {site,smooth,seam,delta:diff[1],least:diff[0]-2*e};
      });
      return {top,rows};
    });
    return {peaks,worst:peaks[0].top.force>=peaks[1].top.force?peaks[0].top:peaks[1].top};
  }
  // Low and high loads bound the sampled range. This assumes approximately
  // load-independent Coulomb friction within that range, never outside.
  function grips(d){
    fail(valid(d),'检查记录格式');
    const en=B.num(d.normalError,'法向读数误差',.0001,1),et=B.num(d.gripError,'切向净值误差',.0001,1);
    const records=gripGroups.map(({site,dir,load},i)=>{
      const desc=site+dir+load+'档';
      const values=d.grip.slice(3*i,3*i+3).map(([n,t])=>{
        const normal=B.num(n,desc+'法向',0,20),tangent=B.num(t,desc+'切向',0,20);
        fail(normal>en&&tangent>et,desc+' 读数未超过误差');
        return {normal,tangent,mu:(tangent-et)/(normal+en)};
      });
      const a=values.map(q=>q.normal);
      return {lo:Math.min(...a)-en,hi:Math.max(...a)+en,mu:Math.min(...values.map(q=>q.mu))};
    });
    const range=directions.map((dir,j)=>{
      const bands=[0,1].map(i=>{
        const a=records[i*4+j*2],b=records[i*4+j*2+1];
        fail(b.lo>a.hi,names[i]+dir+' 轻、重档未分开');
        return {lo:a.hi,hi:b.lo,mu:Math.min(a.mu,b.mu)};
      });
      const lo=Math.max(...bands.map(b=>b.lo)),hi=Math.min(...bands.map(b=>b.hi));
      fail(hi>lo,dir+' 两轮载荷范围没有交集');
      return {dir,lo,hi,mu:Math.min(...bands.map(b=>b.mu))};
    });
    return {records,range};
  }
  function sample(d,m){
    fail(valid(d)&&d.balance,'先载入称重文件');
    const b=d.balance,q=B.run(b,m);
    const g=B.num(b.shell,'壳重',5,5000);
    const mid=o=>({g:o.g,mx:o.x.mid*o.g,mz:o.z.mid*o.g});
    const warnings=q.warnings.slice();
    if(!d.tag.trim()||!d.notes.trim())warnings.push('补写装车批号及测量条件');
    return {inside:mid(q.measurements.inside),head:mid(q.measurements.head),shell:g,warnings,tag:b.tag};
  }
  const tire=22.5,ratio=20/16,eta=.8;
  function nominal(m,grams=m.max_steel_g,extra=0,x=0,station='rear'){
    const {inside,head}=B.demo(m,grams,extra,x,station);
    return {inside,head,shell:m.drive.shell_g,warnings:[]};
  }
  function rate(m,v){
    fail(Number.isFinite(v)&&v>=0&&v<=1,'速度超界');
    const wheel=v*1000*60*m.drive.axis.forward_lever_mm/(m.drive.outer*2*Math.PI*tire);
    return {wheel,gear:wheel*ratio};
  }
  function cap(p,m,e=0){
    fail(Number.isFinite(e)&&Math.abs(e)<=300,'偏心量超界');
    const R=m.drive.outer,h=15,a=130,r=(a*a+h*h)/(2*h),L=R+r,b=L-h,edge=Math.sqrt(h*(2*L-h));
    const req=B.demand(p.inside,p.head,m.drive,p.shell);
    const weight=req.load*G;
    const aligned=G*.001*Math.hypot(p.inside.mx+p.head.mx,p.inside.mz+p.head.mz);
    const active=Math.abs(e)<edge,X=active?Math.sqrt(edge**2-e**2):0;
    const lift=active?Math.sqrt(L**2-e**2)-b:0;
    // Limiting single contact just after leaving the floor. Ground reaction
    // on a quasi-static free assembly must be vertical. Roll sign uses +Y left.
    const pitch=weight*R*X/L,roll=active?-weight*R*e/L:0;
    return {R,h,a,r,L,b,edge,e,X,active,lift,work:weight*lift,weight,pitch,roll,
      slope:Math.atan2(X,b)*DEG,torque:Math.hypot(pitch,roll),mu:active?edge/b:0,aligned,
      speed:[.18,.30,.44,.50].map(v=>({v,...rate(m,v),ke:500*(req.load+req.rotation)*v*v}))};
  }
  function height(c,x){
    return Math.max(0,Math.sqrt(Math.max(0,c.L**2-c.e**2-x*x))-c.b);
  }
  const grid=[0,.05,.1,.15,.2,.3,.4,.8,-.05,-.1,-.15,-.2,-.3,-.4,-.7];
  // Drag is an equivalent opposing shell torque. Reverse rolling changes its
  // sign without changing the effective gravity vector caused by acceleration.
  function signedDemand(p,m,acc,drag){
    const q=B.demand(p.inside,p.head,m.drive,p.shell,acc,Math.abs(drag));
    if(drag<0){
      q.drag=drag;
      q.torque=m.drive.outer*((q.load+q.rotation)*acc+drag);
      q.traction=q.torque/(2*m.drive.axis.forward_lever_mm);
    }
    return q;
  }
  function line(p,m,acc,drag,grip=null){
    const req=signedDemand(p,m,acc,drag);
    const results=Object.values(m.pitch).map(t=>B.solve(p.inside,p.head,t,req));
    const computed=results.filter(Boolean),reasons=[];
    if(computed.length<results.length)reasons.push('缺近中线解');
    if(computed.some(q=>q.wheel<=0))reasons.push('驱动轮卸载');
    if(computed.some(q=>q.rear<=0))reasons.push('后珠卸载');
    if(computed.some(q=>q.front<=0||q.back<=0))reasons.push('外头卸载');
    if(computed.some(q=>Math.abs(q.pitch)>30))reasons.push('俯仰超 30°');
    const both=computed.length===results.length,low=k=>both?Math.min(...computed.map(q=>q[k])):null;
    const wheel=low('wheel'),max=both?Math.max(...computed.map(q=>q.wheel)):null;
    const mu=reasons.length?null:Math.max(...computed.map(q=>q.mu));
    let margin=null;
    if(mu!==null&&grip&&Math.abs(req.traction)>1e-12){
      const band=grip.range[req.traction>0?0:1];
      if(wheel<band.lo||max>band.hi)reasons.push('超出实测轮压');
      else{
        margin=band.mu*wheel-Math.abs(req.traction);
        if(margin<=0)reasons.push('起滑余量不足');
      }
    }
    return {req,results,wheel,max,rear:low('rear'),front:low('front'),back:low('back'),mu,margin,reasons,
      gear:Math.abs(req.traction)*tire/ratio/eta};
  }
  function compare(p,m,dir,peak,grip=null){
    fail([1,-1].includes(dir)&&Number.isFinite(peak)&&peak>=0&&peak<=20,'检查运动方向和牵引值');
    return grid.map(a=>{
      const freeline=line(p,m,a*dir,0,grip),loaded=peak>0?line(p,m,a*dir,peak*dir,grip):freeline;
      const reasons=[...new Set([...freeline.reasons,...loaded.reasons])];
      const pair=k=>[freeline[k],loaded[k]];
      const min=k=>pair(k).includes(null)?null:Math.min(...pair(k));
      const margins=pair('margin').filter(x=>x!==null);
      return {a,freeline,loaded,reasons,wheel:min('wheel'),rear:min('rear'),max:pair('max').includes(null)?null:Math.max(...pair('max')),
        mu:pair('mu').includes(null)?null:Math.max(...pair('mu')),gear:Math.max(...pair('gear')),
        margin:margins.length?Math.min(...margins):null};
    });
  }
  return {fields,sites,names,directions,loads,checks,gripGroups,blank,valid,rolling,grips,csv,readRoll,sample,nominal,cap,height,
    rate,line,compare,grid,tire,ratio,eta};
})(typeof module!=='undefined'?require('./head_balance.js'):Balance);
if(typeof module!=='undefined')module.exports=Drive14;
