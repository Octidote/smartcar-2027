/* Flat floor only. All calibrated positions are in mm, angles in radians. */
function Overhead(geom) {
  'use strict';
  const tau=2*Math.PI,rad=Math.PI/180;
  const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
  const ok=(v,s)=>{if(!v)throw Error(s)};
  const dec=(s,key,lo,hi)=>{
    ok(typeof s==='string'&&s.length<=32&&/^-?(?:\d+\.?\d*|\.\d+)$/.test(s.trim())&&+s>=lo&&+s<=hi,
      key+' 请填 '+lo+' 到 '+hi+' 的十进制数');
    return +s;
  };
  const dims=[
    ['ax','A 的 X',-20000,20000],['ay','A 的 Y',-20000,20000],
    ['w','A 到 B 宽',300,20000],['h','A 到 D 高',300,20000],
    ['ex','E 相对 A 的 X',1,20000],['ey','E 相对 A 的 Y',1,20000],
    ['fx','F 相对 A 的 X',1,20000],['fy','F 相对 A 的 Y',1,20000],
    ['cx','镜头垂足 X',-20000,20000],['cy','镜头垂足 Y',-20000,20000],
    ['H','镜头离地高度',500,10000],['D','实测球外径',180,290],
    ['plane','地面复核误差',.01,30],['rim','轮廓最大残差',.01,15],
    ['bodyH','车架标志离地',1,290],['bodyL','车架标志间距',24,280],
    ['headH','头部标志离地',110,380],['headL','头部标志间距',20,220],
    ['span','间距允许偏差',.01,20],['posErr','球心总余量',.01,80],
    ['bodyErr','车架总余量 °',.01,20],['headErr','头部总余量 °',.01,20],
    ['timeErr','单帧时间余量 ms',.01,300],['zero','静态安装偏角 °',-180,180]];
  const keys=dims.map(q=>q[0]),conditions=['static','straight','left','right','reverse','stop','crossing'];
  const names=['静止','前进','左转','右转','倒退','停止','过灯'];
  const blank=()=>({schema:'wzu-overhead-1',practice:false,file:'',width:0,height:0,duration:0,
    run:'',condition:'static',source:'',notes:'',verified:false,cal:Object.fromEntries(keys.map(k=>[k,''])),
    ref:[],refTime:null,frames:[]});
  const safe=(q,n)=>typeof q==='string'&&q.length<=n&&!/[\x00-\x1f]/u.test(q);
  const fields=(q,ks)=>!!q&&typeof q==='object'&&!Array.isArray(q)&&Object.keys(q).length===ks.length&&ks.every(k=>Object.hasOwn(q,k));
  const pixel=(p,d)=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)&&
    p[0]>=0&&p[0]<d.width&&p[1]>=0&&p[1]<d.height;
  const timing=(d,t)=>Number.isSafeInteger(t)&&t>=0&&t<=d.duration;
  function validate(d) {
    const issue='视频记录格式或范围错误';
    ok(fields(d,Object.keys(blank()))&&d.schema==='wzu-overhead-1'&&typeof d.practice==='boolean'&&typeof d.verified==='boolean'&&
      safe(d.file,260)&&safe(d.run,64)&&safe(d.source,160)&&safe(d.notes,640)&&conditions.includes(d.condition)&&
      [d.width,d.height,d.duration].every(x=>Number.isSafeInteger(x)&&x>0)&&d.width<=9000&&d.height<=9000&&d.width*d.height<=36000000&&
      d.duration<=86400000&&fields(d.cal,keys)&&keys.every(k=>safe(d.cal[k],32)),issue);
    ok(Array.isArray(d.ref)&&d.ref.length<=6&&d.ref.every(p=>pixel(p,d))&&
      (d.ref.length?timing(d,d.refTime):d.refTime===null)&&Array.isArray(d.frames)&&d.frames.length<=1200&&
      (d.ref.length===6||d.frames.length===0),issue);
    let prev=-1;
    for(const q of d.frames) {
      ok(fields(q,['ms','rim','marks'])&&timing(d,q.ms)&&q.ms>prev&&Array.isArray(q.rim)&&q.rim.length>=8&&
        q.rim.length<=96&&Array.isArray(q.marks)&&q.marks.length===4&&q.rim.concat(q.marks).every(p=>pixel(p,d)),issue);
      prev=q.ms;
    }
  }
  function fit(d){
    const t=Object.fromEntries(dims.map(([key,title,a,b])=>[key,dec(d.cal[key],title,a,b)]));
    const {ax,ay,w,h,ex,ey,fx,fy,H,D,plane,headH,bodyH,span,bodyL,headL}=t;
    ok(bodyH<D&&headH>D/2&&headH<H*.8&&span<Math.min(bodyL,headL)*.25,'检查标记高度、间距及偏差');
    ok(t.bodyErr+t.headErr<=30,'两个总角度余量之和应不超过 30°');
    const dims0=geom.rectangle(w,h,ex,ey,fx,fy).map(([x,y])=>[x+ax,y+ay]);
    const base=geom.fit(d.ref,dims0,plane);
    const at=(p,z)=>{
      const [x,y]=base.project(...p);
      return [x+(t.cx-x)*z/H,y+(t.cy-y)*z/H];
    };
    return {...t,R:D/2,at,project:base.project,err:base.err};
  }
  // Each observed contour point defines a ray. A tangent ray is exactly R
  // away from the sphere centre. Fix Z = R. Fit X,Y by Gauss-Newton.
  function centre(c,rim){
    ok(Array.isArray(rim)&&rim.length>=8&&rim.length<=96,'至少 8 个轮廓点');
    const {R,cx,cy,H}=c,z=R-H;
    const rays=rim.map(p=>{
      const [u,v]=c.project(...p),K=Math.hypot(u-cx,v-cy,H);
      return [(u-cx)/K,(v-cy)/K,-H/K];
    });
    let x=0,y=0;
    for(const [u,v,w] of rays){x+=u*z/w;y+=v*z/w}
    x/=rays.length;y/=rays.length;
    for(let i=0;i<22;i++){
      let A=0,B=0,C=0,U=0,V=0,peak=0,total=0;
      const angles=[];
      for(const [u,v,w] of rays){
        const k=u*x+v*y+w*z,dx=x-u*k,dy=y-v*k,dz=z-w*k;
        const l=Math.hypot(dx,dy,dz),a=dx/l,b=dy/l,e=l-R;
        ok(k>0&&l>1e-6&&Number.isFinite(e),'所选边缘无法定位');
        angles.push(Math.atan2(dy,dx));
        A+=a*a;B+=a*b;C+=b*b;U+=a*e;V+=b*e;
        peak=Math.max(peak,Math.abs(e));total+=e*e;
      }
      const den=A*C-B*B;
      ok(den>.014*(A+C)**2,'轮廓分布过窄');
      const sx=(B*V-C*U)/den,sy=(B*U-A*V)/den;
      if(Math.hypot(sx,sy)<1e-7){
        angles.sort((a,b)=>a-b);
        const gap=Math.max(...angles.map((v,i)=>(angles[i+1]??angles[0]+tau)-v));
        ok(gap<=100*rad,'轮廓缺口超过 100°，请沿四周重新选点');
        ok(peak<=c.rim,'外缘最大残差 '+peak.toFixed(2)+' mm，检查反光、球径、机位或是否离开平地');
        ok(x+cx>=c.ax&&x+cx<=c.ax+c.w&&y+cy>=c.ay&&y+cy<=c.ay+c.h,'球心在定标矩形外');
        return {x:x+cx,y:y+cy,z:R,peak,rms:Math.sqrt(total/rays.length),gap:gap/rad};
      }
      x+=sx;y+=sy;
    }
    throw Error('球心没收敛，重选外轮廓');
  }
  function angle(c,p,q,height,span,name){
    const [x,y]=c.at(p,height),[u,v]=c.at(q,height);
    const length=Math.hypot(u-x,v-y);
    ok(Math.abs(length-span)<=c.span,name+' 标志间距 '+length.toFixed(2)+' mm 超差，检查高度、姿态和遮挡');
    return {length,angle:Math.atan2(v-y,u-x),mid:[(x+u)/2,(y+v)/2]};
  }
  function frame(c,q){
    const pos=centre(c,q.rim);
    const [r,l,rear,front]=q.marks;
    const carrier=angle(c,r,l,c.bodyH,c.bodyL,'车架'),outside=angle(c,rear,front,c.headH,c.headL,'头部');
    for(const t of [carrier,outside])ok(Math.hypot(t.mid[0]-pos.x,t.mid[1]-pos.y)<c.R,'方向标志疑似选错球体');
    const body=wrap(carrier.angle-Math.PI/2),head=outside.angle;
    return {...pos,ms:q.ms,body,head,error:wrap(head-body-c.zero*rad),carrier,outside};
  }
  function between(p,q,c){
    const yaw=wrap(q.body-p.body),t=(q.ms-p.ms)*.001;
    ok(t>0&&Math.abs(yaw)<Math.PI/2,'相邻帧不递增或转向达 90°，加密取点并查左右');
    ok(Math.abs(wrap(q.head-p.head))<Math.PI/2,'相邻头部转角达 90°，加密取点并查前后');
    const h=p.body+yaw/2,dx=q.x-p.x,dy=q.y-p.y,dist=Math.hypot(dx,dy);
    const err=2*c.posErr+2*dist*Math.sin(c.bodyErr*rad/2);
    return {t,yaw,dx,dy,dist,forward:dx*Math.cos(h)+dy*Math.sin(h),left:dy*Math.cos(h)-dx*Math.sin(h),err};
  }
  function review(d){
    validate(d);
    const c=fit(d),rows=d.frames.map(q=>frame(c,q));
    ok(rows.length>=3,'至少记录三个时刻');
    const steps=rows.slice(1).map((q,i)=>between(rows[i],q,c));
    const yaw=steps.reduce((v,q)=>v+q.yaw,0),left=steps.reduce((v,q)=>v+q.left,0);
    const turn=steps.reduce((v,q)=>v+Math.abs(q.yaw),0);
    const first=rows[0],last=rows.at(-1);
    const tracking=Math.max(...rows.map(q=>Math.abs(q.error)))/rad;
    return {c,rows,steps,yaw,left,turn,tracking,leftErr:steps.reduce((v,q)=>v+q.err,0),
      separation:Math.hypot(last.x-first.x,last.y-first.y),peak:Math.max(...rows.map(q=>q.peak)),
      maxGap:Math.max(...steps.map(z=>z.t)),timeOverlap:steps.some(z=>z.t*1000<=2*c.timeErr)};
  }
  // Constant pitch about +Y (nose down). +X is forward, +Y is left.
  // theta = carrier yaw, k = shell spin / carrier yaw. No ground slip.
  // alpha=0 constrains lateral travel to zero. alpha=1 imposes zero axial
  // scrub under the stated assumptions. Neither is a steering command.
  function pivot(theta,pitch,k,alpha,deltaPitch=0){
    ok([theta,pitch,k,alpha,deltaPitch].every(Number.isFinite)&&Math.abs(theta)<=tau&&Math.abs(pitch)<=30*rad&&
      Math.abs(deltaPitch)<=60*rad&&Math.abs(k)<=2&&alpha>=0&&alpha<=1,'检查转向对照条件');
    const R=120,r=118,Y=36,X=20,A=Math.sqrt(r*r-Y*Y),beta=Math.asin(X/A)-pitch;
    const c=Math.cos(beta),s=Math.sin(beta),relative=(1-k)*theta;
    const arm=-R*Math.tan(beta)*(1-k)*alpha;
    const left=arm*theta,drag=r*(c*left/R+s*relative);
    const halfDiff=Y*(c*relative-s*left/R);
    return {theta,pitch,k,alpha,arm,left,drag,halfDiff,dx:arm*(Math.cos(theta)-1),dy:arm*Math.sin(theta),
      forwardScale:A/R,apparentArm:Y*(c*(1-k)-s*arm/R),pitchError:-R*deltaPitch};
  }
  const videoFields=['video_ms','video_margin_ms','x_m','y_m','heading_rad','position_margin_m','heading_margin_rad'];
  const headFields=['run','condition','time_ms','head_deg','body_deg','margin_deg','source'];
  function exportsCSV(d){
    const a=review(d),c=a.c;
    ok(!d.practice,'练习记录不能输出实测 CSV');
    ok(d.verified&&d.condition!=='crossing','需要确认平地和误差条件。过灯时不能使用平地球心算法');
    ok(!a.timeOverlap,'相邻帧的时间区间重叠，核对时间误差与取点间隔');
    ok(c.posErr>=Math.max(a.peak,c.err),'球心余量小于现有复核偏差');
    for(const v of [d.run,d.source])ok(v.trim()&&!/^[=+\-@]/.test(v.trim()),'填写编号与视频来源，避免以公式符号开头');
    const clean=v=>typeof v==='string'?'"'+v.trim().replaceAll('"','""')+'"':String(+v.toFixed(10));
    const csv=(header,rows)=>header.join(',')+'\r\n'+rows.map(r=>r.map(clean).join(',')).join('\r\n')+'\r\n';
    return {video:csv(videoFields,a.rows.map(p=>[p.ms,c.timeErr,p.x/1000,p.y/1000,p.body,c.posErr/1000,c.bodyErr*rad])),
      head:csv(headFields,a.rows.map(p=>[d.run,d.condition,p.ms,Math.max(-180,Math.min(180,p.head/rad)),
        Math.max(-180,Math.min(180,p.body/rad)),c.headErr+c.bodyErr,d.source]))};
  }
  function example(){
    const d={...blank(),practice:true,width:1120,height:760,duration:1800,file:'合成几何练习',
      source:'只练习',run:'演示',condition:'left',refTime:0};
    const raw=[0,0,1000,640,180,155,810,510,500,320,1550,240,1,.8,100,134,267,72,3,2,1,1,8,0];
    d.cal=Object.fromEntries(keys.map((k,i)=>[k,String(raw[i])]));
    const screen=(x,y)=>[60+x,700-y];
    d.ref=geom.rectangle(...raw.slice(2,8)).map(p=>screen(...p));
    const c=fit(d),uv=(x,y,z)=>screen(c.cx+(x-c.cx)*c.H/(c.H-z),c.cy+(y-c.cy)*c.H/(c.H-z));
    for(let i=0;i<=15;i++){
      const t=i/15,a=t*Math.PI/2,ideal=pivot(a,0,0,1);
      const X=405+ideal.dx,Y=350+ideal.dy;
      const marks=[...[1,-1].map(sign=>uv(X+sign*67*Math.sin(a),Y-sign*67*Math.cos(a),c.bodyH)),
        ...[-1,1].map(sign=>{
          const b=a-7*rad*Math.sin(a*2);
          return uv(X+sign*36*Math.cos(b),Y+sign*36*Math.sin(b),c.headH);
        })];
      // Tangency plane is perpendicular to the line joining camera and centre.
      const n=[X-c.cx,Y-c.cy,c.R-c.H],dist=Math.hypot(...n),z=Math.hypot(n[0],n[2]);
      const u=[-n[2]/z,0,n[0]/z],v=[n[1]*u[2]/dist,(n[2]*u[0]-n[0]*u[2])/dist,-n[1]*u[0]/dist];
      const r=c.R*Math.sqrt(1-(c.R/dist)**2);
      const rim=Array.from({length:48},(_,j)=>{
        const b=j*tau/48;
        return uv(...[X,Y,c.R].map((x,k)=>x-n[k]*(c.R/dist)**2+r*(u[k]*Math.cos(b)+v[k]*Math.sin(b))));
      });
      d.frames.push({ms:100+i*100,rim,marks});
    }
    return d;
  }
  return {rad,wrap,blank,validate,dims,keys,conditions,names,fit,centre,frame,between,review,pivot,example,exportsCSV};
}
if(typeof module!=='undefined')module.exports=Overhead;
