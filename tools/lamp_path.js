/* Side-on measurement in mm, +x in the direction of travel.
 * The loss page instead uses d=-x, positive before reaching the lamp. */
function LampPath(geom,Gap,Balance,model){
  'use strict';
  const expect=(ok,s)=>{if(!ok)throw Error(s)};
  const safeStr=(s,n=80)=>typeof s==='string'&&s.length<=n&&!/[\x00-\x1f]/u.test(s);
  const decimal=(s,name,lo,hi)=>{
    expect(safeStr(s,24)&&/^-?(?:\d+\.?\d*|\.\d+)$/.test(s.trim())&&+s>=lo&&+s<=hi,
      name+' 应在 '+lo+' 到 '+hi+' 之间');
    return +s;
  };
  const ids=['a','b','c'];
  const schema='wzu-lamp-path-1';
  const blank=()=>({schema,practice:false,file:'',width:0,height:0,duration:0,
    tag:'',basis:'',dimensions:['','','','','','','',''],errors:['','','',''],
    confirmed:false,ref:[],refMs:null,slots:ids.map(()=>({name:'',points:[]}))});
  const plain=(q,keys)=>!!q&&typeof q==='object'&&!Array.isArray(q)&&Object.keys(q).length===keys.length&&keys.every(k=>Object.hasOwn(q,k));
  const ms=(q,d)=>Number.isSafeInteger(q)&&q>=0&&q<=d.duration;
  function validate(d){
    expect(plain(d,Object.keys(blank()))&&d.schema===schema&&typeof d.practice==='boolean'&&
      safeStr(d.file,260)&&safeStr(d.tag)&&safeStr(d.basis,160)&&typeof d.confirmed==='boolean'&&
      [d.width,d.height,d.duration].every(Number.isSafeInteger)&&d.width>0&&d.height>0&&
      d.width<=10000&&d.height<=10000&&d.duration>0&&d.duration<=86400000,'检查录像和记录版本');
    const image=(x,y)=>Number.isFinite(x)&&Number.isFinite(y)&&x>=0&&x<d.width&&y>=0&&y<d.height;
    for(const [a,n] of [[d.dimensions,8],[d.errors,4]])
      expect(Array.isArray(a)&&a.length===n&&a.every(s=>safeStr(s,24)),'检查标尺和误差字段');
    expect(Array.isArray(d.ref)&&d.ref.length<=6&&d.ref.every(p=>Array.isArray(p)&&p.length===2&&image(...p))&&
      (d.ref.length?ms(d.refMs,d):d.refMs===null),'检查标定点和时间');
    expect(Array.isArray(d.slots)&&d.slots.length===3,'需要三组分开的录像片段');
    for(const track of d.slots){
      expect(plain(track,['name','points'])&&safeStr(track.name)&&Array.isArray(track.points)&&
        track.points.length<=1000&&(!track.points.length||d.ref.length===6),'检查编号、点数和标尺');
      let last=-1;
      for(const p of track.points){
        expect(Array.isArray(p)&&p.length===3&&ms(p[0],d)&&p[0]>last&&image(p[1],p[2]),
          '同一轮的时刻要递增，球心必须在画面内');
        last=p[0];
      }
    }
    return true;
  }
  function calibrate(d){
    validate(d);
    const dim=d.dimensions.map((s,i)=>decimal(s,'标尺第 '+(i+1)+' 项',-3000,3000));
    const [x0,x1,y0,y1,ex,ey,fx,fy]=dim;
    expect(x0<-170&&x1>170&&y1>y0&&y0>=0,'标尺必须覆盖灯心两边各 170 mm 以外');
    const axis=geom.rectangle(x1-x0,y1-y0,ex-x0,ey-y0,fx-x0,fy-y0);
    const dims=axis.map(([x,y])=>[x+x0,y+y0]);
    const [px,plane,step,angle]=d.errors.map((s,i)=>decimal(s,['像素误差','平面误差','相邻步长上限','帧间坡角余量'][i],
        .0001,[200,40,50,60][i]));
    const {project,err}=geom.fit(d.ref,dims,plane);
    return {dims,project,err,x0,x1,y0,y1,px,plane,step,angle};
  }
  function project(c,point){
    const [time,u,v]=point;
    const corners=[-c.px,c.px].flatMap(i=>[-c.px,c.px].map(j=>c.project(u+i,v+j)));
    const x=corners.map(p=>p[0]),y=corners.map(p=>p[1]);
    const [xmid,zmid]=c.project(u,v);
    const lo=Math.min(...x)-c.plane,hi=Math.max(...x)+c.plane;
    const bottom=Math.min(...y)-c.plane,top=Math.max(...y)+c.plane;
    expect(lo>=c.x0&&hi<=c.x1&&bottom>=c.y0&&top<=c.y1&&lo<hi&&bottom<top,'含误差的球心超出标定范围');
    return {time,x:xmid,z:zmid,lo,hi,bottom,top};
  }
  function track(c,slot,i){
    const p=slot.points.map((row,j)=>{
      try{return project(c,row)}
      catch(e){throw Error('第 '+(j+1)+' 点，'+e.message)}
    });
    expect(p.length>=3,'每轮至少取三点，并覆盖灯前和灯后平地');
    const first=p[0],end=p.at(-1);
    expect(first.hi<=-170&&end.lo>=170,'录到最前点和最后点都距灯心至少 170 mm');
    expect(first.top>=end.bottom&&first.bottom<=end.top,'两侧平地高度不重合，复查机位和地面');
    let angle=0,peak=0,length=0;
    const samples=[{frame:1,rise_upper_m:0,travel_lower_m:0,sampled_travel_upper_m:0}];
    for(let j=1;j<p.length;j++){
      const a=p[j-1],b=p[j],dx=b.lo-a.hi,max=b.hi-a.lo;
      expect(dx>0,'第 '+j+' 到 '+(j+1)+' 点前进量无法区分，检查重复帧和位置');
      expect(max<=c.step+1e-9,'第 '+j+' 到 '+(j+1)+' 点间距过大，请补点');
      const dz=Math.max(0,b.top-a.bottom);
      const beta=Math.atan2(dz,dx)*180/Math.PI;
      if(beta>angle){angle=beta;peak=j}
      length+=Math.hypot(max,Math.max(Math.abs(b.top-a.bottom),Math.abs(b.bottom-a.top)));
      samples.push({frame:j+1,rise_upper_m:Math.max(0,b.top-first.bottom)/1000,
        travel_lower_m:(b.lo-first.hi)/1000,sampled_travel_upper_m:length/1000});
    }
    const above=p.findIndex(b=>b.bottom>Math.max(first.top,end.top));
    expect(above>=1,'球心抬升和误差重叠，需复查');
    const maxL=Math.max(...p.map(b=>b.bottom)),maxH=Math.max(...p.map(b=>b.top));
    return {trial:slot.name.trim(),index:i,points:p,above,peak,angle,
      rise:[maxL-Math.max(first.top,end.top),maxH-Math.min(first.bottom,end.bottom)],
      energy:samples};
  }
  function review(d){
    const c=calibrate(d);
    expect(d.slots.every(q=>q.name.trim())&&new Set(d.slots.map(q=>q.name.trim().normalize('NFKC').toLowerCase())).size===3,
      '三轮请用不同的原始资料编号');
    const tracks=d.slots.map((q,i)=>{
      try{return track(c,q,i)}catch(e){throw Error('第 '+(i+1)+' 轮，'+e.message)}
    });
    const spans=tracks.map(q=>[q.points[0].time,q.points.at(-1).time]).sort((a,b)=>a[0]-b[0]);
    expect(spans.slice(1).every(([t],i)=>t>spans[i][1]),'三轮录像时段重复，不能用同一段代替多轮');
    expect(spans[0][0]>d.refMs,'须先拍标尺再移走，三轮请取标尺画面之后的球心');
    const grade=Math.max(...tracks.map(q=>q.angle))+c.angle;
    expect(grade<90,'误差放宽后达到 90°，无法分辨，请重拍');
    expect(d.practice||d.file.trim()&&d.tag.trim()&&d.basis.trim()&&d.confirmed,'请写明布置、证据与误差依据并确认录像条件');
    const report={measured_path_grade_deg:grade,largest_reference_residual_m:c.err/1000,
      between_points_allowance_deg:c.angle,trials:tracks.map(t=>({trial:t.trial,points:t.points.length,
      uphill_secant_upper_deg:t.angle,steepest_frames:[t.peak,t.peak+1],energy_samples:t.energy}))};
    return {c,tracks,report,grade,practice:d.practice,power_approved:false};
  }
  function compareGap(d,r,g){
    expect(!r.practice&&!d.practice,'示例不能合并实测记录');
    expect(d.tag.trim()===g.setup?.trim(),'两份记录的试件与路径说明须一致');
    const out=Gap.analyze(g);
    expect(!['failed','unknown'].includes(out.status),'有未灭灯或资料不齐的轮次，请保留失败记录');
    const rows=r.tracks.map(t=>{
      const j=out.rows.findIndex(row=>row.ref===t.trial);
      expect(j>=0,'找不到同编号压灯记录 '+t.trial);
      const row=g.rows[j],e=+g.err;
      const first=t.points[0],last=t.points.at(-1);
      const xMin=-Number(row.on)-e,xMax=-Number(row.off)+e;
      // These intervals in display coordinates must all fit in the video.
      expect(-Number(row.lock)-e>=first.hi&&xMax<=last.lo,'录像没有完全覆盖 '+t.trial+' 的事件位置与误差');
      const rise=t.points[t.above];
      const when=xMax<rise.lo?'抬升样点前灯已灭':xMin>rise.hi?'抬升样点后才灭灯':'灭灯与样点可能重合';
      const state=row.mode!=='lost'?'没拍到亮灯失锁':-Number(row.lock)-e>rise.hi?
        '抬升样点后才失锁':-Number(row.loss)+e<rise.lo?'抬升样点前已失锁':'失锁与样点可能重合';
      const bound=t.points.filter(p=>p.lo<=xMax);
      const climb=Math.max(...bound.map(p=>p.top))-first.bottom;
      return {trial:t.trial,xMin,xMax,state,when,gap:out.rows[j].hi,
        climb,sample:rise.x,covered:bound.length};
    });
    return rows;
  }
  function compareLoad(r,d){
    expect(!r.practice,'示例不能合并实测记录');
    const data=Balance.driving(d,model),parts=Balance.weigh(d);
    expect(d.tag.trim()&&d.notes.trim(),'请先在轮压页补上试件编号和称重依据');
    expect(d.checks[0]&&d.checks[1],'请在轮压页核对试件尺寸、固定和称重条件');
    const consumed=q=>({g:q.g,mx:q.g*q.x.mid,mz:q.g*q.z.mid});
    const a=consumed(parts.inside),b=consumed(parts.head);
    const result=[];
    const gradeSin=Math.sin(r.grade*Math.PI/180);
    for(const drag of [0,...(data.drag?[data.drag]:[])]){
      const row=Balance.motion(a,b,{...model,drive:{...model.drive,cap_sine:gradeSin}},data.shell,drag).at(-1);
      const q=row.req,energy=r.tracks.map(t=>{
        const demands=t.energy.map(p=>p.rise_upper_m*q.load*9.80665+p.sampled_travel_upper_m*drag);
        const work=Math.max(...demands);
        return {work,index:demands.indexOf(work)+1,trial:t.trial};
      });
      result.push({drag,row,energy,reference:[.18,.3].map(v=>(q.load+q.rotation)*v*v/2)});
    }
    return {tag:d.tag,result,ready:d.checks.every(Boolean)&&d.touch.flat().every(t=>t==='contact')};
  }
  function exportsCSV(d,r){
    expect(!d.practice&&!r.practice,'练习只能预览，不导出为实测');
    const c=r.c;
    const ref=['split,u_px,v_px,x_m,y_m'];
    for(let i=0;i<6;i++)ref.push([i<4?'fit':'check',...d.ref[i],...c.dims[i].map(q=>q/1000)].join(','));
    const points=['trial,frame,u_px,v_px'];
    for(const q of d.slots){
      // Quote every name. Do not export cells with formula prefixes.
      const name=q.name.trim();
      expect(!/^[=+\-@＝＋－＠]/u.test(name),'试验名不能以公式符号开头');
      const safe='"'+name.replaceAll('"','""')+'"';
      q.points.forEach(([,u,v],i)=>points.push([safe,i+1,u,v].join(',')));
    }
    return [ref,points].map(t=>'\ufeff'+t.join('\r\n')+'\r\n');
  }
  function demo(){
    const d=blank();
    Object.assign(d,{practice:true,width:1440,height:600,duration:17000,refMs:0,tag:'练习 · 理想球冠',
      basis:'人工生成的三条轨迹，仅演示取点和误差',dimensions:['-340','340','0','240','-165','75','137','159'],
      errors:['0.25','0.15','15','1']});
    const px=(x,z)=>[720+2*x,550-2*z];
    d.ref=[[-340,0],[340,0],[340,240],[-340,240],[-165,75],[137,159]].map(p=>px(...p));
    d.slots.forEach((slot,i)=>{
      slot.name='练习-'+(i+1);
      const h=15,r=(130**2+h*h)/(2*h)+120;
      for(let j=0;j<45;j++){
        const x=(j-22)*12+i/3,z=120+Math.max(0,Math.sqrt(r*r-x*x)-r+h);
        slot.points.push([1000+i*5300+j*95,...px(x,z)]);
      }
    });
    return d;
  }
  return {blank,validate,calibrate,project,track,review,compareGap,compareLoad,demo,exportsCSV};
}
if(typeof module==='object')module.exports=LampPath;
