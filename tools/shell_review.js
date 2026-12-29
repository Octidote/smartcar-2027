/* All measurements use millimetres. Preserve measured extremes separately
 * from the nominal CAD fixture, and never authorize powered tests. */
const Shell = (()=>{
  'use strict';
  const dims=[
    ['shell_span','合壳最大外跨距',100,500],
    ['wall_thickness','平滑处单壁厚',.2,20],
    ['smooth_inner_radius','平滑处内半径',50,250],
    ['smooth_outer_radius','平滑处外半径',50,250],
    ['tire_diameter','实际胎面直径',5,100],
  ];
  const contacts=['左驱动轮','右驱动轮','后支撑滚珠','头部滚珠 1','头部滚珠 2','头部滚珠 3'];
  const checks=['壳内车、车轮、磁座、配重、紧固件和线束都能随车体相对球壳运动',
    '没有任何跨壳线、固定车体的粘接、导轨、卡扣或螺丝',
    '头部不牵制球壳滚动，没有伸到球底的包围结构',
    '多数区域透明可检查，局部贴片未固定车架，也没有挡住器件标识',
    '能够开壳并检查主控和自制板，装回后重复过缝，不擦碰、不卡滞',
    '仅用等重无电配重，电池、动力和易脱落零件已移除，实物影像已留存'];
  const titles=['angle_deg','outer_high_mm','inner_low_mm','inner_high_mm'];
  const cols=['measurement','minimum_mm','maximum_mm','uncertainty_mm'];
  const blank=()=>({schema:'wzu-shell-1',label:'',diameter:'240',wall:'2',shims:'0',
    preload:'0.35',limit:'',uncertainty:'',height:'',heightError:'',width:'',length:'',planError:'',
    seam:Array.from({length:12},(_,i)=>[String(i*30),'','','']),fit:dims.map(([k])=>[k,'','','']),
    trial:contacts.map(()=>['','','']),checks:checks.map(()=>false),record:'',notes:''});
  function validShape(d){
    const keys=Object.keys(blank());
    // A single-line input silently drops CR/LF. Reject such data before
    // rendering so a corrupt "0\n9" cannot turn into a valid number.
    const str=(s,n=100,multi=false)=>typeof s==='string'&&s.length<=n&&
      !(multi?/[\x00-\x08\x0b\x0c\x0e-\x1f]/:/[\x00-\x1f]/).test(s);
    const rows=(a,n)=>Array.isArray(a)&&a.every(r=>Array.isArray(r)&&r.length===n&&r.every(s=>str(s,160)));
    return d&&d.schema==='wzu-shell-1'&&Object.keys(d).length===keys.length&&keys.every(k=>Object.hasOwn(d,k))&&
      ['240','250'].includes(d.diameter)&&['2','3'].includes(d.wall)&&(['0','1'].includes(d.shims)||
        (d.shims==='small'&&d.diameter==='240'&&d.wall==='2'))&&
      rows(d.seam,4)&&d.seam.length>=12&&d.seam.length<=120&&rows(d.fit,4)&&d.fit.length===dims.length&&
      d.fit.every((r,i)=>r[0]===dims[i][0])&&rows(d.trial,3)&&d.trial.length===contacts.length&&
      d.trial.every(r=>r.slice(0,2).every(s=>['','ok','jam','rub','lift'].includes(s)))&&
      Array.isArray(d.checks)&&d.checks.length===checks.length&&d.checks.every(v=>typeof v==='boolean')&&
      keys.every(k=>['seam','fit','trial','checks'].includes(k)||str(d[k],k==='notes'?1600:160,k==='notes'));
  }
  function num(x,name,min,max){
    if(typeof x!=='string'||!/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/.test(x.trim())||!(+x>=min&&+x<=max))
      throw Error('请核对'+name+'，范围 '+min+' 至 '+max+'。');
    return +x;
  }
  function seamRows(d){
    const values=d.seam.map((r,i)=>{
      const a=num(r[0],'第 '+(i+1)+' 行角度',0,359.9999);
      const [hi,low,top]=r.slice(1).map((s,k)=>num(s,a+'° 的'+['外凸','内低','内高'][k],-15,15));
      if(low>top)throw Error(a+'° 内低不能超过内高。');
      if(hi<0||low>0||top<0)throw Error(a+'° 要把平滑处的零基准计入高低极值。');
      return [a,hi,low,top];
    }).sort((a,b)=>a[0]-b[0]);
    values.forEach(([a],i)=>{
      const delta=(values[i+1]?.[0]??values[0][0]+360)-a;
      if(delta<=0||delta>30.0000001)throw Error('接缝角度不可重复，相邻测点间隔不超过 30°。');
    });
    return values;
  }
  function fitRows(d){
    return d.fit.map(([key,a,b,c],i)=>{
      const [,name,lo,hi]=dims[i],x=num(a,name+'最小值',lo,hi),y=num(b,name+'最大值',lo,hi);
      const error=num(c,name+'测量余量',.0001,20);
      if(x>y||error>=x)throw Error('请核对'+name+'的上下界和误差。');
      return [key,x,y,error];
    });
  }
  function review(d,model){
    if(!validShape(d))throw Error('记录格式不完整。');
    const part=model.options[[d.diameter,d.wall,d.shims].join('-')];
    if(!part)throw Error('没有这组机械基线。');
    const thickness=+d.wall,r=+d.diameter/2;
    const p=num(d.preload,'所装连接座的名义预压',0,1.5);
    const u=num(d.uncertainty,'接缝测量余量',.0001,5);
    const seam=seamRows(d);
    const measured=d.fit.some(row=>row.slice(1).some(s=>s.trim()));
    const fit=measured?fitRows(d):null;
    const b=fit?Object.fromEntries(fit.map(([k,x,y,e])=>[k,[x-e,y+e]])):null;
    const warnings=[],limits=[];
    let ilo=0,ihi=0,outer=0,tlo=0,thi=0;
    if(b){
      const [a,z]=b.smooth_outer_radius,[i,j]=b.smooth_inner_radius;
      const [thin,thick]=b.wall_thickness;
      if(z-i<thin||a-j>thick||z<=i||b.shell_span[1]<2*a)
        throw Error('内外半径、壁厚或外跨距互相矛盾，请复核同一球心和单位。');
      if(thickness<thin||thickness>thick)warnings.push('实测壁厚范围未覆盖当前设计厚度，需核对安装件');
      if(b.shell_span[1]>model.shell_limit_mm)limits.push('合壳外跨距加误差超过 '+model.shell_limit_mm+' mm');
      ilo=i-(r-thickness);ihi=j-(r-thickness);outer=z-r;
      tlo=(b.tire_diameter[0]-model.wheel_mm)/2;thi=(b.tire_diameter[1]-model.wheel_mm)/2;
    } else warnings.push('平滑半径、外跨距、壁厚和轮径尚未实测，暂用名义尺寸');
    const top=(k,sign)=>seam.reduce((a,v)=>v[k]*sign>a[k]*sign?v:a);
    const worst=[top(1,1),top(2,-1),top(3,1)];
    const outside=outer+worst[0][1]+u,insideMin=ilo+worst[1][2]-u,insideMax=ihi+worst[2][3]+u;
    // The CAD exporter rounded the two magnet values to 0.01 mm and the rear
    // caster to 0.001 mm. Subtract half a unit before any clearance decision.
    const inner=part.inner+insideMin-.005,exterior=part.outer-outside-.005;
    const min=p+tlo-insideMax,max=p+thi-insideMin;
    if(d.shims==='small'&&Math.abs(p-model.nominal_preload_mm)>1e-9)
      limits.push('后移连接座只校核过 0.35 mm 预压，请核对所装版本');
    if(inner<=.05000001)limits.push('内磁座与球壳余量过小');
    if(exterior<=.05000001)limits.push('头部磁座或滚珠外壳余量过小');
    if(min<=.05000001)limits.push('驱动轮可能在局部失去接触');
    const ceiling=d.limit.trim()?num(d.limit,'实测允许最大压入量',.0001,8):null;
    if(ceiling===null)warnings.push('无轮胎压入上限，不能排除卡滞');
    else if(max>ceiling+1e-9)limits.push('轮胎压入量可能超过已测上限');
    const rear=part.rear.map(s=>{
      const gap=s.gap+insideMin-.0005,low=s.reach-insideMax-.0005,high=s.reach-insideMin+.0005;
      return {...s,gap,low,high,trial:gap>.05000001&&low>=0};
    });
    if(!rear.some(x=>x.trial))limits.push('没有同时满足后支撑接触和硬件间隙的垫片档');
    if(!d.height.trim()&&!d.heightError.trim())warnings.push('带头部最高点还未测量');
    else if(num(d.height,'带头最高点',100,600)+num(d.heightError,'高度误差',.0001,20)>model.height_limit_mm)
      limits.push('装配高度加误差超过 '+model.height_limit_mm+' mm');
    if(!d.width.trim()&&!d.length.trim()&&!d.planError.trim())warnings.push('长宽投影待量');
    else if(Math.max(num(d.width,'横向投影',100,600),num(d.length,'纵向投影',100,600))+
            num(d.planError,'长宽误差',.0001,20)>250)
      warnings.push('超过本队暂用 250 mm 投影目标，需复核规则及结构');
    const evidence=d.trial.filter(r=>r[0]==='ok'&&r[1]==='ok'&&r[2].trim()).length;
    const fault=d.trial.flatMap((r,i)=>r.slice(0,2).some(x=>x&&x!=='ok')?[contacts[i]]:[]);
    if(fault.length)limits.push('实物异常，检查'+fault.join('、'));
    if(evidence!==contacts.length||!d.checks.every(Boolean)||!d.record.trim()||!d.label.trim())
      warnings.push('断电过缝、可拆检查或原始影像记录未齐');
    return {warnings,limits,inner,exterior,min,max,rear,worst:worst.map(r=>r[0]),
            seam,fit,evidence,power_approved:false,official_approval:false};
  }
  return {blank,validShape,review,dims,contacts,checks,titles,cols,fitRows,seamRows};
})();
if(typeof module==='object'&&module.exports)module.exports=Shell;
