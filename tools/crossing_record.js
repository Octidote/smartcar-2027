/* Save failures and partial notes. Mechanical crossing and controller status
 * are independent observations. A paper mock-up can never supply a hit. */
const CrossingRecord = ((L,C)=>{
  'use strict';
  const stages={unknown:'未记录',lip:'外沿停住',rise:'上升段停住或退回',top:'到顶未离开',clear:'已下坡离开',drift:'侧滑或内车失稳'};
  const lamps={unknown:'未确认',off:'控制器确认灭灯',miss:'仍亮',invalid:'灯端对照无效'};
  const kinds={paper:'纸样或仿形',shell:'空壳',dummy:'断电整机替身'};
  const reflectors={bare:'无试片',strip:'A · 底托后片',front:'B · 前置 96 mm',inside:'壳内对照条'};
  const surfaces={flat:'平段对照',lamp:'真灯',model:'仿形坡道'};
  const statuses={unknown:'待填',smooth:'稳定无接触滑行',touch:'有推力、碰触或打滑',rebound:'有回滚或姿态大变'};
  const fields={key:'rear20',drag:'0.05',flat:'0',velocity:'0.30',shoulder:'6.8',offset:'0',clock:'90',tol:'6',view:'strip',bodyPitch:'0',headPitch:'0',
    peak:'',limit:'',resistor:'10000',duty:'30',coilR:'8',coilL:'200',terminal:'12',free:'',pack:'',price:'',
    specimen:'',kind:'paper',strip:'bare',surface:'model',control:'unknown',method:'push',comment:'',
    width:'100',separation:'500',dx:'',dt:'',before:'',beforeMs:'',after:'',afterMs:'',stable:'unknown'};
  const choices={view:{strip:'A · 后置 84 mm',front:'B · 前置 96 mm'},key:{rear20:'后档 20 mm',rear23:'后档 23 mm',center23:'中档 23 mm',dual20:'后档 20 mm · 共用垫',center20:'中档 20 mm · 共用垫'},
    kind:kinds,strip:reflectors,surface:surfaces,stable:statuses,method:{push:'慢推观察',roll:'无动力自由滚动'},
    resistor:{10000:'10 kΩ · 共用料',13300:'13.3 kΩ · 较低',9100:'9.1 kΩ · 较高',3300:'3.3 kΩ · 原图'},
    control:{unknown:'尚未核实',yes:'前后对照正常',no:'对照未通过'}};
  const check=(ok,msg)=>{if(!ok)throw Error(msg)};
  const safe=(v,n=80)=>typeof v==='string'&&v.length<=n&&!/[\x00-\x1f]/.test(v);
  const empty=()=>({ref:'',stage:'unknown',lamp:'unknown'});
  function note(row,f){
    if(row.stage==='unknown')return row.lamp==='unknown'?'等待视频':'缺球体经过结果';
    if(row.stage==='drift')return '先查侧滑、接缝和支承，退回中线';
    if(row.stage==='lip')return '查外沿、线槽、壳缝和首个接触点';
    if(row.stage==='rise')return '查平地滑行损耗、轮壳相对滚动和配重';
    if(row.stage==='top')return '未走完整段，查姿态、反拖及下坡';
    if(f.surface!=='lamp')return '仅记录机械通过';
    if(f.control!=='yes'||row.lamp==='invalid')return '补灯端对照，不能判灭灯';
    if(row.lamp==='off')return '本轮两项均观察到，保留视频';
    if(row.lamp==='miss')return f.strip==='bare'?'先查灯孔，再试可拆白片':'查反射和对孔，保留漏触发';
    return '已过障，缺控制器结果';
  }
  function evaluate(f,rows){
    check(Array.isArray(rows)&&rows.length===3,'需要三行，未跑的留空');
    check(safe(f.specimen,100)&&safe(f.comment,200),'配置或说明过长');
    for(const [k,list] of Object.entries(choices))check(Object.hasOwn(list,f[k]),'未知选项 '+k);
    const locked=f.surface==='lamp'&&f.kind!=='paper';
    check(locked||f.control==='unknown','纸样、仿形或平地没有真实灯端对照');
    check(f.kind!=='shell'||!['strip','front'].includes(f.strip),'空壳没有底托，请另记内车替身');
    const refs=new Set();
    let count=0,cleared=0,both=0;
    const notes=rows.map(row=>{
      check(safe(row?.ref,90)&&Object.hasOwn(stages,row.stage)&&Object.hasOwn(lamps,row.lamp),'检查原始编号或选项');
      const ref=row.ref.trim().normalize('NFKC').toLowerCase();
      if(ref){
        check(!refs.has(ref),'原始编号重复，请注明不同视频时段');
        refs.add(ref);
      }
      if(row.lamp!=='unknown')check(locked,'没有真实信标时请将灯状态留作未确认');
      if(row.stage!=='unknown'||row.lamp!=='unknown'){
        check(f.surface!=='flat','平段只用下面的测速区，试验行需选真灯或仿形');
        check(ref&&f.specimen.trim(),'先填试件说明和对应视频编号');
        count++;
      }
      if(row.stage==='clear'){
        cleared++;
        if(row.lamp==='off'&&f.control==='yes')both++;
      }
      return note(row,f);
    });
    return {notes,count,cleared,both:locked&&f.control==='yes'?both:null,
      physical_validation:false,power_approved:false};
  }
  function settings(f,base){
    const number=(k,low,high,title)=>{
      const x=L.asNum(f[k]);
      check(low<=x&&x<=high,title+' 的范围为 '+low+' 到 '+high);
      return x;
    };
    const drag=number('drag',0,2,'等效阻力');
    return {q:{...base,drag},key:f.key,flat:number('flat',0,2000,'平路'),v:number('velocity',0,.8,'速度'),
      shoulder:number('shoulder',5.5,8,'肩高'),offset:number('offset',-80,80,'横偏'),
      headPitch:number('headPitch',-15,15,'头部前倾'),bodyPitch:number('bodyPitch',-15,15,'内车前倾'),
      clock:number('clock',0,360,'灯罩转角'),tol:number('tol',0,40,'横向误差')};
  }
  function pair(f,model,rotation){
    if(!['before','beforeMs','after','afterMs'].some(k=>f[k].trim()))return null;
    check(f.kind==='dummy'&&f.surface==='flat'&&f.method==='roll'&&f.stable==='smooth',
      '测速只用于断电整机替身、平段、无遮挡且无推力的稳定自由滚动');
    check(f.specimen.trim()&&f.comment.trim(),'记录测试配置，备注里填写测速视频编号、误差依据和片段');
    return C.coastPair(f,model.cap.weight,rotation,model.p.total/1000);
  }
  function pack(base,f,rows,setup){
    const q=L.valid(Object.fromEntries(Object.keys(L.q0).map(k=>[k,base?.[k]])));
    const values={};
    for(const k of Object.keys(fields)){
      check(safe(f?.[k],k==='comment'?200:k==='specimen'?100:24),'缺字段或格式错误 '+k);
      values[k]=f[k];
    }
    const notes=evaluate(values,rows);
    const opts=settings(values,q);
    L.tripWindow(setup,values.peak,values.limit);
    const duty=L.asNum(values.duty);
    check(duty>=1&&duty<=100*setup.max_duty,'占空比不在台架范围内');
    C.firstPulse(setup,setup.candidates[0],duty/100,L.asNum(values.terminal),L.asNum(values.coilR),L.asNum(values.coilL));
    for(const k of ['width','separation','dx','dt','before','beforeMs','after','afterMs','free','pack','price']){
      if(values[k])check(L.asNum(values[k])>=0,'读数不可为负');
    }
    if(values.free!==''||values.pack!==''||values.price!==''){
      const x=['free','pack','price'].map(k=>values[k]?L.asNum(values[k]):null);
      C.stock(x[0]??0,x[1]??1,x[2]??0);
    }
    check(Number.isFinite(opts.q.drag),'阻力无效');
    return {version:'SG-CROSS-1',base:q,fields:values,rows:rows.map(({ref,stage,lamp})=>({ref,stage,lamp})),
      summary:notes,physical_validation:false,power_approved:false};
  }
  function load(data,setup){
    check(data?.version==='SG-CROSS-1','请选本页保存的试验记录');
    return pack(data.base,data.fields,data.rows,setup);
  }
  return {fields,choices,stages,lamps,empty,note,evaluate,settings,pair,pack,load};
})(typeof module!=='undefined'?require('./drive_budget.js'):DriveBudget,
   typeof module!=='undefined'?require('./crossing_review.js'):CrossingReview);
if(typeof module!=='undefined')module.exports=CrossingRecord;
