/* PCB2 first article. Distances in mm. Peaks, noise and threshold in mV.
 * Public routines are shared by the offline page and the Node regression tests. */
const PCB2Bench = (() => {
  'use strict';
  const keys = ['dark','blocked','before','clear','seam','after'];
  const sideKeys = ['dark','blocked','before','plus','minus','after'];
  const allKeys = Array.from(new Set([...keys,...sideKeys]));
  const names = ['关灯','挡光','裸光前','光滑面','接缝','裸光后'];
  const numeric = (v) => {
    if (typeof v === 'number') return Number.isFinite(v) ? v : NaN;
    if (typeof v !== 'string' || !/^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$/.test(v.trim())) return NaN;
    const x = Number(v);
    return Number.isFinite(x) ? x : NaN;
  };
  const range = (v,lo,hi,what) => {
    const x = numeric(v);
    if (!(x>=lo && x<=hi)) throw new Error(what);
    return x;
  };
  const median = a => [...a].sort((a,b)=>a-b)[Math.floor(a.length/2)];
  const mean = a => a.reduce((s,x)=>s+x,0)/a.length;
  const sideLabels={before:'0° 前',plus:'+45°',minus:'−45°',after:'0° 后'};
  const peakName=(k,kind)=>kind==='side'&&sideLabels[k]||names[keys.indexOf(k)]||sideLabels[k];
  const samplesFor=c=>c.kind==='side'?['plus','minus']:c.seam?['clear','seam']:['clear'];

  // All three source positions lie on a circle about the board axis, not D1.
  // The ratios include path length and both angular responses, with no gain fit.
  function sideLayout(c,lens=36.8267) {
    if(c.seam)throw Error('三角度对照请撤去球壳和材料片。');
    const radius=range(c.sideRadius,80,5000,'填板心到发光点的水平距离，台架范围 80–5000 mm。');
    const drop=range(c.sideDrop,0,500,'填光窗高出发光点的距离，同高填 0，范围 0–500 mm。');
    const x=radius/Math.SQRT2,y=x;
    const front=Math.hypot(radius-lens,drop),side=Math.hypot(x-lens,y,drop);
    return {radius,drop,x,y,front,side,frontAngle:Math.atan2(drop,radius-lens)*180/Math.PI,
      sideAngle:Math.atan2(Math.hypot(y,drop),x-lens)*180/Math.PI};
  }

  // The straight line joins the *lens* and the emitting point, both external
  // to an empty sphere. It does not model refraction or the lamp enclosure.
  function geometry(g, lens=36.8267) {
    const R=range(g.diameter,1,2000,'填写球壳实际外径（mm）。')/2;
    const wall=range(g.wall,0.01,R,'填写单边壁厚（mm）。');
    if (wall>=R) throw new Error('壁厚必须小于外半径。');
    const inner=R-wall;
    const H=range(g.center,R,3000,'球心高度不能小于外半径，共用桌面零线。');
    const err=range(g.error,.01,R,'填写正的径向误差余量（mm）。');
    const x=range(g.offset,-R,R,'填写板心相对球心的水平偏移，向灯为正。')+lens;
    const z=range(g.height,.01,4000,'填写透镜中心离桌面高度。')-H;
    const X=range(g.distance,0,20000,'填写从球心垂直投影量到发光点的水平距离。');
    const Z=range(g.lamp,0,4000,'填写发光点离桌面高度。')-H;
    const dx=X-x, dz=Z-z, l2=dx*dx+dz*dz;
    if (!(dx>0 && dz<0)) throw new Error('灯要在 D1 朝向的一侧并低于光窗。');
    const t=Math.max(0, Math.min(1, -(x*dx+z*dz)/l2));
    const P=[x,z+H], S=[X,Z+H], near=[x+dx*t,z+H+dz*t];
    const d=Math.hypot(near[0],near[1]-H);
    const clearance=Math.min(Math.hypot(x,z),Math.hypot(X,Z))-R;
    const angle=Math.atan2(-dz,dx)*180/Math.PI;
    const out={P,S,near,d,R,inner,H,err,clearance,angle,margin:inner-d,spots:[],
      path:Math.sqrt(l2),code:'uncertain',usable:false,label:'临界，换位置'};
    if (clearance<=0) return {...out,code:'inside',label:'端点落在壳内或壳面'};
    if (clearance<=err) return {...out,code:'nearEnd',label:'灯或光窗离壳太近'};
    if (d<R && t>0 && t<1) {
      const u=Math.sqrt(Math.max(0,R*R-d*d)/l2);
      out.spots=[t-u,t+u].map(a=>[x+a*dx,z+H+a*dz]);
    }
    if (d<inner-err) {
      out.wallPath=2*(Math.sqrt(R*R-d*d)-Math.sqrt(inner*inner-d*d));
      return {...out,code:'cross',usable:true,label:'穿过两层壳壁'};
    }
    if (d>R+err) return {...out,code:'bypass',usable:true,label:'绕壳对照'};
    return out;
  }

  function rowsFor(seam,kind) {
    if(kind==='side')return [...sideKeys];
    return keys.filter(k=>kind==='bare' ? !['clear','seam'].includes(k) : seam || k!=='seam');
  }

  // One 160-cycle window with exactly 32 interpolated samples per cycle.
  // Matches tools/check_head_analog.py measure_tone on a stable capture.
  function trace(csv, channel, fHz, onWindow) {
    const f=range(fHz,38000,42000,'填入实测载频，当前工具只处理 38–42 kHz 附近的光源。');
    if (!['PD0','ADC0'].includes(channel)) throw new Error('请选择 PD0 或 ADC0。');
    if (typeof csv!=='string'||csv.length>12*1024*1024) throw new Error('单次只读 12 MiB 以内的文本 CSV。');
    const lines=csv.replace(/^\ufeff/,'').trim().split(/\r?\n/);
    const split=s=>s.split(',').map(x=>x.trim().replace(/^"([^"]*)"$/,'$1'));
    const header=split(lines[0]).map(s=>s.toLowerCase());
    const adc=channel==='ADC0';
    const required=adc?['time_s','adc0_v','ref165_v','supply_v']:['time_s','pd0_v'];
    if (new Set(header).size!==header.length||!required.every(k=>header.includes(k))||
        header.some(k=>!required.includes(k)&&k!=='supply_v')) {
      throw new Error('表头需为 '+required.join(',')+(adc?'。':'，可在末尾加 supply_v。'));
    }
    const ix=['time_s',channel.toLowerCase()+'_v','ref165_v','supply_v'].map(k=>header.indexOf(k));
    const duration=160/f, step=1/(32*f), count=5120;
    const times=[], signal=[];
    let first=null, prev=null, end=false;
    let min=Infinity,max=-Infinity,refMin=Infinity,refMax=-Infinity,vMin=Infinity,vMax=-Infinity,top=Infinity;
    for(let i=1;i<lines.length;i++) {
      const line=lines[i].trim();
      if (!line) continue;
      const fields=split(line);
      if (fields.length!==header.length) throw new Error('第 '+(i+1)+' 行列数不符。');
      const v=fields.map(numeric);
      if (!v.every(Number.isFinite)) throw new Error('第 '+(i+1)+' 行含空白或非数值。请换算成秒、伏。');
      const [t,y,ref,supply]=ix.map(j=>v[j]);
      if (first===null) first=t;
      if (prev!==null && (!(t>prev) || t-prev>1/(20*f)+1e-12))
        throw new Error('采样时间须递增且每周期至少 20 点。建议 1 MS/s 或更高。');
      prev=t;
      const elapsed=t-first;
      if (end) continue;
      times.push(elapsed);signal.push(y);
      min=Math.min(min,y);max=Math.max(max,y);
      if(adc){refMin=Math.min(refMin,ref);refMax=Math.max(refMax,ref);}
      if(supply!==undefined){vMin=Math.min(vMin,supply);vMax=Math.max(vMax,supply);top=Math.min(top,supply-y);}
      if(elapsed>=duration-1e-12) end=true;
    }
    if (!end) throw new Error('记录太短。至少留 160 周期，建议从稳定段取 5 ms。');
    if (ix[3]>=0 && (vMin<3.20 || vMax>3.40)) throw new Error('供电超出 3.20–3.40 V 排查范围。断电核对。');
    if (adc && (refMin<1.55 || refMax>1.75 || refMax-refMin>.02000001))
      throw new Error('REF165 偏置或纹波异常，先核对基准。');
    if (adc && (min<=.10 || top<=.10)) throw new Error('ADC0 靠近电源轨，先排查削顶。');
    if (!adc && (min<-.10 || max>=3.20 || top<=.10))
      throw new Error('PD0 负向异常或反偏余量不足。核对量程、极性、环境光和供电。');
    let cur=0;
    const values=[];
    for(let i=0;i<count;i++) {
      const t=i*step;
      while(cur+1<times.length && times[cur+1]<t) cur++;
      if (cur+1>=times.length) throw new Error('未覆盖分析窗口。');
      const fraction=(t-times[cur])/(times[cur+1]-times[cur]);
      values.push(signal[cur]+fraction*(signal[cur+1]-signal[cur]));
    }
    if(onWindow) onWindow(Int32Array.from(values,y=>Math.round(y*1e8)));
    const bias=mean(values);
    if (adc && Math.abs(bias-(refMin+refMax)/2)>.075) throw new Error('ADC0 均值偏离参考超过 75 mV。先复查放大器。');
    let I=0,Q=0,power=0;
    const blocks=[];
    for(let j=0;j<4;j++) {
      let bi=0,bq=0;
      for(let i=j*1280;i<(j+1)*1280;i++){
        const w=(i%32)*Math.PI/16, ac=values[i]-bias;
        bi+=ac*Math.cos(w);bq+=ac*Math.sin(w);power+=ac*ac;
      }
      blocks.push(Math.hypot(bi,bq)*2000/1280);
      I+=bi;Q+=bq;
    }
    const peak=2000*Math.hypot(I,Q)/count;
    const rms=1000*Math.sqrt(power/count);
    const fraction=rms>0 ? Math.min(1,peak*peak/(2*rms*rms)):0;
    const coherence=mean(blocks)>1e-10 ? Math.min(1,peak/mean(blocks)) : 0;
    return {peak,rms,bias,min,max,fraction,coherence,blocks,supply:ix[3]>=0?[vMin,vMax]:null,
            ref:adc?[refMin,refMax]:null,channel,f,seconds:duration,samples:times.length};
  }

  function evaluateRow(record, cfg) {
    const need=rowsFor(cfg.seam,cfg.kind),label=k=>peakName(k,cfg.kind);
    const side=cfg.kind==='side';
    const details=record.details||{};
    const requested=need.filter(k=>String(record[k]??'').trim()!=='');
    if (requested.length<need.length) return {code:'empty',message:requested.length ?
      '还缺'+need.filter(k=>!requested.includes(k)).map(label).join('、'):'等待记录'};
    const v={};
    for (const k of need) {
      v[k]=numeric(record[k]);
      if (!(v[k]>=0 && v[k]<=3500)) return {code:'bad',message:label(k)+'峰值无效，单位为 mV。'};
    }
    const supply=numeric(cfg.supply), floor=numeric(cfg.floor);
    if (!(supply>=3.20 && supply<=3.40)) return {code:'bad',message:'先量 J1-1，供电须在 3.20–3.40 V 排查范围。'};
    if (!(floor>0 && floor<3500)) return {code:'bad',message:'先填实测分辨下限（正的 mV 值）。'};
    if (!['PD0','ADC0'].includes(cfg.channel)||!(numeric(cfg.frequency)>=38000&&numeric(cfg.frequency)<=42000))
      return {code:'bad',message:'核对测点和实测载频。'};
    const imports=need.filter(k=>details[k]);
    if ((cfg.mode==='wave'&&imports.length!==need.length)||(cfg.mode==='manual'&&imports.length))
      return {code:'bad',message:'读数与采集方式不一致。'};
    if (imports.length>0 && imports.length!==need.length)
      return {code:'bad',message:'同一轮请统一导入波形或统一手填，不能混用。'};
    for(const k of imports) {
      const a=details[k];
      if (a.channel!==cfg.channel || a.f!==numeric(cfg.frequency) ||
        ![a.peak,a.rms,a.fraction,a.coherence].every(Number.isFinite) || a.rms<0 ||
        a.fraction<0 || a.fraction>1 || a.coherence<0 || a.coherence>1 ||
        Math.abs(a.peak-v[k])>1e-6)
        return {code:'bad',message:'波形信息与设置不一致，请重新导入。'};
      if(cfg.channel==='PD0' && a.max>=supply-.10)
        return {code:'bad',message:'PD0 反偏余量不足，减弱强光复测。'};
    }
    const noise=Math.max(floor,v.dark,v.blocked,details.dark?.rms||0,details.blocked?.rms||0);
    const ref=(v.before+v.after)/2;
    const drift=ref?Math.abs(v.before-v.after)/ref:Infinity;
    const shared={noise,ref,drift,mode:imports.length?'CSV':'手填'};
    if (v.blocked>Math.max(v.dark,floor)*3 && v.blocked>Math.min(v.before,v.after)*.10)
      return {...shared,code:'blocked',message:'挡光后仍有明显同频量，排查漏光、电串扰和地线。'};
    if (Math.min(v.before,v.after)<=5*noise)
      return {...shared,code:'weak',message:side?'0° 参考未超过噪声的 5 倍，先检查正向照射。':'裸光不足噪声的 5 倍以上，不能据此判断透光。'};
    if (drift>.10+1e-12) return {...shared,code:'drift',message:side?'0° 前后漂移超过 10%，检查回位、光源和供电。':'前后裸光漂移超过 10%，固定灯和板后重测。'};
    for(const k of need.filter(k=>!['dark','blocked'].includes(k))) {
      if (details[k] && v[k]>5*noise && details[k].coherence<.90)
        return {...shared,code:'tone',message:label(k)+'载频或相位不稳，核对频率并取稳定段。'};
    }
    if (cfg.channel==='ADC0' && (Math.min(v.before,v.after)<20 ||
        imports.length && Math.min(details.before.fraction,details.after.fraction)<.54))
      return {...shared,code:'adc',message:'ADC0 裸光未达到 20 mV 和载波占比初筛条件，核对光源。'};
    const ans={...shared,code:'ok',message:'可作相对比较',ratios:{},low:[],warnings:[]};
    if(cfg.kind==='bare') return {...ans,message:'裸光可分辨，接下来可加样品'};
    for(const k of samplesFor(cfg)) {
      if (v[k]<=5*noise) {ans.low.push(k);continue;}
      ans.ratios[k]=v[k]/ref;
      if(ans.ratios[k]>1) ans.warnings.push(label(k)+(side?'高于 0°，检查光轴、回位与反射':'高于裸光，检查聚光、反射与位置'));
    }
    if(ans.low.length) {
      ans.code='low';
      ans.message=ans.low.map(label).join('、')+'未超过可分辨门槛，保留原读数';
    }
    return ans;
  }

  function reused(records,cfg){
    const traces=new Map(),files=new Map(),matches=[];
    for(const [i,r] of records.entries()){
      for(const k of rowsFor(cfg.seam,cfg.kind)){
        const item=r.details?.[k], id=item?.windowId, raw=item?.sha256;
        const has=v=>typeof v==='string'&&/^[0-9a-f]{64}$/.test(v);
        const place='第 '+(i+1)+' 轮'+peakName(k,cfg.kind);
        if(has(raw)&&files.has(raw))matches.push(files.get(raw)+'和'+place+'来自同一原文件');
        else if(has(id)&&traces.has(id))matches.push(traces.get(id)+'与'+place+'的分析窗记录相同');
        if(has(id))traces.set(id,place);
        if(has(raw))files.set(raw,place);
      }
    }
    return matches;
  }

  function evaluate(records,cfg,g) {
    const rows=records.map(r=>evaluateRow(r,cfg));
    const out={rows,summary:{},reasons:[]};
    const good=rows.filter(r=>r.ratios);
    const duplicates=reused(records,cfg);
    if(duplicates.length)out.reasons.push('波形重复。'+duplicates[0]+'，请核对是否重复导入。相同采样不能证明两次独立测试。');
    if (cfg.mode==='wave'&&records.some(r=>rowsFor(cfg.seam,cfg.kind).some(k=>{
      const d=r.details?.[k];
      if(!d&&String(r[k]??'').trim()==='')return false;
      return ![d?.windowId,d?.sha256].every(v=>typeof v==='string'&&/^[0-9a-f]{64}$/.test(v));
    })))out.reasons.push('缺少原文件或分析窗摘要，暂不汇总。请用桌面版 Edge 或 Chrome 重新导入波形。');
    if (!cfg.checked) out.reasons.push('核对灯位、角度、量程与削顶后再确认。');
    if (!cfg.measured) out.reasons.push('先核实实际尺寸与测量条件。');
    if (cfg.kind==='side') {
      try{out.layout=sideLayout(cfg);}catch(e){out.reasons.push(e.message);}
    } else if (cfg.kind==='sphere') {
      if (!g?.usable) out.reasons.push('当前几何位置不能区分穿壳与绕壳。');
      if (g?.code==='bypass') out.reasons.push('绕壳对照不能用作透壳数据。');
    } else if (!['sheet','bare'].includes(cfg.kind)) out.reasons.push('请选择样品类型。');
    if(good.length!==3 || records.length!==3) out.reasons.push(cfg.kind==='side'?'需三轮有效的 0° 参考。':'需三轮有效的裸光对照。');
    if(new Set(good.map(x=>x.mode)).size>1) out.reasons.push('三轮数据来源需一致。');
    if (out.reasons.length) return out;
    const refs=good.map(r=>r.ref),midRef=median(refs);
    const span=(Math.max(...refs)-Math.min(...refs))/midRef;
    out.referenceSpread=span;
    if(cfg.kind==='side'&&span>.15+1e-12){
      out.reasons.push('三轮 0° 参考极差超过中位数 15%，检查灯位、环境光和电源后重测。');
      return out;
    }
    if(cfg.kind==='bare') {
      if(span>.15+1e-12)out.reasons.push('三轮裸光参考的极差超过中位数 15%，检查位置、环境光和电源后重测。');
      else out.bare=midRef;
      return out;
    }
    for (const k of samplesFor(cfg)) {
      const ratios=good.map(r=>r.ratios[k]);
      if (!ratios.every(Number.isFinite)) {out.reasons.push(peakName(k)+'未得到三次可分辨读数。');continue;}
      const mid=median(ratios), min=Math.min(...ratios), max=Math.max(...ratios);
      out.summary[k]={mid,min,max,repeat:(max-min)/mid<=.15+1e-12,above:max>1};
    }
    if(out.summary.clear && out.summary.seam) out.relativeSeam=median(good.map(r=>r.ratios.seam/r.ratios.clear));
    return out;
  }
  // Both packs must first pass PCB2Records.restore, which replays every raw file.
  function compareSide(sessions) {
    if(!Array.isArray(sessions)||sessions.length!==2)throw Error('请选择同高和低位两个原始记录 ZIP。');
    const paired=sessions.map(data=>{
      const c=data.config;
      if(c.kind!=='side'||c.mode!=='wave'||c.seam!==false||!Array.isArray(data.rows)||data.rows.length!==3||
         c.checked!==true||c.measured!==true||typeof c.sample!=='string'||!c.sample.trim()||c.sample.length>72)
        throw Error('要用同板、已核对条件并填写板号的两组三角度原始波形。');
      if(data.rows.some(row=>sideKeys.some(k=>!row.details?.[k])))throw Error('每组需要 18 份独立波形。');
      const result=evaluate(data.rows,c);
      if(!Number.isFinite(result.referenceSpread)||result.referenceSpread>.15+1e-12)
        throw Error('参考不稳定或采集无效。'+result.reasons.join(' '));
      return {c,result,rows:data.rows};
    }).sort((a,b)=>a.result.layout.drop-b.result.layout.drop);
    const [same,low]=paired, a=same.c,b=low.c;
    if(same.result.layout.drop!==0||!(low.result.layout.drop>0))throw Error('需要一组同高（填 0）和一组低位（大于 0）。');
    if(sessions[0].revision!==sessions[1].revision||a.sample.trim()!==b.sample.trim()||a.channel!==b.channel||
       ['sideRadius','frequency','supply','floor'].some(k=>numeric(a[k])!==numeric(b[k])))
      throw Error('两组板号、版本、测点、水平距离、载频、供电和分辨下限需一致。请保留原条件，分组查看。');
    if(reused([...same.rows,...low.rows],a).length)throw Error('两组出现重复波形或相同分析窗，需独立采集。');
    const changes={};
    for(const k of ['plus','minus']){
      const first=same.result.summary[k],last=low.result.summary[k];
      const stable=r=>r&&r.repeat&&!r.above;
      changes[k]={first,last,points:stable(first)&&stable(last)?100*(last.mid-first.mid):null};
    }
    return {same:same.result,low:low.result,changes,sample:a.sample.trim(),channel:a.channel};
  }
  return {compareSide,keys,allKeys,names,numeric,geometry,sideLayout,trace,evaluateRow,evaluate,reused,rowsFor,peakName};
})();
if (typeof module==='object' && module.exports) module.exports=PCB2Bench;
