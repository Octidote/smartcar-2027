/* PCB2 first article. Distances in mm. Peaks, noise and threshold in mV.
 * Public routines are shared by the offline page and the Node regression tests. */
const PCB2Bench = (() => {
  'use strict';
  const keys = ['dark','blocked','before','clear','seam','after'];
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
  const peakName = (k) => names[keys.indexOf(k)];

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
    return keys.filter(k=>kind==='bare' ? !['clear','seam'].includes(k) : seam || k!=='seam');
  }

  // One 160-cycle window with exactly 32 interpolated samples per cycle.
  // Matches tools/check_head_analog.py measure_tone on a stable capture.
  function trace(csv, channel, fHz) {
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
    const need=rowsFor(cfg.seam,cfg.kind);
    const details=record.details||{};
    const requested=need.filter(k=>String(record[k]??'').trim()!=='');
    if (requested.length<need.length) return {code:'empty',message:requested.length ?
      '还缺'+need.filter(k=>!requested.includes(k)).map(peakName).join('、'):'等待记录'};
    const v={};
    for (const k of need) {
      v[k]=numeric(record[k]);
      if (!(v[k]>=0 && v[k]<=3500)) return {code:'bad',message:peakName(k)+'峰值无效，单位为 mV。'};
    }
    const supply=numeric(cfg.supply), floor=numeric(cfg.floor);
    if (!(supply>=3.20 && supply<=3.40)) return {code:'bad',message:'先量 J1-1，供电须在 3.20–3.40 V 排查范围。'};
    if (!(floor>0 && floor<3500)) return {code:'bad',message:'先填实测分辨下限（正的 mV 值）。'};
    if (!['PD0','ADC0'].includes(cfg.channel)||!(numeric(cfg.frequency)>=38000&&numeric(cfg.frequency)<=42000))
      return {code:'bad',message:'核对测点和实测载频。'};
    const imports=need.filter(k=>details[k]);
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
      return {...shared,code:'weak',message:'裸光不足噪声的 5 倍以上，不能据此判断透光。'};
    if (drift>.10+1e-12) return {...shared,code:'drift',message:'前后裸光漂移超过 10%，固定灯和板后重测。'};
    for(const k of need.filter(k=>!['dark','blocked'].includes(k))) {
      if (details[k] && v[k]>5*noise && details[k].coherence<.90)
        return {...shared,code:'tone',message:peakName(k)+'载频或相位不稳，核对频率并取稳定段。'};
    }
    if (cfg.channel==='ADC0' && (Math.min(v.before,v.after)<20 ||
        imports.length && Math.min(details.before.fraction,details.after.fraction)<.54))
      return {...shared,code:'adc',message:'ADC0 裸光未达到 20 mV 和载波占比初筛条件，核对光源。'};
    const ans={...shared,code:'ok',message:'可作相对比较',ratios:{},low:[],warnings:[]};
    if(cfg.kind==='bare') return {...ans,message:'裸光可分辨，接下来可加样品'};
    for(const k of cfg.seam?['clear','seam']:['clear']) {
      if (v[k]<=5*noise) {ans.low.push(k);continue;}
      ans.ratios[k]=v[k]/ref;
      if(ans.ratios[k]>1) ans.warnings.push(peakName(k)+'高于裸光，检查聚光、反射与位置');
    }
    if(ans.low.length) {
      ans.code='low';
      ans.message=ans.low.map(peakName).join('、')+'低于可分辨门槛，保留原读数';
    }
    return ans;
  }

  function evaluate(records,cfg,g) {
    const rows=records.map(r=>evaluateRow(r,cfg));
    const out={rows,summary:{},reasons:[]};
    const good=rows.filter(r=>r.ratios);
    if (!cfg.checked) out.reasons.push('核对灯位、角度、量程与削顶后再确认。');
    if (!cfg.measured) out.reasons.push('先核实实际尺寸与测量条件。');
    if (cfg.kind==='sphere') {
      if (!g?.usable) out.reasons.push('当前几何位置不能区分穿壳与绕壳。');
      if (g?.code==='bypass') out.reasons.push('绕壳对照不能用作透壳数据。');
    } else if (!['sheet','bare'].includes(cfg.kind)) out.reasons.push('请选择样品类型。');
    if(good.length!==3 || records.length!==3) out.reasons.push('需三轮有效的裸光对照。');
    if(new Set(good.map(x=>x.mode)).size>1) out.reasons.push('三轮数据来源需一致。');
    if (out.reasons.length) return out;
    if(cfg.kind==='bare') {
      out.bare=median(good.map(r=>r.ref));
      return out;
    }
    for (const k of cfg.seam?['clear','seam']:['clear']) {
      const ratios=good.map(r=>r.ratios[k]);
      if (!ratios.every(Number.isFinite)) {out.reasons.push(peakName(k)+'未得到三次可分辨读数。');continue;}
      const mid=median(ratios), min=Math.min(...ratios), max=Math.max(...ratios);
      out.summary[k]={mid,min,max,repeat:(max-min)/mid<=.15+1e-12,above:max>1};
    }
    if(out.summary.clear && out.summary.seam) out.relativeSeam=median(good.map(r=>r.ratios.seam/r.ratios.clear));
    return out;
  }
  return {keys,names,numeric,geometry,trace,evaluateRow,evaluate,rowsFor,peakName};
})();
if (typeof module==='object' && module.exports) module.exports=PCB2Bench;
