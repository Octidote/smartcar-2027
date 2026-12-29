/* Explicit column / unit selection for oscilloscope exports with a time column.
 * A file is never modified. The bench parser validates the normalized window. */
const ScopeCSV=(()=>{
  'use strict';
  const scales={time:{s:1,ms:1e-3,us:1e-6,ns:1e-9},volts:{V:1,mV:1e-3,uV:1e-6}};
  const labels={time_s:'时间',pd0_v:'PD0',adc0_v:'ADC0',ref165_v:'REF165',supply_v:'供电'};
  const names=ch=>{
    if(ch==='PD0')return ['time_s','pd0_v','supply_v'];
    if(ch==='ADC0')return ['time_s','adc0_v','ref165_v','supply_v'];
    throw Error('测点不明。');
  };
  const units=k=>k==='time_s'?scales.time:scales.volts;
  const delimiters={comma:',',tab:'\t',semi:';'};
  function split(line,mode) {
    if(!Object.hasOwn(delimiters,mode))throw Error('需要选择分隔符。');
    const sep=delimiters[mode];
    if(line.length>8192)throw Error('行过长，请另存逐点的文本数据。');
    const out=[];
    for(let i=0;i<=line.length;){
      if(out.length>=64)throw Error('超过 64 列，请仅导出采样数据。');
      let value='';
      if(line[i]==='"'){
        let closed=false;
        for(i++;i<line.length;i++){
          if(line[i]!=='"'){value+=line[i];continue;}
          if(line[i+1]==='"'){value+='"';i++;continue;}
          closed=true;i++;break;
        }
        if(!closed)throw Error('列内引号不配对。');
        while(line[i]===' ')i++;
        if(i<line.length&&line[i]!==sep)throw Error('引号后出现非分隔字符。');
      }else{
        const j=line.indexOf(sep,i);
        value=line.slice(i,j===-1?line.length:j);i=j===-1?line.length:j;
        if(value.includes('"'))throw Error('请使用标准 CSV 引号。');
      }
      out.push(value.trim());i++;
    }
    return out;
  }
  function linesOf(text){
    if(typeof text!=='string'||!text.trim()||text.length>12*1024*1024||text.includes('\0'))
      throw Error('请导出带时间列的文本 CSV，最多 12 MiB。');
    const lines=text.replace(/^\ufeff/,'').trimEnd().split(/\r\n|\n|\r/);
    if(lines.length>400000)throw Error('请截取不超过 40 万行的一段稳定记录。');
    return lines;
  }
  function columns(channel,config){
    if(!config||!config.map||!Number.isSafeInteger(config.start)||config.start<1||
       !Number.isSafeInteger(config.count)||config.count<0||!Object.hasOwn(delimiters,config.sep))
      throw Error('起始行从 1 计，读取行数填非负整数。0 代表读到文件结尾。');
    const result=[],seen=new Set();
    for(const key of names(channel)){
      const m=config.map[key];
      if(channel==='PD0'&&key==='supply_v'&&(!m||m.col===0))continue;
      if(!m||!Number.isInteger(m.col)||m.col<1||m.col>64)throw Error('请核对'+labels[key]+'列号。');
      if(seen.has(m.col))throw Error('同一列不能兼作两个测点。');
      if(!Object.hasOwn(units(key),m.unit))throw Error('请选择'+labels[key]+'的原始单位。');
      seen.add(m.col);result.push({key,col:m.col,unit:m.unit,scale:units(key)[m.unit]});
    }
    return result;
  }
  function convert(text,channel,config,api){
    const cols=columns(channel,config), lines=linesOf(text);
    const stop=config.count?config.start-1+config.count:lines.length;
    if(config.start>lines.length||stop>lines.length)throw Error('读取范围超过文件总行数 '+lines.length+'。');
    const output=[cols.map(c=>c.key).join(',')],maxCol=Math.max(...cols.map(c=>c.col));
    let width=0,first,last,min=Infinity,max=-Infinity,step=0;
    const times=[],signal=[];
    for(let i=config.start-1;i<stop;i++){
      let fields;
      try{fields=split(lines[i],config.sep);}catch(e){throw Error('第 '+(i+1)+' 行。'+e.message);}
      if(!width)width=fields.length;
      if(fields.length!==width||width<maxCol)throw Error('第 '+(i+1)+' 行列数不符，核对起始行、分隔符和列号。');
      const row=cols.map(c=>{
        const v=api.numeric(fields[c.col-1])*c.scale;
        if(!Number.isFinite(v))throw Error('第 '+(i+1)+' 行第 '+c.col+' 列无有效数字。请核对表头、空行和单位。');
        return v;
      });
      const [t,y]=row;
      if(last!==undefined){
        if(!(t>last))throw Error('第 '+(i+1)+' 行时间没有递增。只截取一段连续采样。');
        step=Math.max(step,t-last);
      }else first=t;
      last=t;
      min=Math.min(min,y);max=Math.max(max,y);
      signal.push(y);times.push(t-first);
      output.push(row.join(','));
    }
    if(times.length<2)throw Error('需要一段连续采样。');
    const csv=output.join('\n')+'\n';
    return {csv,times,signal,min,max,first,last,step,
      mapping:{sep:config.sep,start:config.start,count:times.length,cols:cols.map(({key,col,unit})=>({key,col,unit}))}};
  }
  function preview(file,channel,config,api,freq){
    const v=convert(file,channel,config,api);
    let samples;
    const trace=api.trace(v.csv,channel,freq,w=>{samples=w;});
    const len=trace.samples,span=trace.seconds;
    const extrema=new Array(480).fill(null);
    for(let i=0;i<len;i++){
      const k=Math.min(Math.floor(480*v.times[i]/span),479);
      const y=v.signal[i],pair=extrema[k]||[y,y];
      pair[0]=Math.min(y,pair[0]);pair[1]=Math.max(y,pair[1]);extrema[k]=pair;
    }
    // Do not report a carrier estimate from a dark field or guess probe attenuation.
    const subset=[];
    for(let i=0;i<len&&v.times[i]<=5/freq;i++)subset.push([v.times[i],v.signal[i]]);
    return {...v,trace,extrema,subset,samples};
  }
  return {names,units,labels,split,columns,linesOf,convert,preview};
})();
if(typeof module==='object'&&module.exports)module.exports=ScopeCSV;
