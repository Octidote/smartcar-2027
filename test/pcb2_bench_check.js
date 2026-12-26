/* Pure numerical tests. Signals generated here are not physical captures. */
'use strict';
const assert=require('node:assert/strict');
const {test}=require('node:test');
const B=require('../tools/pcb2_bench.js');
const geometry={diameter:240,center:120,wall:2,height:266.9062,offset:0,lamp:15,distance:150,error:5};
const base={channel:'PD0',frequency:40000,floor:0.01,supply:3.3,seam:true,
  kind:'sphere',checked:true,measured:true};
const row={dark:.005,blocked:.015,before:1.02,after:.98,clear:.8,seam:.45};
const near=(a,b,eps=1e-7)=>assert.ok(Number.isFinite(a)&&Math.abs(a-b)<eps,a+' differs from '+b);
const geom=d=>B.geometry({...geometry,distance:d});
const evalOne=(patch={},opt={})=>B.evaluateRow({...row,...patch},{...base,...opt});
const sum=(rs=[row,row,row],config={},g=geom(150))=>B.evaluate(rs,{...base,...config},g);

test('D1 uses window and finite segment to classify distances and both shell contacts',()=>{
  assert.deepEqual([50,60,150,200,220,240,250,300].map(d=>geom(d).code),
    ['inside','nearEnd','cross','cross','uncertain','uncertain','uncertain','bypass']);
  const g=geom(150);
  near(g.d,93.7957501200093);near(g.angle,65.8071599126);
  near(g.spots[0][0],54.8840396566);
  near(g.spots[1][1],90.163329573);
  assert.ok(g.wallPath>4&&g.wallPath<8);
  for(const p of g.spots)near(Math.hypot(p[0],p[1]-g.H),g.R);
  near(geom(250).d-120,3.01039400487);
  assert.equal(B.geometry({...geometry,distance:250,error:1}).code,'bypass');
  const off=B.geometry({...geometry,center:150,height:296.9062,lamp:45});
  near(off.d,g.d);near(off.spots[0][1]-g.spots[0][1],30);
  const wide=geom(20000);
  near(wide.d,Math.hypot(36.8267,146.9062));
});
test('nonphysical and missing inputs cannot yield a geometry pass',()=>{
  for(const p of [{wall:120},{diameter:-5},{height:''},{lamp:300},{distance:35},{error:0},
                   {center:119},{wall:0},{distance:'Infinity'},{offset:undefined}])
    assert.throws(()=>B.geometry({...geometry,...p}));
  assert.equal(B.geometry({...geometry,height:205}).usable,false);
  assert.equal(B.geometry({...geometry,wall:20,distance:200}).usable,false);
  assert.equal(B.geometry({...geometry,offset:20}).P[0],56.8267);
  assert.notEqual(B.geometry({...geometry,offset:-20}).d,geom(150).d);
});
test('round medians, paired seam ratios and range use actual before/after reference',()=>{
  const s=sum([{...row,clear:.79,seam:.32},{...row,clear:.84,seam:.49},row]);
  near(s.summary.clear.mid,.8);near(s.summary.seam.mid,.45);near(s.relativeSeam,.45/.8);
  near(s.summary.clear.max,.84);near(s.summary.clear.min,.79);
  assert.equal(s.summary.seam.repeat,false);assert.equal(s.summary.clear.repeat,true);
  assert.equal(s.reasons.length,0);near(s.rows[0].drift,.04);
  const high=sum([{...row,clear:1.11},row,row]);
  assert.equal(high.summary.clear.above,true);near(high.summary.clear.max,1.11);
});
test('weak or absent signals, clipped supply, shadows and baseline drift fail closed',()=>{
  for(const [patch,expected] of [[{dark:''},'empty'],[{seam:'0xAB'},'bad'],[{before:'2mV'},'bad'],
    [{after:-1},'bad'],[{seam:'1e500'},'bad'],[{blocked:.3},'blocked'],
    [{before:0,after:0,blocked:.005},'weak'],[{dark:.21},'weak'],[{after:.80},'drift'],
    [{clear:0},'low'],[{clear:.075},'low']]) assert.equal(evalOne(patch).code,expected);
  assert.equal(evalOne({}, {floor:''}).code,'bad');
  assert.equal(evalOne({}, {supply:5}).code,'bad');
  assert.equal(evalOne({}, {supply:'3,3'}).code,'bad');
  assert.equal(evalOne({}, {frequency:10000}).code,'bad');
  assert.equal(evalOne({}, {channel:'ADC0'}).code,'adc');
  assert.equal(evalOne({before:1.05,after:.95}).code,'ok');
  assert.equal(evalOne({before:1.0501,after:.95}).code,'drift');
  assert.equal(evalOne({before:.1,after:.1,dark:.02}).code,'weak');
  const low=sum([{...row,seam:0},row,row]);
  assert.equal(low.summary.seam,undefined);near(low.summary.clear.mid,.8);assert.equal(low.relativeSeam,undefined);
});
test('three compatible rounds and actual settings required, bypass has no shell estimate',()=>{
  for(const s of [sum([row]),sum([row,row,row],{checked:false}),sum(undefined,{measured:false}),
                  sum(undefined,{},geom(300)),sum(undefined,{},geom(250)),sum(undefined,{},null),
                  sum([row,row,{...row,dark:''}])])assert.deepEqual(s.summary,{});
  assert.equal(sum(undefined,{kind:'sheet',seam:false},null).summary.seam,undefined);
  const bare={...row,clear:'',seam:''};
  const check=sum([bare,bare,bare],{kind:'bare',seam:false},null);
  near(check.bare,1);assert.deepEqual(check.summary,{});
});
function signal({adc=false,rate=1e6,n=5000,f=40000,amp=.05,bias=adc?1.65:.1,
    supply=3.3,ref=1.65,phi=.53,jitter=0,extra=0}={}) {
  const data=[adc?'time_s,adc0_v,ref165_v,supply_v':'time_s,pd0_v,supply_v'];
  for(let i=0;i<=n;i++){
    const t=(i+jitter*Math.sin(i))/rate;
    const y=bias+amp*Math.cos(2*Math.PI*t*f+phi)+extra*Math.sin(2*Math.PI*t*10000);
    data.push([t-.001,y,...(adc?[ref]:[]),supply].join(','));
  }
  return data.join('\r\n');
}
const trace=(o={},f=40000)=>B.trace(signal(o),o.adc?'ADC0':'PD0',f);
test('40 kHz trace amplitude is peak, DC and other bands are separate',()=>{
  const ideal=trace({rate:1.28e6,n:5120});
  near(ideal.peak,50);near(ideal.bias,.1);near(ideal.rms,50/Math.SQRT2);
  near(ideal.fraction,1);near(ideal.coherence,1);near(ideal.seconds,.004);
  const mixed=trace({rate:1.28e6,n:5120,adc:true,extra:.05});
  near(mixed.peak,50);near(mixed.fraction,.5);
  assert.ok(trace({f:10000}).peak<1e-6);
  assert.ok(trace({jitter:.065}).peak>49.6);
  const text=signal().replaceAll(',3.3\r\n','\r\n').replace(',supply_v','').replace(/,3\.3$/,'');
  assert.equal(B.trace('\ufeff'+text,'PD0',40000).supply,null);
  assert.ok(trace({f:40150},40150).peak>49.6);
});
test('gaps, malformed time or samples, wrong channels, clipping and reference errors are rejected',()=>{
  for(const p of [{n:3999},{rate:760000},{bias:3.2},{supply:3.41},{adc:true,ref:1.8},
                  {adc:true,bias:1.76},{adc:true,amp:1.60},{bias:-.2}])assert.throws(()=>trace(p));
  for(const csv of ['time_s,pd0_v\n0,NaN','time_s,pd0_v\n0,0\n0,1','time_s,pd0_v\n0,','time_s,pd0_v,pd0_v\n1,2,3',
                    'time_s,pd0_v\n0,1,2','time_s,wrong\n0,.2',signal({adc:true})])assert.throws(()=>B.trace(csv,'PD0',40000));
  assert.throws(()=>B.trace(signal(),'ADC0',40000));
  assert.throws(()=>B.trace(signal(),'PD0',0));assert.throws(()=>B.trace(signal(),'wrong',40000));
});
test('waveform metadata cannot be mixed with manual entries, changed frequency or unstable tones',()=>{
  const details=Object.fromEntries(B.keys.map(k=>[k,trace({rate:1.28e6,n:5120,amp:row[k]/1000})]));
  const full={...row,details};assert.equal(evalOne(full).code,'ok');
  const withPatch=p=>({...details,clear:{...details.clear,...p}});
  assert.equal(evalOne({details:{before:details.before}}).code,'bad');
  for (const x of [{f:40001},{channel:'ADC0'},{peak:.45},{fraction:-1}])assert.equal(evalOne({details:withPatch(x)}).code,'bad');
  assert.equal(evalOne({details:withPatch({coherence:.8})}).code,'tone');
  assert.equal(evalOne({details:withPatch({max:3.23})}).code,'bad');
  assert.equal(evalOne({details:{...details,dark:{...details.dark,rms:.22}}}).code,'weak');
  assert.deepEqual(sum([full,row,row]).summary,{});
});
test('ADC0 additional gain and purity screens apply only to amplified bare trace',()=>{
  const r={...row,before:40,after:40,seam:4,clear:15};
  const details=Object.fromEntries(B.keys.map(k=>[k,trace({adc:true,rate:1.28e6,n:5120,amp:r[k]/1000})]));
  assert.equal(evalOne({...r,details},{channel:'ADC0'}).code,'ok');
  details.after.fraction=.5;
  assert.equal(evalOne({...r,details},{channel:'ADC0'}).code,'adc');
});
