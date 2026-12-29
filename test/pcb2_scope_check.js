'use strict';
const test=require('node:test'), assert=require('node:assert/strict');
const B=require('../tools/pcb2_bench.js'),S=require('../tools/pcb2_scope.js');
const close=(a,b,delta=1e-6)=>assert.ok(Math.abs(a-b)<delta,[a,b]);
const map={pd0_v:{col:2,unit:'mV'},time_s:{col:3,unit:'us'},supply_v:{col:1,unit:'V'}};
const settings={start:4,count:0,sep:'comma',map};
function sample({ref=1650,adc=false,rate=1e6,badAt=null,probe=0,delim=',',n=5101}={}){
 const rows=['"Oscilloscope, sample"','CH2,CH1,TIME,CH3','V,mV,us,mV'];
 for(let i=0;i<n;i++){
   const y=50*Math.cos(2*Math.PI*40000*i/rate+probe)+(adc?1650:110);
   rows.push(['"3.300"',i===badAt?'':y.toExponential(14),(i/rate-.001)*1e6,ref].join(delim));
 }
 return '\ufeff'+rows.join('\r\n')+'\r\n';
}
const wave=sample(),read=(file=wave,cfg=settings,ch='PD0')=>S.preview(file,ch,cfg,B,40000);
test('header, quotes, delimiters, column order, negative times and units',()=>{
 assert.deepEqual(S.split('"one, two",,"""three""",four,','comma'),['one, two','','"three"','four','']);
 for(const [sep,delim] of [['comma',','],['tab','\t'],['semi',';']]){
   const p=read(sample({delim}),{...settings,sep});
   close(p.trace.peak,50,.35);close(p.first,-.001);close(p.last,.0041);
   assert.equal(p.extrema.length,480);assert(p.subset.length>=120);
   assert.equal(p.samples.length,5120);
   assert.deepEqual(B.trace(p.csv,'PD0',40000),p.trace);
   assert.equal(p.mapping.count,5101);
   assert.equal(p.csv.split('\n')[0],'time_s,pd0_v,supply_v');
 }
});
test('different simultaneous units for ADC0 and reference, explicit skip for PD0 supply',()=>{
 const adcCfg={...settings,map:{...map,adc0_v:map.pd0_v,ref165_v:{col:4,unit:'mV'}}};
 // Resampling a 25-point period onto 32 samples introduces ~1.3 µV DC interpolation error.
 close(read(sample({adc:true}),adcCfg,'ADC0').trace.bias,1.65,2e-6);
 assert.throws(()=>read(sample({adc:true,ref:1300}),adcCfg,'ADC0'),/REF165/);
 const noV={...settings,map:{...map,supply_v:{col:0,unit:''}}};
 assert.equal(read(wave,noV).trace.supply,null);
 assert.throws(()=>read(sample({adc:true}),{...adcCfg,map:{...adcCfg.map,supply_v:{col:0,unit:'V'}}},'ADC0'));
 const cut=read(wave,{...settings,start:10,count:4001});
 assert.equal(cut.mapping.count,4001);close(cut.first,-.000994);
 assert.deepEqual(cut.mapping.cols.map(x=>x.col),[3,2,1]);
});
test('incompatible units, shape, blank cells, overlap and interrupted capture fail',()=>{
 for(const c of [{sep:'tab'},{sep:'bad'},{start:1},{start:0},{start:2.5},{count:4000},{count:5200},{count:-1},
    {map:{...map,pd0_v:map.time_s}},{map:{...map,pd0_v:{col:1,unit:'mV'}}},{map:{...map,time_s:{col:3,unit:'s'}}},
    {map:{...map,pd0_v:{col:2,unit:'V'}}},{map:{...map,time_s:{col:3,unit:'V'}}},
    {map:{...map,time_s:{col:6,unit:'us'}}},{map:{...map,supply_v:{col:4,unit:'mV'}}}]){
   assert.throws(()=>read(wave,{...settings,...c}));
 }
 const rows=wave.split('\r\n');
 for(const w of [sample({rate:500000}),sample({badAt:62}),sample({n:3000}),wave+'\u0000',
                  rows.slice(0,88).concat(rows.slice(89)).join('\n'),rows.slice(0,3000).concat(rows.slice(2999)).join('\n'),
                  rows.slice(0,9).concat(['1,2,3'],rows.slice(10)).join('\n')])assert.throws(()=>read(w));
 for(const text of ['"abc','a"b,c','"abc"x,c',','.repeat(80)])assert.throws(()=>S.split(text,'comma'));
});
test('same analyzed waveform under different file names cannot pass as three trials',()=>{
 const id='f'.repeat(64);
 const data=[{details:{dark:{windowId:id,file:'a'}}},{details:{after:{windowId:id,file:'b'}}}];
 assert.equal(B.reused(data,{kind:'bare'}).length,1);
 const x=read(wave).samples,y=read(wave,{...settings,count:4001}).samples;
 assert.deepEqual(x,y);assert.notDeepEqual(x,read(sample({probe:.05})).samples);
 const row={dark:0.01,blocked:0.01,before:30,after:30};
 const cfg={kind:'bare',channel:'PD0',frequency:40000,checked:true,measured:true,supply:3.3,floor:.1};
 const records=[1,2,3].map(()=>({...row,details:Object.fromEntries(Object.entries(row).map(([key,peak])=>
    [key,{peak,rms:peak*.72,max:.1,channel:'PD0',f:40000,coherence:1,fraction:.99}]))}));
 assert.equal(B.evaluate(records,cfg).bare,30);
 for(const r of records)r.details.after.windowId=id;
 const suspect=B.evaluate(records,cfg);
 assert.equal(suspect.bare,undefined);
 assert.match(suspect.reasons[0],/波形重复/);
});
