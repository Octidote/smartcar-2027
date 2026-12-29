/* Synthetic signals only. Run with node --test test/pcb2_records_check.js (Node 22+). */
'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const api=require('../tools/pcb2_bench'),scope=require('../tools/pcb2_scope'),rec=require('../tools/pcb2_records');
const config={channel:'PD0',kind:'bare',mode:'wave',frequency:'40000',floor:'.01',
              supply:'3.3',checked:true,measured:true,seam:false};
const keys=api.rowsFor(false,'bare');
const fmt='pcb2-lab-1';
async function build(adc=false) {
  const sources=new Map(),rows=[];
  const channel=adc?'ADC0':'PD0';
  for(let i=0;i<3;i++){
    const row={details:{}};
    for (const [j,k] of keys.entries()) {
      const mapped=(i+j)%2!==0;
      const lines=[mapped?'sample':'time_s,'+(adc?'adc0_v,ref165_v,supply_v':'pd0_v')];
      for(let a=0;a<=4100;a++){
        const y=(adc?1.651:.1)+(j<2?.0002:.041)*Math.sin(2*Math.PI*a/25+.1*(4*i+j));
        lines.push(mapped?[a,1e3*y,1650,3.3].join('\t'):[a/1e6,y,...(adc?[1.65,3.3]:[])].join(','));
      }
      const raw=lines.join('\r\n'),file=new Blob([raw]);
      const m={time_s:{col:1,unit:'us'},[adc?'adc0_v':'pd0_v']:{col:2,unit:'mV'}};
      if(adc)Object.assign(m,{ref165_v:{col:3,unit:'mV'},supply_v:{col:4,unit:'V'}});
      let d,samples;
      if(mapped){
        const v=scope.preview(raw,channel,{start:2,count:0,sep:'tab',map:m},api,40000);
        d={...v.trace,mapping:v.mapping};samples=v.samples;
      }else d=api.trace(raw,channel,40000,x=>{samples=x;});
      row.details[k]={...d,...await rec.identify(file,samples),file:'仪器名可重复.csv'};
      row[k]=String(+d.peak.toFixed(8));
      sources.set(rec.rawName(i,k),file);
    }
    rows.push(row);
  }
  return {sources,data:{schema:fmt,revision:'test',config:{...config,channel},rows}};
}
const save=({sources,data})=>rec.pack(data,sources,'round,setting\n1,synthetic\n',api,scope);
const read=b=>rec.restore(b,'test',api,scope);
const record=build();
test('three rounds, mixed original units, ADC and PD0, repeat readback with original bytes',async()=>{
  for(const v of [await record,await build(true)]){
    const packed=await save(v);
    assert.equal(packed.type,'application/zip');
    const back=await read(packed);
    assert.deepEqual(back.data,v.data);assert.equal(back.sources.size,12);
    assert.ok(api.evaluate(back.data.rows,back.data.config).bare>40);
    for (const [key,value] of back.sources)assert.equal(await value.text(),await v.sources.get(key).text());
    assert.equal((await read(await save(back))).sources.size,12);
  }
});
test('partial session can be recovered, absent original or wrong settings refused',async()=>{
  const {data,sources}=await record;
  const d=structuredClone(data);d.rows[2]={details:{}};
  const active=new Map([...sources].slice(0,8));
  const packed=await save({data:d,sources:active});
  assert.equal((await read(packed)).sources.size,8);
  await assert.rejects(rec.restore(packed,'other',api,scope),/制板/);
  await assert.rejects(save({data,sources:active}),/缺原件/);
  for(const mutate of [
    r=>r.dark='90',
    r=>r.details.dark.f=38888,
    r=>r.details.dark.max=1,
    r=>r.details.dark.rms+=.1,
    r=>r.details.dark.windowId='0'.repeat(64),
    r=>r.details.dark.sha256='0'.repeat(64),
    r=>r.details.blocked.mapping.cols[1].unit='V',
    r=>r.details.blocked.mapping.cols[1].col=1,
    r=>r.details.blocked.mapping.count=0,
    r=>r.details.clear=r.details.dark,
    r=>delete r.details.dark,
  ]){
    const copy=structuredClone(data);mutate(copy.rows[0]);
    await assert.rejects(save({data:copy,sources}));
  }
});
test('reject truncated archive, bad checksum, directory errors and extra files',async()=>{
  const packed=await save(await record);
  const src=new Uint8Array(await packed.arrayBuffer());
  for (const i of [0,8,18,30,52,Math.floor(src.length*.5),src.length-255,src.length-1]){
    const bytes=src.slice();bytes[i]^=7;
    await assert.rejects(read(new Blob([bytes])));
  }
  await assert.rejects(read(packed.slice(0,-1)));
  await assert.rejects(read(new Blob([packed,'x'])));
});
test('different windows of one file, missing identifiers, wrong mode and long term bare drift',async()=>{
  const {data}=await record;
  const rows=structuredClone(data.rows);
  rows[1].details.before.sha256=rows[0].details.dark.sha256;
  assert.match(api.reused(rows,config)[0],/同一原文件/);
  assert.equal(api.evaluate(rows,config).bare,undefined);
  delete rows[1].details.before.sha256;
  assert.match(api.evaluate(rows,config).reasons.join(''),/摘要/);
  assert.equal(api.evaluate(rows,{...config,mode:'manual'}).bare,undefined);
  const manual=[1,1,1.151].map(x=>({dark:.01,blocked:.01,before:x,after:x}));
  const opt={...config,mode:'manual'};
  const bad=api.evaluate(manual,opt);
  assert.equal(bad.bare,undefined);assert.match(bad.reasons[0],/15%/);
  manual[2].before=manual[2].after=1.15;
  assert.equal(api.evaluate(manual,opt).bare,1);
  assert.equal(api.evaluate(manual,config).bare,undefined);
});
