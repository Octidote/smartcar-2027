/* Feed stored stationary evidence through the JavaScript evaluator. */
'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const R=require('../tools/swc_ring.js');
const baseline=2551283837;
async function run(dir,mount,board,meta=''){
  const data=R.blank();
  Object.assign(data,{board,condition:'卓越,"角度复核"',mount:String(mount),margin:'0.5',notes:'synthetic',confirmed:true});
  if(meta){
    data.kind='SWF1';
    data.calibration=JSON.parse(fs.readFileSync(meta,'utf8'));
  }
  for(const [i,n] of R.labels.entries()){
    const name=n+'.bin';
    await R.insert(data,i,name,fs.readFileSync(path.join(dir,name)),baseline);
  }
  return data;
}
async function test(dir,d){
  const restored=await R.restore(JSON.parse(JSON.stringify(d)),baseline);
  assert.deepEqual(d,restored);
  const report=R.evaluate(restored,baseline);
  assert.equal(report.valid,21);
  assert.equal(report.rows[0].hits,0);
  assert.equal(report.power_approved,false);
  const zip=await R.pack(d,baseline);
  fs.writeFileSync(path.join(dir,'js-export.zip'),new Uint8Array(await zip.arrayBuffer()),{flag:'wx'});
  for(const edit of [
    x=>x.schema='bogus',x=>x.rows.pop(),x=>x.rows[3].hex+='00',
    x=>x.rows[2].sha='f'.repeat(64),x=>x.rows[1].name='a15.bin',
    x=>x.board='',x=>x.front=false,x=>x.rows[0].margin='1',
    x=>x.rows[20]={...x.rows[0],name:'p10.bin'},x=>x.kind='SWF1',
    x=>x.rows[2].hex=x.rows[2].hex.slice(0,100)+'aa'+x.rows[2].hex.slice(102)
  ]){
    const bad=structuredClone(d);edit(bad);
    await assert.rejects(R.restore(bad,baseline),String(edit));
  }
  const p=R.blank(),b=fs.readFileSync(path.join(dir,'dark.bin'));
  p.board='PCB2-01';
  await R.insert(p,0,'dark.bin',b,baseline);
  await assert.rejects(R.insert(p,1,'other.bin',b,baseline),/重复/);
  await assert.rejects(R.insert(p,2,'dark.bin',b,baseline),/另一档/);
  await assert.rejects(R.insert(p,0,'dark.bin',b.subarray(3),baseline),/字节/);
  for(const index of [0,23,65,90,97,2329]){
    const bytes=Uint8Array.from(b);bytes[index]^=1;
    assert.throws(()=>R.parse(bytes,baseline));
  }
  for(const margin of ['','NaN','0','-1','11.25','1e-6']){
    const bad={...d,margin};assert.equal(R.evaluate(bad,baseline).status,'incomplete');
    assert.throws(()=>R.manifest(bad));
  }
  for(const condition of ['=cmd',' ＋hello','','a\nb']){
    assert.throws(()=>R.evaluate({...d,condition},baseline));
  }
  await assert.rejects(R.pack({...d,confirmed:false},baseline));
  await assert.rejects(R.pack({...d,notes:''},baseline));
}
module.exports={run};
if(require.main===module)(async()=>{
  if(process.argv.length<=2){
    const d=R.blank();
    R.validate(d);
    assert.equal(R.labels.length,21);assert.equal(R.grid.length,21);
    assert.equal(R.grid[9],180);assert.equal(R.grid[16],-22.5);
    assert.throws(()=>R.evaluate(d,baseline));
    assert.throws(()=>R.metadata({},'LAB-SYNTH'));
    assert.throws(()=>R.parse(new Uint8Array(5096),baseline));
    console.log('Run test_swc_ring.py for the independent 21-file replay and stored ZIP test.');
    return;
  }
  const [dir,mount='0',board='LAB-SYNTH',meta='',flag='']=process.argv.slice(2);
  const d=await run(dir,mount,board,meta);
  if(flag==='test')await test(dir,d);
  console.log(JSON.stringify(R.evaluate(d,baseline)));
})().catch(e=>{console.error(e);process.exitCode=1});
