/* Compare static bench poses using the model embedded in the current offline tool.
 * Missing positions and clipped views are deliberately retained. */
'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const Sight=require('./pcb2_sight.js');
const dir=path.resolve(__dirname,'../hardware/PCB/PCB2-单路透光打样');
const page=fs.readFileSync(path.join(dir,'球外视野检查.html'),'utf8');
const data=JSON.parse(page.match(/const MODEL=(.+);<\/script>/)[1]);
assert.equal(data.ordered,'3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e');
const engine=Sight.make(data);
const positions=[150,200,225,250,275,300,350,400,600];
const offsets=[-20,0,10,20,40,60,80];
// Nearest sample of a continuous interval extending to the farthest test.
function nearest(fn,azimuth,bit){
  let first=null;
  for(let d=600;d>=100;d--){
    const r=fn(d,azimuth);
    if(!(r.mask&bit))break;
    first=d;
  }
  return first;
}
function evaluate(diameter,shift,pitch,light){
  const cfg={diameter,center:diameter/2,height:data.presets[diameter],light,pitch,trim:0,
             distance:300,azimuth:0,margin:5,shift};
  const fn=engine.prepare(cfg);
  const front=nearest(fn,0,1),back=nearest(fn,180,16);
  const result=positions.map(d=>{
    const scan=Sight.scan(fn,d);
    return [diameter,shift,pitch,light,d,front,back,scan.nominal,scan.seen,scan.pairs,
            fn(d,0).mask,fn(d,22.5).mask,fn(d,180).mask];
  });
  return result;
}
function run(){
  const lines=['diameter_mm,shift_mm,head_pitch_deg,source_height_mm,distance_mm,front_D1_nearest_mm,rear_D5_nearest_mm,zero_margin_deg,visible_deg,adjacent_deg,mask_0,mask_22_5,mask_180'];
  for(const d of [240,250])for(const [a,h] of [[0,15],[-5,15],[5,15],[0,5],[0,25]]){
    const cases=new Map();
    for(const shift of offsets){
      const rows=evaluate(d,shift,a,h);cases.set(shift,rows);
      if(d===240&&a===0&&h===15){
        console.log('shift, nearest D1/D5, visible at 200/250/300, adjacent at 300 =',
          shift,rows[0][5],rows[0][6],rows[1][8],rows[3][8],rows[5][8],rows[5][9]);
      }
      lines.push(...rows.map(r=>r.join(',')));
    }
    if(a===0)cases.get(-20).forEach((r,i)=>{
      const s=cases.get(20)[i];
      assert.deepEqual(r.slice(5,10),[s[6],s[5],...s.slice(7,10)]);
    });
  }
  return lines.join('\n')+'\n';
}
const output=path.resolve(__dirname,'../test/pcb2-shift.csv');
if(require.main===module){
  if(process.argv.length===3&&process.argv[2]==='--write')
    fs.writeFileSync(output,run(),{flag:'wx'});
  else if(process.argv.length===2)
    assert(fs.readFileSync(output,'utf8').replace(/\r\n/g,'\n')===run(),'Stored shift comparison is stale');
  else throw Error('Use --write only for the first build. Later runs compare against the stored CSV.');
}
module.exports={evaluate,nearest};
