'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const Pin=require('../tools/rt1186_pins.js');
const html=fs.readFileSync(path.join(__dirname,'../hardware/PCB/RT1186接点核对.html'),'utf8');
const m=JSON.parse(html.match(/^const model=(.*);$/m)[1]);
assert.equal(m.uart.length,18);assert.equal(m.wireless.length,22);assert.equal(m.external.length,5);
assert(!m.wireless.some(r=>r[1]==='PCB2'||r[0]==='HEAD_RX'));
assert.equal(m.wireless[21][7],'J2-2');
for(const mode of ['uart','wireless']){
 const d=Pin.blank(m,mode),run=()=>Pin.analyze(m,d);
 assert.equal(run().ready,0);
 d.name='fixture';d.source='reference only';d.checks.fill(true);
 m[mode].forEach((r,i)=>d.rows[i]=[r[0],r[7],r[5],r[6].split(' ')[0],'3.30','已查无冲突','fixture']);
 assert.equal(run().ready,d.rows.length);assert.deepEqual(run().issues,[]);
 assert(!run().purchase_approved&&!run().power_approved);
 const baseline=structuredClone(d.rows);
 for(const [idx,value,n] of [[1,'j2.01',2],[1,'Ｊ２－０１',2],[2,'gpio_ad_12',2],[4,'1.8',1],[4,'3.3V',1],[4,'5.0',1],[5,'冲突',1],[5,'未引出',1]]){
  d.rows=structuredClone(baseline);d.rows[1][idx]=value;assert.equal(run().hard,n,value);
 }
 d.rows=structuredClone(baseline);d.rows[2][2]='GPIO_AD_10';assert.equal(run().alternate,1);
 d.rows[2][3]='other';assert.equal(run().rows[2].review.length,2);
 d.rows[0][6]='=SUM(1,2)';d.name='  +100';
 const csv=Pin.csv(m,d);assert(csv.includes(`"'=SUM(1,2)"`));assert(csv.includes(`"'  +100"`));
 assert.equal(csv.trim().split(/\r\n/).length,d.rows.length+1);
 for(const bad of [{id:'bad'},{rows:d.rows.slice(1)},{mode:'invalid'},{checks:[true]},{name:'a\nb'}]){
   assert.throws(()=>Pin.analyze(m,{...d,...bad}));
 }
}
console.log('Two pin sets, conflicts, alternate functions, pending information and CSV export OK');
