/* Node offline playback and fail-closed invariants for the BFO1 browser reader. */
"use strict";
const path=require("node:path"),fs=require("node:fs"),assert=require("node:assert/strict");
const w=require("../tools/shadow_watch.js");
const example=require("./pcb2-srf-watch-synthetic.json");
const html=fs.readFileSync(path.resolve(__dirname,"../firmware/无线追灯时间图.html"),"utf8");
const weights=Number(html.match(/const EXPECTED_CRC=(\d+);/)[1]);
assert.equal(weights,2551283837);
const fixture=()=>Object.fromEntries(Object.entries(example.files).map(([k,b])=>[k,Buffer.from(b,"base64")]));
const frames=w.analyze(fixture(),0,weights);
assert.equal(frames.rows.length,223);
assert.equal(frames.packets.length,250);
assert.equal(frames.rows.filter(r=>r.request).length,174);
assert.equal(frames.rows.filter(r=>r.short?.gate).length,24);
assert.deepEqual(frames.events.filter(e=>!e.request&&e.first.rel>5).map(e=>[e.first.rel,e.next?.rel??null]),
 [[100,130],[260,270],[520,530],[670,760],[780,790],[1080,null]]);
assert.deepEqual(frames.comparison,{trip:1016,cut:12,last:996});
assert.equal(frames.rows.filter(r=>r.compareRequest).length,162);
assert.equal(frames.rows.find(r=>r.compareLatch).rel,1020);
assert.equal(frames.rows.findLast(r=>r.compareRequest).rel,1015);
assert.equal(frames.rows[149].request,false);
assert.equal(frames.rows[149].reason,"lock");
assert.equal(frames.rows[151].request,true);
assert.equal(frames.rows.at(-1).mode,5);
assert.throws(()=>w.analyze(fixture(),1,weights));
assert.throws(()=>w.analyze(fixture(),0,weights+1));
assert.throws(()=>w.analyze({...fixture(),bench_stats:Buffer.alloc(44)},0,weights));
let rejects=3;
for(const k of Object.keys(example.files)){
 const missing=fixture();delete missing[k];assert.throws(()=>w.analyze(missing,0,weights));rejects++;
 for(const i of k==="shadow_report"?[0,4,8,12,16,32,36,52,64,72,76,80,80+32,80+34,80+52*41+32]:
              k==="shadow_watch"?[0,4,8,12,16,20,24,28,32,36,40,44,48,52,56,60,64,100,2057,5183]:
              k==="shadow_frames"?[0,4,8,12,16,44,45,108,4015]:[0,6,12,35,49,56]){
  const raw=fixture();
  raw[k][i]^=k==="shadow_report"&&i===32?64:1;
  assert.throws(()=>w.analyze(raw,0,weights),k+" "+i);rejects++;
 }
}
for(const k of [0,4,8,12,14,16,17,18,19]){
 const raw=fixture(),b=raw.shadow_watch,at=64+20*148+k;
 if(k===4||k===8)b.writeFloatLE(1.3,at);else b[at]^=1;
 b.writeUInt32LE(w.fold(2166136261,b.subarray(64,64+20*223)),52);
 assert.throws(()=>w.analyze(raw,0,weights),/全程第 149 拍/);rejects++;
}
console.log("BFO1 offline, 250 paired frames, 223 task ticks, 5 recoveries,",rejects,"rejections");
