/* Exercise each exclusion and make sure adding material in a known ray fails. */
'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path');
const A=require('../tools/assembly_view.js');
const {geometry,proof,model,view,original,inBoard,audit}=require('../tools/check_head_shadow.js');
const file=path.resolve(__dirname,'../hardware/结构/固定头横梁试样/支架光路复核.json');
const report=JSON.parse(fs.readFileSync(file,'utf8'));
assert.deepEqual(audit(),report);
assert.equal(report.results.length,32);
assert.equal(report.results.filter(x=>x.seat==='small'&&x.objects===79).length,16);
assert.equal(report.results.filter(x=>x.seat==='long'&&x.objects===75).length,16);
assert(inBoard([[0,1],[0,0],[1,1]]));
assert(!inBoard([[0,0],[15,4],[41,2]]));
assert(!inBoard([[36.8,0],[36.8,.22],[36.85,.05]]));
for(const row of report.results){
  assert.equal(row.continuous.unresolved,0);
  assert.equal(row.lensPositions,27);
  if(['D2','D5','D8'].includes(row.detector))assert.equal(row.candidateTriangles,0);
  if(['D3','D4','D6','D7'].includes(row.detector))assert(row.continuous.board>0);
  if(['D1','D3','D4','D6','D7'].includes(row.detector))assert(row.continuous.sphere>0);
}
const g=geometry(model.windows[0],0,0,A.trial(original,view,'straight'));
const occluder=[[[49,-.05,135],[49.1,0,135],[49,.05,135.1]]];
for(const regions of [[],[[-.15,.15],[-.28,.28],[-.15,.15]]]){
  const unexpected=proof({...g,candidates:[[500,occluder]]},...regions);
  assert(unexpected.stats.unresolved>0);
  assert.equal(unexpected.first.id,500);
  const behind=occluder.map(face=>face.map(([x,y,z])=>[x-16,y,z]));
  assert.equal(proof({...g,candidates:[[501,behind]]},...regions).stats.back,1);
}
console.log('Occluder and ideal full tolerance boxes verified.');
