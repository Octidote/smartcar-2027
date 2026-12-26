// Exercise the pure geometry and both CSV outputs in the offline measurement page.
"use strict"
const fs=require("node:fs")
const assert=require("node:assert/strict")
const vm=require("node:vm")
const html=fs.readFileSync(process.argv[2],"utf8")
const script=id=>html.match(new RegExp('<script id="'+id+'">([\\s\\S]*?)</script>'))[1]
const g=vm.runInNewContext(script("geometry")+"\ngeom",{}, {timeout:2500})
new vm.Script(script("ui"))
const close=(v,u,t=1e-8)=>assert.ok(Math.abs(v-u)<t,v+" instead of "+u)
const cfg={spacing:44,spanErr:.2,pixel:1,plane:.3,mount:0,mountErr:.3}
const dims=g.rectangle(160,100,40,30,120,70)
const fit=g.fit(g.demoRef,dims,cfg.plane)
const rows=g.angles.map((angle,i)=>{
  const points=g.demo(i)
  const item=g.measure(fit,points,cfg)
  close(item.pcb_deg,angle)
  close(item.observed_span_mm,44)
  return {...item,points,video_ms:i*100+100,video_margin_ms:1}
})
const out=g.summary(rows)
close(out.median_base_deg,0)
assert.equal(out.resolved_down,1)
assert.equal(out.resolved_up,1)
assert.ok(out.median_range_deg[0]<0&&out.median_range_deg[1]>0)
const reverse=g.demoRef.slice().reverse()
assert.throws(()=>g.fit(reverse,dims,.3))
assert.throws(()=>g.fit([...g.demoRef.slice(0,5),[100,101]],dims,.3))
assert.throws(()=>g.fit([...g.demoRef.slice(0,5),g.demoRef[1]],dims,.3))
assert.throws(()=>g.measure(fit,g.demo(0).reverse(),cfg))
assert.throws(()=>g.measure(fit,[[100,550],[320,550]],cfg))
assert.throws(()=>g.measure(fit,[[200,450],[300,450]],cfg))
assert.throws(()=>g.measure(fit,[[200,450],[420,450]],{...cfg,plane:NaN}))
assert.throws(()=>g.summary(rows.slice(0,2)))
assert.throws(()=>g.rectangle(160,100,40,30,40,30))
assert.throws(()=>g.validateTime(105,4,rows[0]))
g.validateTime(106,4,rows[0])
const warp=([x,y])=>[(90+6*x+.2*y)/(1+.0007*x+.0002*y),
                       (790+.4*x-6.4*y)/(1+.0007*x+.0002*y)]
const refs=dims.map(warp)
const cal=g.fit(refs,dims,.3)
const s={...cfg,mount:-2,pixel:.6,plane:.2}
const frames=[]
for(let i=0;i<13;i++){
  const rad=(-11+i*1.5)*Math.PI/180
  const x=12+i*6,y=55-2*i
  const points=[[x,y],[x+44*Math.cos(rad),y+44*Math.sin(rad)]].map(warp)
  const r=g.measure(cal,points,s)
  close(r.base_deg,-9+i*1.5)
  close(r.observed_span_mm,44)
  frames.push({...r,points,video_ms:100+i*45,video_margin_ms:11})
}
console.log(JSON.stringify({demo:g.exportCSV(g.demoRef,dims,rows),warped:g.exportCSV(refs,dims,frames),
                            frames,summary:g.summary(frames),settings:s}))
