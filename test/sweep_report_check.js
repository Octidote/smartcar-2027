// Execute the offline report against minimal DOM doubles. No downloads or browser required.
"use strict"
const fs = require("node:fs")
const vm = require("node:vm")
const assert = require("node:assert/strict")
const html = fs.readFileSync(process.argv[2],"utf8")
function element() {
  return {children:[],style:{},attributes:{},events:{},textContent:"",
          appendChild(child){this.children.push(child)},
          replaceChildren(){this.children=[]},
          setAttribute(key,value){this.attributes[key]=value},
          addEventListener(type,handler){this.events[type]=handler}}
}
const items = Object.create(null)
for(const m of html.matchAll(/<[^>]*\sid="([^"]+)"/g)){
  assert.ok(!items[m[1]],"duplicate ID "+m[1])
  items[m[1]]=element()
}
const document = {
  getElementById(id){assert.ok(items[id],"missing "+id);return items[id]},
  createElement:element
}
const scores=html.match(/<script id="scores" type="application\/json">([^<]+)<\/script>/)[1]
const data=JSON.parse(scores).scenarios
items.scores.textContent=scores
items.pairbar.children=[element(),element(),element()]
function pick(id,value){
  const item=items[id]
  item.value=value
  item.selectedOptions=item.options.filter(x=>x.value===value)
  assert.equal(item.selectedOptions.length,1,id+"="+value)
}
const controls=[]
for(const m of html.matchAll(/<select id="([^"]+)">([\s\S]*?)<\/select>/g)){
  controls.push(m[1])
  const list=Array.from(m[2].matchAll(/<option value="([^"]+)">([^<]+)<\/option>/g),
                        p=>({value:p[1],text:p[2]}))
  items[m[1]].options=list
  pick(m[1],list[0].value)
}
assert.equal(controls.length,7)
const script=html.match(/<script>([\s\S]*?)<\/script>/)[1]
vm.runInNewContext(script,{document},{timeout:3000})
assert.equal(items.metrics.children.length,3)
for(const id of controls)assert.equal(typeof items[id].events.change,"function")
assert.equal(Object.keys(data).length,34)
const num=x=>x.toLocaleString("zh-CN",{maximumFractionDigits:2})
for(const [key,d] of Object.entries(data)){
  const [mode,u,v,w]=key.split("/")
  pick("experiment",mode)
  const all=mode==="all", conf=mode==="confirm"
  if(all){
    pick("radius",u)
    pick("response",v)
  }else{
    pick("board",u)
    pick("tilt",v)
    pick(conf?"offset":"signal",w)
  }
  items[all?"response":conf?"offset":"signal"].events.change()
  const visible={board:!all,tilt:!all,radius:all,time:all,angle:conf,signal:mode==="bench"}
  for(const [id,on] of Object.entries(visible))assert.equal(items[id+"Label"].hidden,!on)
  assert.equal(items.source.href,"../test/sweep-level-"+(all?"all":conf?"confirm":"160")+".csv")
  const p=d.pairs
  assert.equal(items.examples.hidden,p.examples.length===0)
  assert.equal(items.cases.children.length,p.examples.length)
  assert.equal(items.metrics.children.length,3)
  assert.ok(!/undefined|NaN|Infinity/.test(items.both.textContent))
  assert.ok(items.both.textContent.includes(p.both?"共同完成 "+num(p.both):"没有共同完成"))
  const delta=d.active.completed-d.fixed.completed
  assert.ok(items.headline.textContent.includes(delta>0?"多完成 "+num(delta):delta<0?"少完成 "+num(-delta):"各完成 "+num(d.fixed.completed)))
  assert.deepEqual(["shorter","same","longer"].map(id=>items[id].textContent),
      ["缩短 "+num(p.shorter)+" 局","不变 "+num(p.same)+" 局","延长 "+num(p.longer)+" 局"])
  assert.ok(Math.abs(items.pairbar.children.reduce((s,e)=>s+parseFloat(e.style.width),0)-(p.both?100:0))<1e-7)
  for(const [i,stats] of [d.fixed,d.active].entries()){
    const expected=[num(stats.completed)+" 局",num(stats.lost_ms)+" ms",
      stats.driven?(100*stats.wrong/stats.driven).toFixed(3)+"%":"无驱动"]
    for(const [j,r] of items.metrics.children.entries()){
      const line=r.children[1].children[i]
      const width=parseFloat(line.children[0].children[0].style.width)
      assert.ok(width>=0 && width<100.00000001,key)
      assert.equal(line.children[1].textContent,expected[j],key)
    }
  }
}
console.log("34 settings and all seven controls verified")
