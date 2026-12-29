'use strict';
const path=require('node:path'),fs=require('node:fs'),assert=require('node:assert/strict'),vm=require('node:vm');
const text=fs.readFileSync(path.resolve(__dirname,'../hardware/BOM/PCB2单路与球壳透光核价.html'),'utf8');
const code=text.split('<script>')[1].split('</script>')[0];new vm.Script(code);
const context=vm.createContext({});
const {estimate,stock,readNumber}=vm.runInContext(code.split('function plan(')[0]+';({estimate,stock,readNumber})',context);
const opts={full:false,plug:false,op:'st',source:'borrow',lab:false,piece:false};
const check=variants=>estimate({...opts,...variants});
let o=check({});
assert.equal(o.rows.length,4);assert.equal(o.sum,68000);
assert.deepEqual([...o.rows].map(r=>r.place).sort(),['C5','D1','R1','R201']);
assert.equal(check({lab:true}).sum,24000);
assert.equal(check({piece:true}).sum,24440);
assert.equal(check({full:true}).positions,21);
assert.equal(check({full:true,plug:true}).positions,22);
assert.equal(check({full:true,op:'hg'}).sum,check({full:true}).sum-2*(68500-28400));
stock.set('C3211032',{n:'1',pack:'',price:''});
assert.equal(check({lab:true}).sum,0);
assert.equal(check({}).sum,44000);
stock.set('C14663',{n:'1',pack:'2',price:'0.10'});
assert.equal(check({}).sum,18400);
let c=check({full:true}).rows.find(r=>r.part==='C14663');
assert.equal(c.missing,3);assert.equal(c.count,4);assert.equal(c.cost,4000);
assert.equal(check({full:true,piece:true}).rows.find(r=>r.part==='C14663').cost,3000);
for(const [key,v] of [['n','-1'],['n','invalid'],['pack','0'],['price','1.23456'],['pack','1.1']]){
 stock.set('C14663',{n:'',pack:'',price:'',[key]:v});
 const r=check({}).rows.find(x=>x.part==='C14663');
 assert(r.invalid);assert.equal(r.count,null);assert.equal(r.cost,null);
 assert(!check({lab:true}).rows.some(x=>x.invalid));
}
assert.equal(readNumber('',25,0,40),25);assert.equal(readNumber('0.0111',0,0,99,10000),111);
let runs=0;
for(let pack=1;pack<=64;pack++)for(let n=0;n<8;n++)for(const full of [false,true]){
 stock.set('C14663',{n:String(n),pack:String(pack),price:'0.125'});
 const r=check({full}).rows.find(x=>x.part==='C14663');
 assert.equal(r.count%pack,0);assert(r.count+n>=(full?4:1));assert(!r.count||r.count-pack+n<(full?4:1));
 assert.equal(r.cost,r.count*1250);runs++;
}
console.log(runs,'partial stock + pack cases. Four-component baseline from 2026-12-26 verified.');
