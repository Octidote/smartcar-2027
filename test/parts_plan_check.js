'use strict';
const {test}=require('node:test');
const fs=require('node:fs'), assert=require('node:assert/strict'),path=require('node:path');
const M=require('../tools/parts_plan.js');
const content=fs.readFileSync(path.resolve(__dirname,'../hardware/BOM/四板分步缺料.html'),'utf8');
const catalog=JSON.parse(content.match(/<script type="application\/json" id="catalog">(.+)<\/script>/)[1]);
const count=o=>M.calculate(catalog,{...M.defaults(),...o});
const v=(have,pack='',price='')=>({have,pack,price});

test('one board, first four packs, partial stock and unknown prices',()=>{
    const start=count({});
    assert.equal(start.n,4);
    assert.equal(start.missing,4);
    assert.equal(start.total,null);
    assert.equal(M.yuan(start.known),'6.80');
    const stock={C14663:v('1'),C98220:v('1'),C21189:v('5')};
    const r=count({stock,extra:'2.50'});
    assert.equal(r.known,24000);assert.equal(r.total,49000);
    assert.equal(r.missing,1);assert.equal(r.enough,3);
    assert.equal(count({stock,history:false}).pending,1);
    assert.equal(count({head:3}).n,21);
    assert.equal(count({head:3,review:true,socket:true}).n,22);
    assert.equal(count({head:3,fitted:['a']}).n,17);
    assert.equal(count({head:4,review:true,socket:true}).n,36);
    assert.equal(count({head:5,fitted:['b','c','a','mcu']}).n,77);
    assert.equal(count({head:0,body:1}).n,51);
    assert.equal(count({head:0,body:2,fitted:['safety']}).n,6);
    assert.equal(count({head:0,body:2}).rows.length,31);
    assert.equal(count({head:0,power:true}).rows.length,19);
    assert.equal(count({head:0,encoder:true}).rows.length,9);
    assert.equal(count({head:0}).total,null);
});

test('ordered head omits all housings and the cell branch including on old plan import',()=>{
    for(const [h,n] of [0,4,13,21,34,111,113].entries()){
        const plan=count({head:h});
        assert.equal(plan.planned,n);
        assert(!plan.rows.some(x=>x.all.some(p=>p[2].startsWith('J')||p[0]==='battery')));
    }
    const s={...M.defaults(),head:6,body:2,battery:true,review:true,power:true,encoder:true,
        socket:true,stock:{C14663:v('2')}};
    const old=JSON.parse(M.exportPlan(catalog,s));
    delete old.plan.review;
    const q=M.loadPlan(catalog,JSON.stringify(old));
    assert.deepEqual(q,{...s,review:false,battery:false,socket:false});
    assert.equal(count(q).planned,236);
    assert(!/PCB2 J/.test(M.csv(catalog,q)));
    assert(M.csv(catalog,s).includes('审查版估算'));
    assert.throws(()=>M.exportPlan(catalog,{...s,review:false}));
});
test('65 fitted SKUs share stock across 251 active positions after excluding optional pads',()=>{
    const setting={head:6,body:2,review:true,socket:true,power:true,battery:true,encoder:true};
    const plan=count(setting);
    assert.equal(plan.planned,251);assert.equal(catalog.parts.length,66);assert.equal(plan.rows.length,65);
    assert(!plan.rows.some(r=>r.code==='C100042'));
    assert.equal(new Set(plan.rows.flatMap(p=>p.all.map(([,b,r])=>b+'/'+r))).size,251);
    const line=plan.rows.find(r=>r.code==='C14663');
    assert.equal(line.n,38);assert.equal(line.buy,100);
    const q=count({...setting,fitted:['a','b','imu'],stock:{C14663:v('14','10','0.20')}});
    const entry=q.rows.find(r=>r.code==='C14663');
    assert.equal(entry.n,32);assert.equal(entry.missing,18);assert.equal(entry.buy,20);
    assert.equal(entry.cost,40000);assert.equal(entry.surplus,2);
    assert.equal(q.rows.find(r=>r.code==='C16036').n,8);
    assert(!q.rows.find(r=>r.code==='C50131'));
    assert.equal(q.total,null);
    assert.equal(count({...setting,fitted:Object.keys(M.stages)}).n,0);
});

test('all stage combinations with fitted and shared inventory',()=>{
    let trials=0;
    const stages=[0,4,13,21,35,112,115];
    for(let head=0;head<=6;head++)for(let body=0;body<=2;body++)
        for(let toggles=0;toggles<16;toggles++)for(let j=0;j<8;j++){
            const [socket,battery,power,encoder]=[1,2,4,8].map(bit=>!!(toggles&bit));
            if((head<5&&battery)||(!head&&socket))continue;
            const fitted=Object.keys(M.stages).filter((k,i)=>j&(1<<(i%3)));
            const s={...M.defaults(),review:true,head,body,socket,battery,power,encoder,fitted,history:false};
            const parts={};
            for(const r of catalog.parts) {
                const n=Number(r.code.slice(1))%11;
                s.stock[r.code]=v(String(n),'7','0.0346');
                parts[r.code]=n;
            }
            const expected=stages[head]+(socket?1:0)+(battery?12:0)+[0,51,57][body]+(power?41:0)+(encoder?25:0);
            const q=count(s);
            assert.equal(q.planned,expected);
            assert.deepEqual(M.loadPlan(catalog,M.exportPlan(catalog,s)),s);
            let total=0,number=0;
            for(const p of q.rows) {
                const need=p.all.filter(x=>!fitted.includes(x[0])).length;
                let bought=0;
                while(bought+parts[p.code]<need)bought+=7;
                assert.equal(p.buy,bought);
                assert.equal(p.n,need);
                number+=need;total+=bought*346;
            }
            assert.equal(q.known,total);assert.equal(q.n,number);trials++;
        }
    console.log(trials,'plans');
});

test('CSV includes only missing, separates units and refuses invalid plans',()=>{
    const s={...M.defaults(),stock:{C21189:v('1'),C14663:v('0','10','0.0105')}};
    const body=M.csv(catalog,s);
    assert(!body.includes('C21189'));assert(body.includes('C14663'));
    assert(body.includes('"10","10","0.0105","0.11"'));
    assert.equal(body.trim().split('\r\n').length,4);
    const good=JSON.parse(M.exportPlan(catalog,s));
    for(const bad of [{...good,digest:'old'},{...good,format:7},null,{},s])
        assert.throws(()=>M.loadPlan(catalog,JSON.stringify(bad)));
    for(const bad of [{head:-1},{head:7},{body:3},{socket:1},{battery:true},{fitted:['a','a']},
        {fitted:['leave']},{stock:{C16036:v('1','1','1e2')}},{stock:{Z:v('1')}},
        {stock:{C21189:v('1','0')}},{stock:[]},{extra:'-1'}, {extra:'=1+4'}, {extra:0}])
        assert.throws(()=>M.loadPlan(catalog,JSON.stringify({...good,plan:{...s,...bad}})));
    for(const x of ['-1','40.00001','0x10','\'','1e3','NaN','Infinity','10000','=76','1.2,3'])
        assert.equal(M.price(x),null);
    for(const x of ['0','1.0',' ','-1','100000'])assert.equal(M.quantity(x,1),null);
    assert.equal(count({head:1,extra:'0',history:false,stock:{C14663:v('1'),C98220:v('1'),
        C21189:v('1'),C3211032:v('1')}}).total,0);
    assert.throws(()=>M.csv(catalog,{...M.defaults(),head:0}));
});

test('C keeps the D1 plan identical and distinguishes both halves of the interlock',()=>{
    const c=fs.readFileSync(path.resolve(__dirname,'../hardware/PCB/断线联锁修订/C版四板分步缺料.html'),'utf8');
    const data=JSON.parse(c.match(/<script type="application\/json" id="catalog">(.+)<\/script>/)[1]);
    assert.equal(data.revision,'C');
    assert.equal(data.parts.length,68);
    const calc=s=>M.calculate(data,{...M.defaults(),...s});
    assert.equal(M.yuan(calc({}).known),'6.80');
    assert.equal(calc({head:0,power:true}).n,51);
    assert.equal(calc({head:0,body:1}).n,59);
    const plan={...M.defaults(),head:6,body:2,review:true,battery:true,power:true,encoder:true,socket:true};
    const all=calc(plan);
    assert.equal(all.n,269);assert.equal(all.rows.length,67);
    for(const [sku,n] of [['C68245',3],['C7849',1]]){
        const row=all.rows.find(r=>r.code===sku);
        assert.equal(row.n,n);
        assert.equal(row.pending,true);
    }
    assert.equal(all.total,null);
    assert.equal(calc({...plan,review:false,battery:false,socket:false}).n,254);
    assert(M.csv(data,plan).includes('PCB1及PCB3按C版计'));
    assert.throws(()=>M.loadPlan(data,M.exportPlan(catalog,plan)));
    assert.throws(()=>M.loadPlan(catalog,M.exportPlan(data,plan)));
    let tried=0;
    for(let head=0;head<=6;head++)for(let body=0;body<=2;body++)for(let bits=0;bits<32;bits++){
        const [review,socket,battery,power,encoder]=[1,2,4,8,16].map(k=>!!(bits&k));
        if((!review&&(socket||battery))||(!head&&socket)||(head<5&&battery))continue;
        for(const fitted of [[],['safety'],['power'],['safety','power']]){
            const args={head,body,review,socket,battery,power,encoder,fitted};
            const delta=calc(args).n-count(args).n;
            assert.equal(delta,(body&&!fitted.includes('safety')?8:0)+(power&&!fitted.includes('power')?10:0));
            tried++;
        }
    }
    assert.equal(tried,1152);
});
