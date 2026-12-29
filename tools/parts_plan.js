/* Prices are integer ten-thousandths of a yuan. The quantity is for one
   prototype per chosen board. Inventory is shared across all four boards. */
'use strict';
const PartsPlan = (() => {
    const stages = {
        a:'PCB2 · A 直射初筛', b:'PCB2 · B 参考源', c:'PCB2 · C 单路放大',
        socket:'PCB2 · J201 插座', mcu:'PCB2 · 主控与调试', eight:'PCB2 · 其余七路',
        radio:'PCB2 · 无线接口', battery:'PCB2 · 电池供电',
        safety:'PCB1 · 电源与联锁', imu:'PCB1 · 惯导补件',
        power:'PCB3 · 双路功率', encoder:'PCB4 · 编码器转接'
    };
    const steps=['a','b','c','mcu','eight','radio'];
    const warnings={
        C16036:'原设计料号待核。C50131 仅是旧报价候选，未自动替换。',
        C5268455:'TSV771ILT 需复查现货和型号。未自动选用替代料。',
        C5267406:'ST 样片实际拿到后才计入库存。'
    };
    const isObject=v=>!!v && Object.getPrototypeOf(v)===Object.prototype;
    const exact=(o,keys)=>isObject(o) && Object.keys(o).length===keys.length && keys.every(k=>Object.hasOwn(o,k));
    const ensure=(ok,why)=>{if(!ok) throw new Error(why)};
    const defaults=()=>({head:1,body:0,review:false,socket:false,battery:false,power:false,encoder:false,history:true,
        fitted:[],stock:{},extra:''});
    const blank=()=>({have:'',pack:'',price:''});
    const available=g=>Object.hasOwn(stages,g);
    function active(s) {
        const set = new Set(steps.slice(0,s.head));
        if(s.review && s.head && s.socket) set.add('socket');
        if(s.review && s.head>=5 && s.battery) set.add('battery');
        if(s.body>0) set.add('safety');
        if(s.body>1) set.add('imu');
        if(s.power) set.add('power');
        if(s.encoder) set.add('encoder');
        return set;
    }
    function quantity(text,atLeast) {
        if(typeof text!=='string'||! /^\d{1,6}$/.test(text)) return null;
        const n=Number(text);
        return n>=atLeast && n<=99999 ? n : null;
    }
    function price(text) {
        if(typeof text!=='string'||! /^\d{1,4}(?:\.\d{1,4})?$/.test(text)) return null;
        const [int,fraction='']=text.split('.');
        return Number(int)*10000+Number(fraction.padEnd(4,'0'));
    }
    function yuan(n) {
        ensure(Number.isSafeInteger(n)&&n>=0,'金额超出范围');
        return (Math.round(n/100)/100).toFixed(2);
    }
    function product(part,s,groups) {
        const all=part.places.filter(([key,board,ref])=>groups.has(key) &&
            (s.review || board!=='PCB2' || !ref.startsWith('J')));
        if(!all.length) return null;
        const work=all.filter(([key])=>!s.fitted.includes(key));
        const n=work.length;
        const raw=s.stock[part.code]||blank();
        const old=s.history && part.old;
        const have=raw.have===''?0:quantity(raw.have,0);
        const pack=raw.pack===''?(old?old[0]:null):quantity(raw.pack,1);
        const unit=raw.price===''?(old?old[1]:null):price(raw.price);
        const fault=[['库存',raw.have,have],['包装',raw.pack,pack],['单价',raw.price,unit]]
            .filter(([,raw,val])=>raw!=='' && val===null).map(x=>x[0]);
        const missing=have===null?null:Math.max(0,n-have);
        const buy=missing===0?0:missing===null||pack===null?null:Math.ceil(missing/pack)*pack;
        const cost=buy===0?0:buy===null||unit===null?null:buy*unit;
        const pending=fault.length || (missing!==0 && cost===null);
        const history=!!(old && missing && (raw.pack===''||raw.price===''));
        return {...part,all,work,n,have,pack,unit,missing,buy,cost,pending:!!pending,history,
            surplus:buy===null?null:have+buy-n,fault,warning:warnings[part.code]||''};
    }
    function calculate(data,s) {
        const groups=active(s);
        const rows=data.parts.map(p=>product(p,s,groups)).filter(Boolean);
        const sum=f=>rows.reduce((a,row)=>a+f(row),0);
        const qty=Object.fromEntries([...groups].map(k=>[k,0]));
        for(const r of rows) for(const [k] of r.all) qty[k]++;
        const extra=s.extra===''?null:price(s.extra);
        const wrong=rows.some(r=>r.fault.length) || (s.extra!=='' && extra===null);
        const n=sum(r=>r.n);
        const planned=sum(r=>r.all.length);
        const pending=rows.filter(r=>r.pending).length;
        const known=sum(r=>r.pending?0:r.cost);
        const enough=rows.filter(r=>r.n && r.missing===0).length;
        const history=rows.some(r=>r.history);
        const missing=rows.filter(r=>r.missing>0).length;
        ensure(Number.isSafeInteger(known),'合计金额超出范围');
        return {groups,qty,rows,n,planned,pending,known,history,wrong,enough,missing,extra,
            total:wrong||pending||extra===null||!n?null:known+extra};
    }
    function status(r) {
        if(r.fault.length) return '请检查'+r.fault.join('、');
        if(!r.n) return '已焊完';
        if(r.missing===0) return '库存够';
        if(r.pending) return [r.pack===null?'包装':'',r.unit===null?'单价':''].filter(Boolean).join('、')+'待填';
        return r.history?'含旧报价':'已填报价';
    }
    function validate(data,s) {
        ensure(exact(s,Object.keys(defaults())) && Number.isInteger(s.head) && s.head>=0 && s.head<=steps.length &&
            Number.isInteger(s.body) && s.body>=0 && s.body<=2 &&
            ['review','socket','battery','power','encoder','history'].every(k=>typeof s[k]==='boolean') &&
            (!s.socket||(s.review&&s.head>0)) && (!s.battery||(s.review&&s.head>=5)) &&
            Array.isArray(s.fitted) && s.fitted.every(available) && new Set(s.fitted).size===s.fitted.length &&
            isObject(s.stock) && (s.extra===''||price(s.extra)!==null),'计划格式或阶段有误');
        for(const [sku,raw] of Object.entries(s.stock)){
            ensure(data.parts.some(p=>p.code===sku) && exact(raw,['have','pack','price']) &&
                (raw.have===''||quantity(raw.have,0)!==null) &&
                (raw.pack===''||quantity(raw.pack,1)!==null) &&
                (raw.price===''||price(raw.price)!==null),'请核对库存、包装和单价');
        }
        return s;
    }
    function exportPlan(data,s) {
        return JSON.stringify({format:'parts-plan-v1',digest:data.digest,plan:validate(data,s)},null,2);
    }
    function loadPlan(data,text) {
        ensure(typeof text==='string' && text.length<=50000,'计划文件过大');
        const value=JSON.parse(text);
        ensure(exact(value,['format','digest','plan']) && value.format==='parts-plan-v1' &&
            value.digest===data.digest,'请选择同一版四板备料计划 JSON');
        const plan=value.plan;
        // Retain useful inventory from pre-clearance reports, never opt in by migration.
        if(isObject(plan) && !Object.hasOwn(plan,'review')){
            validate(data,{...plan,review:true});
            return validate(data,{...plan,review:false,battery:false,socket:false});
        }
        return validate(data,plan);
    }
    const labels=places=>places.map(([,board,ref,side])=>board+' '+ref+(side==='背面'?'(背)':'')).join('、');
    function csv(data,s) {
        validate(data,s);
        const plan=calculate(data,s);
        const list=plan.rows.filter(r=>r.missing>0);
        ensure(list.length,'当前没有要询价的料号');
        const out=[['立创料号','厂商型号','值','封装','待焊用量','已有散件','净缺件','包装倍数','按包装询价数量',
            '每颗元','本行估算元','价格依据','待焊位置（含库存覆盖）','复核提醒']];
        for(const r of list){
            out.push([r.code,r.model,r.value,r.package,r.n,r.have,r.missing,r.pack,r.buy,
                r.unit===null?null:(r.unit/10000).toFixed(4),r.cost===null?null:yuan(r.cost),status(r),
                labels(r.work),[data.revision==='C'?'PCB1及PCB3按C版计，候选用料':'',r.warning,s.review?'审查版估算，勿按此下单':r.work.some(x=>x[1]!=='PCB2'||!['a','b','c'].includes(x[0]))?'仅估算，首测先不买':'原板首件，不装座'].filter(Boolean).join(' ')]);
        }
        return '\ufeff'+out.map(row=>row.map(val=>'"'+String(val??'').replaceAll('"','""')+'"').join(',')).join('\r\n')+'\r\n';
    }
    return {stages,steps,defaults,blank,active,quantity,price,yuan,calculate,status,exportPlan,loadPlan,csv,labels};
})();
if(typeof module!=='undefined') module.exports=PartsPlan;
