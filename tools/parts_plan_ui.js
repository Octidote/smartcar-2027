(() => {
    const M=PartsPlan, get=id=>document.getElementById(id);
    const catalog=JSON.parse(get('catalog').textContent);
    let plan=M.defaults(),shown=new Map();
    function text(id,value){get(id).textContent=value}
    function make(tag,cls,value){
        const el=document.createElement(tag);
        if(cls) el.className=cls;
        if(value!==undefined) el.textContent=value;
        return el;
    }
    function message(value,warning=false){
        text('message',value);
        get('message').classList.toggle('warn',warning);
    }
    function inform(value,warning){
        text('advice',value);
        get('advice').classList.toggle('warn',warning);
    }
    function form(){
        for(const id of ['head','body','extra']) get(id).value=plan[id];
        for(const id of ['power','encoder','history','battery','socket','review']) get(id).checked=plan[id];
        get('socket').disabled=!plan.review||!plan.head;
        get('battery').disabled=!plan.review||plan.head<5;
        const labels=plan.review?['35','112','115']:['34','111','113'];
        ['单路与主控','完整八路与主控',plan.review?'加无线接口':'加无线无源件'].forEach((name,i)=>{
            get('head').options[i+4].textContent=name+' · 累计 '+labels[i]+' 件';
        });
    }
    function card(row){
        const item=make('article','part'),name=make('div','chip'),title=make('h3');
        item.id='row-'+row.code;
        const state=make('span','tag');
        title.append(make('span',null,row.code),state);
        name.append(title,make('p',null,[row.value,row.model,row.package].filter(Boolean).join(' · ')));
        name.append(make('p','muted',row.work.length?'待焊　'+M.labels(row.work):'已焊　'+M.labels(row.all)));
        if(row.warning) name.append(make('p','hint warn',row.warning));
        const slots=make('div','slots'),calc=make('div','calc'),fields={};
        const previous=plan.stock[row.code]||M.blank();
        const ref=plan.history && row.old;
        const placeholders=['0',ref?String(ref[0]):'待核',ref?(ref[1]/10000).toFixed(4):'待询'];
        ['have','pack','price'].forEach((key,i)=>{
            const label=['散件数量','包装倍数','每颗元'][i],box=make('label',null,label);
            const input=make('input');
            input.inputMode=i===2?'decimal':'numeric';
            input.id=key+'-'+row.code;
            input.setAttribute('aria-label',row.code+' '+label);
            input.autocomplete='off';input.placeholder=placeholders[i];
            input.value=previous[key];
            input.addEventListener('input',()=>{
                const info=plan.stock[row.code]||M.blank();
                info[key]=input.value.trim();
                plan.stock[row.code]=info;
                recalc(false,true);
            });
            input.addEventListener('change',()=>recalc(false,false));
            box.append(input);slots.append(box);fields[key]=input;
        });
        const amount=make('div','amount'),cost=make('div','sub'),left=make('div','sub');
        calc.append(amount,cost,left);
        item.append(name,slots,calc);get('list').append(item);
        const query=[row.code,row.value,row.package,row.model,M.labels(row.all)].join(' ').toLowerCase();
        return {item,query,state,fields,amount,cost,left};
    }
    function groups(summary){
        const target=get('fitted');
        target.replaceChildren();
        for(const [key,label] of Object.entries(M.stages)){
            if(!summary.groups.has(key)) continue;
            const box=make('label','tick'),input=make('input');
            input.type='checkbox';input.checked=plan.fitted.includes(key);input.id='fit-'+key;
            input.addEventListener('change',()=>{
                if(input.checked) plan.fitted.push(key);
                else plan.fitted=plan.fitted.filter(x=>x!==key);
                recalc(true,false,false);
            });
            box.append(input,document.createTextNode(label+' × '+summary.qty[key]));target.append(box);
        }
        if(!summary.planned)target.append(make('p','muted','先选计划中的板子。'));
    }
    function recalc(rebuild=true,editing=false,replaceGroups=rebuild){
        message('');
        const q=M.calculate(catalog,plan);
        const warnings=plan.review?['完整设计对照。勿照此购买或装配原板。']:[];
        if(plan.battery) warnings.push('电池供电支路仅作估料。J201 外供与 R301 接通后的电池支路不得并接。');
        if(plan.head===6) warnings.push(plan.review?'无线只计接口 3 件。模块、线束和电池另计。':'原板无线只计 R205、R206。先检查 R206 与过孔。');
        if(catalog.revision==='C' && (plan.body || plan.power)) warnings.push('C 版计价预研。成套复查 PCB1 C、PCB3 C 和新线束。');
        if(plan.power) warnings.push('PCB3 不含电机，先查联锁和关断。');
        if(!plan.head && !plan.power && !plan.body && !plan.encoder) warnings.push('尚未选板。');
        if(plan.head&&plan.socket)warnings.push('原板 J201 压到 R201 焊盘，并与 J203 交叠。');
        else if(plan.head===1)warnings.push('先测 D1。J201 两孔用固定绝缘线或可靠夹具。');
        inform(warnings.join(' ')||'一块板的目标已包含前面的步骤。后面只勾整组已经焊完的部分。',!!(plan.review || plan.power || plan.head>3));
        if(replaceGroups) groups(q);
        text('count','计划 '+q.planned+' 个位置，已焊 '+(q.planned-q.n)+' 个，还需装 '+q.n+' 件。');
        const codes=q.rows.filter(r=>r.missing>0).map(r=>r.code);
        const note=q.wrong?'有无效输入，先核对标记的数字。':
            !q.n?'当前没有待焊位置。':!codes.length?'已有散件覆盖本次待焊量。':
            '还缺 '+codes.length+' 种料号'+(codes.length<=5?'　'+codes.join('、'):'')+'。'+
            (q.pending?'其中 '+q.pending+' 种包装或价格待填。':'');
        text('next',note);
        get('next').classList.toggle('warn',!!(q.wrong||q.pending));
        get('extra').setAttribute('aria-invalid',String(plan.extra!=='' && q.extra===null));
        text('summary','待装 '+q.n+' 件　·　库存够用 '+q.enough+' 种　·　'+(q.wrong?'需核对数字':'还缺 '+q.missing+' 种'));
        text('breakdown',q.wrong?'有无效数值，暂不合计。':
            !q.n?'暂不估价。':'已知元件 ¥'+M.yuan(q.known)+(q.pending?'，另有 '+q.pending+' 种待核价':'')+
            (q.extra===null?'，额外费用未填。':'，另计 ¥'+M.yuan(q.extra)+'。'));
        text('caption',q.total===null?'已知元件小计':'本次合计估算');
        text('sum',q.wrong||!q.n||q.pending===q.rows.filter(r=>r.missing>0).length && q.pending>0?'—':'¥'+M.yuan(q.total??q.known));
        text('totalNote',q.wrong?'先核对输入':q.history?'含 12 月 26 日参考价':q.n?'按所填库存和报价':'没有待焊项');
        if(rebuild){get('list').replaceChildren();shown=new Map(q.rows.map(r=>[r.code,card(r)]))}
        let visible=0;
        for(const r of q.rows){
            const c=shown.get(r.code);
            c.state.textContent=M.status(r);
            c.state.classList.toggle('warn',r.pending||r.history);
            c.amount.textContent='用 '+r.n+'　缺 '+(r.missing??'—');
            c.cost.textContent='按包询 '+(r.buy??'—')+' 件　'+(r.cost===null?'待核价':'¥'+M.yuan(r.cost));
            c.left.textContent=r.surplus===null?'余量待算':'装完余 '+r.surplus+' 件';
            for(const [i,field] of Object.values(c.fields).entries())
                field.setAttribute('aria-invalid',String(r.fault.includes(['库存','包装','单价'][i])));
            const cutoff=get('only').checked && !r.pending && r.missing===0;
            const filtered=!c.query.includes(get('find').value.trim().toLowerCase());
            if(!editing) c.item.hidden=filtered||cutoff;
            if(!c.item.hidden) visible++;
        }
        text('visible','显示 '+visible+' / '+q.rows.length+' 种');
        get('csv').disabled=!!q.wrong||!q.missing;
        get('save').disabled=!!q.wrong;
    }
    function download(name,body,type){
        const url=URL.createObjectURL(new Blob([body],{type})), link=make('a');
        link.href=url;link.download=name;document.body.append(link);link.click();link.remove();
        setTimeout(()=>URL.revokeObjectURL(url),15000);
    }
    for(const id of ['head','body','review','socket','battery','power','encoder','history']){
        get(id).addEventListener('change',()=>{
            plan[id]=['head','body'].includes(id)?Number(get(id).value):get(id).checked;
            if(!plan.review||!plan.head) plan.socket=false;
            if(!plan.review||plan.head<5) plan.battery=false;
            form();recalc();
        });
    }
    get('extra').addEventListener('input',()=>{plan.extra=get('extra').value.trim();recalc(false)});
    get('find').addEventListener('input',()=>recalc(false));
    get('only').addEventListener('change',()=>recalc(false));
    for(const id of ['save','csv']){
        get(id).addEventListener('click',()=>{
            try{
                if(id==='save')download(catalog.revision==='C'?'硅基彼岸-C版四板计划.json':'硅基彼岸-四板计划.json',M.exportPlan(catalog,plan),'application/json');
                else download(catalog.revision==='C'?'硅基彼岸-C版缺料询价.csv':'硅基彼岸-缺料询价.csv',M.csv(catalog,plan),'text/csv;charset=utf-8');
                message(id==='save'?'已请求下载计划，请确认文件已保存。':'已请求下载缺料询价单，请核对包装、单价和待核料号。');
            }catch(e){message('请检查所有阶段的输入。'+e.message,true)}
        });
    }
    get('load').addEventListener('click',()=>get('file').click());
    get('file').addEventListener('change',async()=>{
        const file=get('file').files[0];get('file').value='';
        if(!file)return;
        try{
            if(file.size>50000)throw new Error('文件过大');
            const next=M.loadPlan(catalog,await file.text());
            plan=next;get('find').value='';get('only').checked=false;
            form();recalc();message('已恢复计划、整组进度、库存和报价。旧版计划按原板免插座处理，请复核。');
        }catch{message('无法读取，原计划已保留。请选择同一版本保存的有效 JSON。',true)}
    });
    form();recalc();
})();
