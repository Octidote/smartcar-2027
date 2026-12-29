/* Coordinates in the inspector use the mechanical drawing's right-handed
 * frame in mm: X forward, Y left and Z up. No file or network access. */
const Assembly=(()=>{
  'use strict';
  const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const plus=(a,b)=>a.map((x,i)=>x+b[i]);
  const minus=(a,b)=>a.map((x,i)=>x-b[i]);
  const mul=(a,s)=>a.map(x=>x*s);
  const cross=([x,y,z],[u,v,w])=>[y*w-z*v,z*u-x*w,x*v-y*u];
  const mag=v=>Math.hypot(...v);
  const norm=v=>mul(v,1/(mag(v)||1));
  const axes=([x,y,z])=>[x*1000,-z*1000,y*1000];
  const between=(i,a,b)=>i>=a&&i<=b;
  const span=(a,b)=>Array.from({length:b-a+1},(_,i)=>i+a);
  const groupNames=['左传动','右传动','车架与主板','球外固定头','完整壳','剖开壳','后支撑',
    '功率板','电池分支','壳内线束与转接板','传动支架','转接板托架'];
  const names={0:'左驱动轮胎',1:'左轮毂',2:'右驱动轮胎',3:'右轮毂',4:'电池占位 · 3S 850 mAh',
    5:'电池绝缘衬垫',6:'主板托架',7:'PCB1 · 壳内主板',19:'RT1180 核心板占位',43:'PCB2 · 球外光电板',
    44:'头部电池占位',45:'头部 MCU 与无线模块占位',46:'相机预留体积',63:'上半球',64:'上半球剖视',
    65:'下半球',66:'下半球剖视',67:'头部底板',68:'壳内磁座横梁',69:'头部磁铁座',70:'头部磁铁 A',
    71:'头部磁铁 B',72:'壳内磁铁座',73:'壳内磁铁 A',74:'壳内磁铁 B',75:'内磁座调距板',76:'配重托架',
    77:'活动配重占位',80:'左减速电机占位',87:'右减速电机占位',94:'后滚珠支架',95:'后滚珠调节垫片',
    108:'后支撑滚珠',109:'后支撑法兰占位',110:'后滚珠座占位',126:'XT30 电池插接对',127:'电池分线点',
    128:'平衡插头停放位',129:'动力保险座',130:'逻辑保险座',131:'PCB4 · 编码器转接板',132:'PCB4 标识延伸区',
    160:'下层电池托架',161:'功率板托架',162:'PCB3 · 功率板',163:'转接板托架'};
  const roller=['滚珠','法兰占位','滚珠座占位','斜垫圈','螺母座'];
  for(let i=0;i<8;++i){
    names[47+2*i]='D'+(i+1)+' · 侧视光电管';
    names[48+2*i]='D'+(i+1)+' · 光窗占位';
  }
  for(let i=0;i<15;++i) names[24+i]='头部 '+(1+Math.floor(i/5))+' 号'+roller[i%5];
  const partsIn={
    p1:[6,...span(7,19)],p2:span(39,62),p3:[...span(119,125),161,162],p4:[...span(131,135),...span(163,179)],
    magnet:[21,23,67,...span(68,75),...span(24,38)],
    contact:[0,2,24,29,34,108],power:[4,5,7,126,127,128,129,130,...span(136,144),160,162],
    drive:[0,1,2,3,...span(80,118),...span(152,159)],boards:[7,43,131,132,162]};
  const presets={
    all:['整车剖视',0,-1.18,.21,[0,0,21],324,'cut','球在车轮与头部滚珠之间滚动。选中一个零件看它的位置。'],
    body:['壳内车',7,-1.17,.36,[0,0,-4],266,'none','内车靠轮胎驱动，未用跨壳电线或螺钉与球壳固定。'],
    head:['球外头部',43,-1.22,.28,[0,0,137],101,'none','三颗滚珠贴着球面。头部通过无线与车身通信。'],
    boards:['四板相对位置',43,-1.14,.19,[0,0,53],228,'none','各板保持装配位置。PCB4 的标识延伸区与板体同属一块板。'],
    p1:['PCB1 主板',7,-1.3,.7,[-14,0,-26],96,'none','壳内主板。核心板按暂定体积放置，上板前核对排针、接口和固定方式。'],
    p2:['PCB2 光电',43,-Math.PI/2,Math.PI/2,[0,0,146],104,'none','上视时 D1 向前、D2 偏左 45°。光窗位于板边，先测 D1。按住拖动查看侧面。'],
    p3:['PCB3 功率',162,-.48,.27,[28,2,-14],114,'none','功率板立装。接插件与线束都要留插拔空间，测试时与动力断开。'],
    p4:['PCB4 转接',131,-1.5,1,[-6,0,-2],74,'none','编码器转接板和延伸标识区。实物需核对固定柱、压条和走线。'],
    magnet:['磁座与滚珠',69,-1.34,.16,[0,0,115],110,'none','磁铁也会把内车向上拉。大磁铁可能使轮子卸载，先试假件。图中已隐藏球壳。'],
    contact:['六个接触件',108,-1.05,.17,[0,0,8],303,'clear','两只驱动轮、后滚珠和三颗头部滚珠都要正反过缝。'],
    drive:['轮组与传动',0,-1.03,.44,[12,0,-65],237,'none','电机和皮带是安装包络。需用实物确认轴径、顶丝、张紧和滚阻。'],
    power:['电池与线束',4,-1.12,.4,[-20,0,-31],200,'none','只看布置和插拔余量。接线要查原理图。电池和保险座暂按包络。']
  };
  function bounds(parts){
    const lo=[Infinity,Infinity,Infinity],hi=lo.map(()=>-Infinity);
    for(const p of parts)for(let k=0;k<3;++k){
      lo[k]=Math.min(lo[k],p.lo[k]);hi[k]=Math.max(hi[k],p.hi[k]);
    }
    return {lo,hi,dim:minus(hi,lo),center:mul(plus(hi,lo),.5)};
  }
  function decode(buffer){
    const n=new DataView(buffer).getUint32(12,true);
    const doc=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,20,n)));
    function read(i){
      const a=doc.accessors[i],v=doc.bufferViews[a.bufferView];
      const ArrayType=a.type==='VEC3'?Float32Array:Uint32Array;
      return new ArrayType(buffer,28+n+v.byteOffset,v.byteLength/4);
    }
    return doc.meshes.map((m,id)=>{
      const g=doc.nodes.slice(doc.meshes.length).findIndex(n=>n.children.includes(id));
      const prim=m.primitives[0],mat=doc.materials[prim.material];
      const indices=read(prim.indices),raw=read(prim.attributes.POSITION),pos=new Float32Array(raw.length);
      const origin=axes(doc.nodes[id].translation);
      const lo=[Infinity,Infinity,Infinity],hi=lo.map(()=>-Infinity);
      for(let k=0;k<pos.length;k+=3){
        const a=plus(origin,axes(raw.subarray(k,k+3)));
        for(let j=0;j<3;j++){
          pos[k+j]=a[j];lo[j]=Math.min(lo[j],a[j]);hi[j]=Math.max(hi[j],a[j]);
        }
      }
      const color=mat.pbrMetallicRoughness.baseColorFactor.slice(0,3);
      return {id,pos,indices,g,group:groupNames[g],label:names[id]||m.name,name:m.name,
              color,lo,hi,origin,shell:between(id,63,66),center:mul(plus(hi,lo),.5)};
    });
  }
  // Original mesh ids stay stable across trial options and disassembly steps.
  function projected(p,pos,origin){
    const lo=[Infinity,Infinity,Infinity],hi=lo.map(()=>-Infinity);
    for(let i=0;i<pos.length;i++){
      const j=i%3;
      lo[j]=Math.min(lo[j],pos[i]);hi[j]=Math.max(hi[j],pos[i]);
    }
    const center=mul(plus(hi,lo),.5);
    return {...p,pos,origin:origin||center,lo,hi,center};
  }
  function trial(source,data,key,step=null,operation='service',flat=null,drive=null,station='rear',rev=null){
    if(rev&&(key!=='straight'||!flat||!drive||station!=='rear'))throw Error('装配 B 只支持直装、方片与后移后档');
    if(key==='original')return source;
    const {objects,yaw}=data[key],a=yaw*Math.PI/180,c=Math.cos(a),s=Math.sin(a);
    const turn=([x,y,z])=>[x*c-y*s,x*s+y*c,z];
    const parts=source.map(p=>{
      if(!yaw||!(between(p.id,24,62)||p.id===67||between(p.id,69,75)))return p;
      const pos=new Float32Array(p.pos.length);
      for(let i=0;i<pos.length;i+=3)pos.set(turn(vertex(p,i/3)),i);
      return projected(p,pos,turn(p.origin));
    });
    for(const q of flat?[...objects,...flat[key]]:objects){
      const p={...q,indices:new Uint32Array(q.indices),shell:false,group:groupNames[q.g]};
      parts[p.id]=projected(p,new Float32Array(q.pos));
    }
    if(flat&&drive){
      for(const q of drive.objects){
        const {pos,indices,...extra}=q;
        const part={...parts[q.id],...extra,indices:new Uint32Array(indices),shell:false};
        part.group=groupNames[part.g];
        parts[q.id]=projected(part,new Float32Array(pos),q.origin);
      }
      const {shift,moves,allowFull}=drive.variants[station];
      if(!allowFull)throw Error('满高配重不能使用前档');
      [shift,...moves].forEach((dx,k)=>{
        const p=parts[77+k];
        parts[p.id]=projected(p,p.pos.map((v,i)=>i%3?v:v+dx),plus(p.origin,[dx,0,0]));
      });
    }
    if(operation==='small'&&flat){
      for(const [id,dz] of [[70,13],[71,13],[233,16],[235,16],[234,20],[236,20],
          [73,-11],[74,-11],[237,-14],[239,-14],[238,-18],[240,-18]]){
        const p=parts[id];
        parts[id]=projected(p,p.pos.map((x,i)=>i%3===2?x+dz:x),plus(p.origin,[0,0,dz]));
      }
    }
    if(rev)for(const q of rev.objects){
      const p={...q,indices:new Uint32Array(q.indices),shell:false,group:groupNames[q.g]};
      parts[p.id]=projected(p,new Float32Array(q.pos));
    }
    if(step!==null){
      const core=operation==='core',delta=(core?data.core:data.path)[step];
      const moving=rev?parts.filter(p=>p.n===4&&p.kind!=='plug'&&p.id>135).map(p=>p.id):[];
      for(const id of core?[19]:[...span(131,135),...moving]){
        const p=parts[id];
        const pos=p.pos.map((x,i)=>x+delta[i%3]);
        parts[id]=projected(p,pos,plus(p.origin,delta));
      }
    }
    return parts;
  }
  const parked=[148,149,150,151,164,165,169,171,176,178];
  function active(p,key,shell,reserve=true){
    if(key==='rearCaster')return between(p.id,94,110)||between(p.id,273,274);
    if(key==='axle')return between(p.id,275,277)||between(p.id,111,114)||[1,84].includes(p.id);
    if(key==='balance')return between(p.id,273,274)||between(p.id,76,79)||between(p.id,94,110)||[155,159].includes(p.id)||between(p.id,267,272)||[249,250,253,254,263,264].includes(p.id);
    if(key==='fitdrive')return [82,111,152,155].includes(p.id)||between(p.id,241,254);
    if(key==='drive'&&p.id>=241)return p.id<269||between(p.id,273,280);
    if(key==='small')return between(p.id,69,74)||between(p.id,233,240);
    if(key==='underside')return p.id===43||between(p.id,225,228)||p.id===44||p.id===198||p.id===199||between(p.id,39,42)||between(p.id,205,206);
    if(key==='caster')return between(p.id,24,28)||between(p.id,207,212)||p.id===67||p.id===69||p.id===200||p.id===202;
    if(key==='tape')return p.id===44||p.id===67||p.id===69||between(p.id,198,224)||
      between(p.id,39,42)||between(p.id,24,38)||[187,188,196,197].includes(p.id);
    if(key==='echo')return p.kind==='control'||[13,18,19,121,163].includes(p.id)||
      (p.kind==='plug'&&['J402','J101','J106'].includes(p.ref));
    if(key==='p1'&&(between(p.id,229,232)||p.kind==='control'&&p.id===150))return true;
    if(key==='service'||key==='core')return !p.shell&&p.g!==3&&!parked.includes(p.id)&&
      p.kind!=='control'&&!(p.kind==='plug'&&(p.n===4||['J402','J101','J106'].includes(p.ref)))&&
      !(key==='core'&&(between(p.id,131,135)||p.n===4));
    if(key==='mast')return between(p.id,233,240)||between(p.id,20,23)||between(p.id,67,75)||between(p.id,180,197)||p.id===6||p.id===160;
    if(key==='magnet'&&(between(p.id,180,197)||between(p.id,207,224)||between(p.id,233,240)))return true;
    if(p.shell)return shell==='cut'?p.g===5:shell==='clear'?p.g===4:false;
    if(p.id===46&&!p.n&&!reserve)return false;
    if(p.n&&key==='p'+p.n)return true;
    if(key==='all')return true;
    if(key==='head')return p.g===3;
    if(key==='body')return p.g!==3;
    return partsIn[key].includes(p.id);
  }
  function frame(yaw,pitch,center,scale){
    const out=[Math.cos(yaw)*Math.cos(pitch),Math.sin(yaw)*Math.cos(pitch),Math.sin(pitch)];
    const right=[-Math.sin(yaw),Math.cos(yaw),0],up=cross(out,right);
    const project=p=>{const v=minus(p,center);return [dot(v,right)*scale,-dot(v,up)*scale,dot(v,out)]};
    const point=(x,y,z)=>plus(center,plus(plus(mul(right,x/scale),mul(up,-y/scale)),mul(out,z)));
    return {out,right,up,center,scale,project,point};
  }
  const vertex=(p,i)=>[p.pos[3*i],p.pos[3*i+1],p.pos[3*i+2]];
  function hit(parts,cam,x,y,includeShell=false){
    const ref=cam.point(x,y,0);
    let best=null;
    for(const p of parts){
      if(p.shell&&!includeShell)continue;
      const [cx,cy]=cam.project(p.center);
      if(Math.hypot(x-cx,y-cy)>mag(minus(p.hi,p.lo))*.5*cam.scale+.002)continue;
      for(let k=0;k<p.indices.length;k+=3){
        const a=vertex(p,p.indices[k]),ab=minus(vertex(p,p.indices[k+1]),a),ac=minus(vertex(p,p.indices[k+2]),a);
        const h=cross(cam.out,ac),det=dot(ab,h);
        if(Math.abs(det)<1e-10)continue;
        const s=minus(ref,a),u=dot(s,h)/det;
        if(u< -1e-7||u>1.0000001)continue;
        const q=cross(s,ab),v=dot(cam.out,q)/det;
        if(v< -1e-7||u+v>1.0000001)continue;
        const z=dot(ac,q)/det;
        if(!best||z>best.z)best={part:p,point:cam.point(x,y,z),z};
      }
    }
    return best;
  }
  return {frame,decode,trial,hit,active,presets,bounds,minus,plus,mul,dot,cross,norm,mag,vertex,span};
})();
if(typeof module==='object'&&module.exports)module.exports=Assembly;
