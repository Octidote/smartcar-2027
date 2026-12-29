/* Radial upper envelope for a finite lamp under an opaque sphere. Units mm.
 * At any height y between lens and equator, no actual ray can extend farther
 * radially than the ray to the outermost, highest and azimuth-aligned point.
 * This is a necessary condition only. It does not place emitters on a cover. */
const LampFace=(()=>{
  'use strict';
  const rad=Math.PI/180,eps=1e-8;
  const limits={diameter:[180,290],lift:[0,60],above:[5,110],cover:[10,500],top:[0,75],
    pitch:[-15,15],trim:[-6,6],offset:[-60,60],distance:[0,2000],azimuth:[-180,180],margin:[0,20]};
  const labels={diameter:'球外径',lift:'球底离地',above:'窗心高出球顶',cover:'灯罩直径',top:'最高出光高度',
      pitch:'整头前倾',trim:'板相对头前倾',offset:'板向 D1 平移',distance:'水平灯心距',azimuth:'灯方位',margin:'球面余量'};
  const preset=(model,d=240)=>({diameter:d,lift:0,above:Number((model.presets[d]-d).toFixed(5)),
        cover:260,top:15,pitch:0,trim:0,offset:0,distance:200,azimuth:0,margin:5});
  function validate(a) {
    for(const [k,[min,max]] of Object.entries(limits)){
      if(!Number.isFinite(a[k])||a[k]<min||a[k]>max)throw Error(labels[k]+'应在 '+min+' 到 '+max+' 之间。');
    }
  }
  function points(text,a) {
    if(typeof text!=='string'||text.length>8192)throw Error('请录入不多于 64 个点。');
    if(!text.trim())return [];
    const lines=text.trim().split(/\r?\n/);
    if(lines.length>64)throw Error('最多录入 64 个点。');
    return lines.map((line,i)=>{
      const words=line.trim().split(/[,，\s]+/u);
      const reject=why=>{throw Error('出光点第 '+(i+1)+' 行'+why+'。');};
      if(words.length!==3||words.some(w=>!/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$/.test(w)))reject('请填三个数字');
      const [x,y,h]=words.map(Number);
      if(Math.hypot(x,y)>a.cover/2+eps||h<0||h>a.top)reject('超出设定灯面或高度');
      return {x,y,h};
    });
  }
  // For local radius u<R and p.z>0, solve u+k*p.z=R*sqrt(1+k^2)
  // for the nonnegative tangent slope. The rationalized form also works
  // at p.z==R. A point inside an expanded sphere cannot meet that margin.
  function limit(p,R,qz){
    const u=Math.hypot(p[0],p[1]),z=p[2],r=Math.hypot(u,z);
    if(![u,z,R,qz].every(Number.isFinite)||z<=0||qz>=0||R<=0)throw Error('仅支持上半球光窗及低于球心的灯面。');
    if(r<=R+eps)return Infinity;
    if(u>=R)return 0; // Omit this bound rather than rule out a side-facing window.
    const k=(R*R-u*u)/(u*z+R*Math.sqrt(r*r-R*R));
    return u+k*(z-qz);
  }
  function envelope(rows,R,radius,qz){
    const values=rows.map(({id,p})=>({id,p,reach:limit(p,R,qz)})).sort((a,b)=>a.reach-b.reach);
    const best=values[0];
    return {...best,radius,cut:Math.max(0,best.reach-radius),values};
  }
  function grid(a){
    const result=[{x:0,y:0,h:a.top}];
    for(let ring=1;ring<=5;ring++){
      for(let i=0;i<48;i++){
        const r=a.cover*ring/10;
        result.push({x:r*Math.cos(i*7.5*rad),y:r*Math.sin(i*7.5*rad),h:a.top});
      }
    }
    return result;
  }
  function make(model,sight){
    const engine=sight.make(model);
    return function run(a,text=''){
      validate(a);
      const R=a.diameter/2,center=R+a.lift,height=center+R+a.above;
      const params={...a,center,height,light:a.top,shift:a.offset};
      const prepared=new Map();
      const rays=h=>{
        if(!prepared.has(h))prepared.set(h,engine.prepare({...params,light:h}));
        return prepared.get(h);
      };
      const windows=rays(a.top)().rows;
      const plain=envelope(windows,R,a.cover/2,a.top-center);
      const safe=envelope(windows,R+a.margin,a.cover/2,a.top-center);
      const probe=({x,y,h},d=a.distance)=>{
        const delta=Math.atan2(y,d+x)/rad;
        const range=Math.hypot(d+x,y);
        const result=rays(h)(range,a.azimuth+delta);
        const code=result.sourceGap<=eps?'overlap':result.mask?'clear':result.possible?'marginal':'blocked';
        return {x,y,h,range,azimuth:a.azimuth+delta,mask:result.mask,possible:result.possible,code};
      };
      const sample=rows=>rows.map(p=>probe(p));
      const disk=sample(grid(a)),given=sample(points(text,a));
      const centerRay=disk[0],far=probe({x:a.cover/2,y:0,h:a.top});
      const status=a.distance+a.cover/2<=plain.reach?'blocked':
          a.distance+a.cover/2<=safe.reach?'margin':'possible';
      return {plain,safe,status,centerRay,far,disk,given,center,height,probe};
    };
  }
  return {make,limit,preset,grid,validate,points,limits,labels};
})();
if(typeof module==='object'&&module.exports)module.exports=LampFace;
