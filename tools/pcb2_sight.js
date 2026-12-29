/* Finite rays to the eight lens centres. Millimetres, degrees, +X toward D1.
 * Positive head pitch rolls the whole head toward D1 about the sphere centre.
 * Positive shim angle lowers D1 about the PCB mid-plane centre. */
const Sight = (() => {
  'use strict';
  const rad = Math.PI / 180, eps = 1e-8;
  const axes = {diameter:[180,290],center:[90,400],height:[155,520],light:[0,160],
                pitch:[-15,15],trim:[-6,6],distance:[0,5000],azimuth:[-360,360],margin:[0,20],shift:[-80,80]};
  const types = {clear:'直达',edge:'板边遮挡',shell:'球壳遮挡',back:'背向',near:'余量不足',inside:'灯点在壳内'};
  function validate(a) {
    for (const [k,[lo,hi]] of Object.entries(axes)) {
      if (!Number.isFinite(a[k]) || a[k]<lo || a[k]>hi) throw Error(k+' 超出范围 '+lo+' – '+hi);
    }
    const radius=a.diameter/2;
    if (a.center<radius) throw Error('球心高度不能小于球半径。');
    if (a.height<=a.center+radius+2) throw Error('水平时的光窗需要位于球顶上方，请确认高度基准。');
    if (a.light>=a.height) throw Error('灯点应低于水平光窗。');
    return radius;
  }
  const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
  function rotate([x,y,z],angle){
    const c=Math.cos(angle*rad),s=Math.sin(angle*rad);
    return [x*c+z*s,y,z*c-x*s];
  }
  // Positive mounting yaw points D1 toward the vehicle's left. The entire
  // mount still pitches about vehicle Y. The shim stays in board coordinates.
  function yaw([x,y,z],angle){
    if(angle===0)return [x,y,z];
    const c=Math.cos(angle*rad),s=Math.sin(angle*rad);
    return [x*c-y*s,x*s+y*c,z];
  }
  function clearance(p,q,radius){
    const v=sub(q,p),len=dot(v,v);
    if (!(len>eps)) throw Error('光窗与灯点重合。');
    const t=Math.min(1,Math.max(0,-dot(p,v)/len));
    const near=p.map((value,i)=>value+t*v[i]);
    return {gap:Math.hypot(...near)-radius,near,t};
  }
  function intersect(x,y,dx,dy,[a,b,c,d]){
    const u=c-a,v=d-b,det=dx*v-dy*u;
    if(Math.abs(det)<eps){
      return Math.abs((a-x)*v-(b-y)*u)<eps &&
        Math.max(Math.min(a,c),Math.min(x,x+dx))<=Math.min(Math.max(a,c),Math.max(x,x+dx))+eps &&
        Math.max(Math.min(b,d),Math.min(y,y+dy))<=Math.min(Math.max(b,d),Math.max(y,y+dy))+eps;
    }
    const t=((a-x)*v-(b-y)*u)/det,s=((a-x)*dy-(b-y)*dx)/det;
    return t>=-eps && t<=1+eps && s>=-eps && s<=1+eps;
  }
  function blocked([x,y,z],[u,v,w],shape,local,thick){
    if (w>0) return false;
    const t0=z/(z-w),t1=Math.min(1,(z+thick)/(z-w));
    const X=x+t0*(u-x),Y=y+t0*(v-y),dx=(t1-t0)*(u-x),dy=(t1-t0)*(v-y);
    const edges=t1*Math.hypot(u-x,v-y)<4?local:shape;
    if(!edges.some(e=>intersect(x,y,(u-x)*t1,(v-y)*t1,e)))return false;
    let contains=false;
    for(const [a,b,c,d] of shape){
      if ((b>Y)!==(d>Y) && X<a+(Y-b)*(c-a)/(d-b)) contains=!contains;
    }
    return contains||edges.some(e=>intersect(X,Y,dx,dy,e));
  }
  function make(model) {
    const thick=model.thickness, half=thick/2;
    const shape=model.outline.map(([x,y],i)=>[x,y,...model.outline[(i+1)%model.outline.length]]);
    const channels=model.windows.map(([id,x,y,az,z])=>({
      id,x,y,z,nx:Math.cos(az*rad),ny:Math.sin(az*rad),
      local:shape.filter(([a,b,c,d])=>Math.min(a,c)<=x+4&&Math.max(a,c)>=x-4&&Math.min(b,d)<=y+4&&Math.max(b,d)>=y-4)
    }));
    function prepare(input,mount=0){
      if(!Number.isFinite(mount)||Math.abs(mount)>180)throw Error('安装偏角超出 ±180°');
      // Positive offset moves the whole PCB toward D1 in the head frame.
      const a={shift:0,...input};
      const R=validate(a),B=a.height-a.center-channels[0].z-half;
      const lens=channels.map(w=>{
        const p=rotate([w.x,w.y,w.z+half],a.trim);
        p[0]+=a.shift;
        p[2]+=B;
        const point=rotate(yaw(p,mount),a.pitch);
        if(Math.hypot(...point)<=R+eps)throw Error('光窗碰到球壳，请核对高度及倾角。');
        return point;
      });
      if(shape.some(([x,y])=>{
        const p=rotate([x,y,-half],a.trim);
        return Math.hypot(p[0]+a.shift,y,p[2]+B)<=R+eps;
      })) throw Error('板边碰到球壳，请复核安装。');
      return function evaluate(distance=a.distance,azimuth=a.azimuth) {
        if(!Number.isFinite(distance)||distance<0||distance>5000||!Number.isFinite(azimuth))throw Error('灯位无效。');
        const q=[distance*Math.cos(azimuth*rad),distance*Math.sin(azimuth*rad),a.light-a.center];
        const sourceGap=Math.hypot(...q)-R;
        const rel=yaw(rotate(q,-a.pitch),-mount);rel[0]-=a.shift;rel[2]-=B;
        const lamp=rotate(rel,-a.trim);lamp[2]-=half;
        let mask=0,possible=0;
        const rows=channels.map((w,j)=>{
          const p=lens[j],v=sub(lamp,[w.x,w.y,w.z]),normal=v[0]*w.nx+v[1]*w.ny;
          const {gap,t,near}=clearance(p,q,R);
          const front=normal>eps;
          const edge=front&&blocked([w.x,w.y,w.z],lamp,shape,w.local,thick);
          const code=sourceGap<=eps?'inside':!front?'back':edge?'edge':
                     gap<=-a.margin-eps?'shell':gap<=a.margin+eps?'near':'clear';
          if(code==='clear') mask|=1<<j;
          if(front&&!edge&&sourceGap>eps&&gap>eps)possible|=1<<j;
          const incidence=Math.acos(Math.min(1,Math.max(-1,normal/Math.hypot(...v))))/rad;
          return {id:w.id,code,gap,incidence,p,t,near,front,edge};
        });
        return {rows,mask,possible,q,R,sourceGap,pair:!!(mask&((mask<<1)|(mask>>7)))};
      };
    }
    return {prepare,run:a=>prepare(a)()};
  }
  function scan(evaluate,distance,step=1){
    if(!Number.isFinite(step)||step<0.25||step>45||!Number.isInteger(360/step))throw Error('无效角度步长');
    const rows=[];let seen=0,pairs=0,single=0,nominal=0;
    for(let i=0;i<360/step;i++){
      const a=i*step,r=evaluate(distance,a);
      if(r.sourceGap<=eps)throw Error('灯点位于球壳内部或表面，请增大距离或核对高度。');
      rows.push([a,r.mask,r.pair,r.possible]);
      seen+=Number(r.mask!==0);pairs+=Number(r.pair);single+=Number(r.mask!==0&&!(r.mask&(r.mask-1)));
      nominal+=Number(r.possible!==0);
    }
    return {rows,seen,pairs,single,nominal,total:rows.length};
  }
  function forward(engine,a){
    return [0,-22.5].map(mount=>{
      const evaluate=engine.prepare(a,mount);
      const rows=Array.from({length:41},(_,i)=>{
        const deg=i/2-10,r=evaluate(a.distance,deg);
        if(r.sourceGap<=eps)throw Error('灯点位于球壳内部或表面，请增大距离或核对高度。');
        return [deg,r.mask,r.pair,r.possible];
      });
      return {mount,rows,pairs:rows.filter(q=>q[2]).length,total:rows.length,
              center:rows[20][1],seen:rows.filter(q=>q[1]!==0).length};
    });
  }
  return {make,clearance,intersect,scan,forward,types,axes};
})();
if(typeof module==='object'&&module.exports) module.exports=Sight;
