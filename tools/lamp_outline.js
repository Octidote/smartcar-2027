/* Suggest the apparent centre of a visible silhouette. Never commits a point.
 * Coordinates of image pixels are at half-integer centres. The ellipse-centre
 * to true projection bias must be measured separately, including the lens. */
const LampOutline=(()=>{
  'use strict';
  const check=(yes,msg)=>{if(!yes)throw Error(msg)};
  const tau=2*Math.PI, N=96, dirs=Array.from({length:N},(_,i)=>{
    const a=tau*(i+.5)/N;return [Math.cos(a),Math.sin(a)];
  });
  const med=xs=>xs.slice().sort((a,b)=>a-b)[Math.floor(xs.length/2)];
  function radius(cal,[u,v],diameter){
    check(Number.isFinite(diameter)&&diameter>=60&&diameter<=400,'先填实测外径，单位 mm');
    const [x1,z1]=cal.project(u-1,v),[x2,z2]=cal.project(u+1,v);
    const [x3,z3]=cal.project(u,v-1),[x4,z4]=cal.project(u,v+1);
    const a=(x2-x1)/2,b=(x4-x3)/2,c=(z2-z1)/2,d=(z4-z3)/2;
    const det=Math.abs(a*d-b*c),s=(a*a+b*b+c*c+d*d)/(2*det);
    check(Number.isFinite(s)&&det>0&&s<1.008,'拍摄倾斜过大，改成正侧拍或手动取点');
    return diameter/(2*Math.sqrt(det));
  }
  function sample({data,width:w,height:h}){
    check(data.length===w*h*4,'画面格式不符');
    const mono=i=>(data[i]*3+data[i+1]*6+data[i+2])*.1;
    return (x,y)=>{
      x-=.5;y-=.5;
      if(x<0||y<0||x>=w-1||y>=h-1)return NaN;
      const a=Math.floor(x),b=Math.floor(y);
      x-=a;y-=b;
      const i=(a+w*b)*4,j=i+4*w;
      return ((1-x)*mono(i)+x*mono(i+4))*(1-y)+((1-x)*mono(j)+x*mono(j+4))*y;
    };
  }
  function scan(gray,x,y,r,band){
    const half=Math.min(3,Math.max(.9,r*.009));
    const near=Math.max(6,r-band),far=r+band;
    return dirs.map(([u,v],i)=>{
      const at=t=>gray(x+u*t,y+v*t);
      const diff=t=>Math.abs(at(t+half)-at(t-half));
      // Rank local gradient maxima. A clipped high-contrast edge often has
      // several equally strong responses within one sampling interval.
      let peak=0,t=null,strength=0,left=diff(near-1),mid=diff(near);
      for(let k=near;k<=far;k++){
        const a=left,b=mid,c=diff(k+1);
        left=b;mid=c;
        if(!(b>=10&&b>=a&&b>=c))continue;
        const q=k+(2*b>a+c?(c-a)/(2*(2*b-a-c)):0);
        const score=b/(1+2*((q-r)/band)**2);
        if(score>peak){peak=score;t=q;strength=b}
      }
      if(t===null)return null;
      // Centre a broad plateau on the corresponding edge rather than on
      // whichever end of the plateau happens to be closer to the seed.
      let weight=0,moment=0;
      for(let step=-Math.ceil(half*2)-2;step<=Math.ceil(half*2)+2;step++){
        const offset=step*.5,at0=t+offset;
        const w=Math.abs(at(at0+.48)-at(at0-.48));
        if(w>strength*.08){weight+=w;moment+=offset*w}
      }
      if(weight>0)t+=moment/weight;
      return {x:x+t*u,y:y+t*v,i,g:strength};
    }).filter(Boolean);
  }
  function solve(a){
    // Solve the 3x3 normal equations with row pivoting.
    for(let k=0;k<3;k++){
      let p=k;
      for(let j=k+1;j<3;j++)if(Math.abs(a[j][k])>Math.abs(a[p][k]))p=j;
      check(Math.abs(a[p][k])>1e-6,'可见轮廓集中在一侧');
      [a[k],a[p]]=[a[p],a[k]];
      const d=a[k][k];a[k]=a[k].map(n=>n/d);
      for(let j=0;j<3;j++)if(k!==j){
        const f=a[j][k];a[j]=a[j].map((n,i)=>n-f*a[k][i]);
      }
    }
    return a.map(line=>line[3]);
  }
  function refine(arcs,x,y,r){
    check(arcs.length>=N*.52,'外缘不足一半，请靠近球心点一下或手动定位');
    for(let k=0;k<5;k++){
      const rows=arcs.map(p=>{
        const u=p.x-x,v=p.y-y,t=Math.hypot(u,v);
        check(t>1,'轮廓破碎');
        return {a:[u/t,v/t,1,t-r],strength:Math.min(1,p.g/36)};
      });
      const spread=Math.max(1,med(rows.map(p=>Math.abs(p.a[3])))*2.5);
      const M=Array.from({length:3},()=>Array(4).fill(0));
      for(const {a,strength} of rows){
        const w=strength/(1+(a[3]/spread)**2);
        for(let i=0;i<3;i++)for(let j=0;j<4;j++)M[i][j]+=a[i]*w*a[j];
      }
      const [dx,dy,dr]=solve(M);
      x+=dx;y+=dy;r+=dr;
      if(Math.abs(dx)+Math.abs(dy)+Math.abs(dr)<.03)break;
    }
    return {x,y,r};
  }

  function suggest(image,[u,v],r0){
    check(Number.isFinite(r0)&&r0>=22&&r0<=Math.min(2200,.57*image.height,.57*image.width),
      '拍到的球太小或边缘被裁，手动取点并复核外径');
    const gray=sample(image);
    let x=u,y=v,r=r0,arcs;
    for(const [f,min] of [[.26,8],[.093,5],[.043,4]]){
      arcs=scan(gray,x,y,r,Math.max(min,r*f));
      ({x,y,r}=refine(arcs,x,y,r));
      check(Math.hypot(x-u,y-v)<=r0*.25&&Math.abs(r-r0)<Math.max(3,r0*.075),
        '拟合轮廓与球径或起点不符，重新粗点或改为手动');
    }
    const tolerance=Math.max(1.85,r0*.018);
    const residual=p=>Math.abs(Math.hypot(p.x-x,p.y-y)-r);
    const inliers=arcs.filter(p=>residual(p)<=tolerance);
    const sectors=Array(4).fill(0);
    for(const p of inliers)sectors[Math.floor(p.i/(N/4))]++;
    check(inliers.length>=N*.66&&sectors.every(n=>n>=8),'轮廓不完整或反光太强，改用手动定位');
    ({x,y,r}=refine(inliers,x,y,r));
    const q=med(inliers.map(residual));
    check(q<=Math.max(.9,r*.009)&&Math.abs(r-r0)<Math.max(2,r0*.055)&&
      x>=0&&x<image.width&&y>=0&&y<image.height,'轮廓拟合偏差较大，改用手动定位');
    return {x,y,r,med:q,count:inliers.length,total:N,inliers};
  }
  return {suggest,radius};
})();
if(typeof module==='object')module.exports=LampOutline;
