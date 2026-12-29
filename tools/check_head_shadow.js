/* Independent geometric obstruction audit for a 240 mm sphere. Unit mm.
 * Classify WHOLE triangles of the trial head, including both poses and
 * all projectable edges. No angular sampling. No moving mechanism.
 * A ray is from a detector centre through an arbitrary foreground point
 * and onwards to an exterior source sufficiently low above the ground.
 */
'use strict';
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {createHash}=require('node:crypto'),A=require('./assembly_view.js');
const dir=path.resolve(__dirname,'../hardware'),folder=path.join(dir,'结构/固定头横梁试样');
const viewFile=fs.readFileSync(path.join(folder,'试装网格.json'));
const view=JSON.parse(viewFile);
const smallFile=fs.readFileSync(path.join(dir,'结构/小磁座试样/方片网格.json'));
const small=JSON.parse(smallFile);
const modelFile=fs.readFileSync(path.join(dir,'结构/四板扩边装配-240mm-2mm.glb'));
const drawing=fs.readFileSync(path.join(dir,'PCB/PCB2-单路透光打样/球外视野检查.html'),'utf8');
const model=JSON.parse(drawing.match(/const MODEL=(.+);<\/script>/)[1]);
const modelHash=x=>createHash('sha256').update(x).digest('hex');
assert.equal(model.ordered,'3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e');
assert.equal(modelHash(modelFile),view.baseSHA256);
assert.equal(modelHash(viewFile),small.reference);
assert.equal(model.thickness,1.6062);
const original=A.decode(modelFile.buffer.slice(modelFile.byteOffset,modelFile.byteOffset+modelFile.length));
const slopeTol=1e-5, maxHeight=150, maxTilt=15, radius=120, board=model.presets[240]-120-.5;
const maxDepth=13, angles=[0,-22.5],rad=Math.PI/180;
const sin=a=>Math.sin(a*rad),cos=a=>Math.cos(a*rad);
const from=(a,b,w=.5)=>a.map((v,i)=>v+(b[i]-v)*w);
const edges=model.outline.map(([x,y],i)=>[x,y,...model.outline[(i+1)%model.outline.length]]);
function inside(x,y){
  let flag=false;
  for(const [u,v,r,s] of edges)if((v>y)!==(s>y)&&x<u+(y-v)*(r-u)/(s-v))flag=!flag;
  return flag;
}
function inBoard(poly){
  // Cover the perspective projection with a rectangle. A separating
  // axis or a disjoint bounding box excludes each outline segment.
  const x=poly.map(p=>p[0]),y=poly.map(p=>p[1]);
  const l=Math.min(...x)-slopeTol,r=Math.max(...x)+slopeTol;
  const b=Math.min(...y)-slopeTol,t=Math.max(...y)+slopeTol;
  for(const [u,v,w,k] of edges){
    if(Math.max(u,w)<l||Math.min(u,w)>r||Math.min(v,k)>t||Math.max(v,k)<b)continue;
    const dot=(a,c)=>(a-u)*(k-v)-(c-v)*(w-u);
    const d=[dot(l,b),dot(l,t),dot(r,t),dot(r,b)];
    if(Math.min(...d)<=slopeTol&&Math.max(...d)>=-slopeTol)return false;
  }
  return inside(l,b);
}
function world(point,ang){
  const [x,y,z]=point;
  return [x*cos(ang)-y*sin(ang),x*sin(ang)+y*cos(ang),z];
}
function geometry(ref,i,mount,parts){
  const [id,x,y,angle]=ref,n=cos(angle),m=sin(angle);
  const anchor=parts[48+2*i].center;
  const local=p=>world(p,-mount);
  assert(A.mag(A.minus(local(anchor),[x,y,board+.5]))<2e-5,id);
  // Exclude the detector's own transparent nose and package. The board
  // itself is tested separately with its exact routed 512-edge polygon.
  const candidates=[];
  let count=0;
  for(const item of parts){
    if(item.g!==3||[43,47+i*2,48+i*2].includes(item.id))continue;
    count++;
    const pts=Array.from({length:item.pos.length/3},(_,j)=>local(A.vertex(item,j)));
    const proj=pts.map(q=>(q[0]-x)*n+(q[1]-y)*m);
    const max=Math.max(...proj);
    if(max<-.15-slopeTol)continue;
    const triangles=[];
    for(let j=0;j<item.indices.length;j+=3){
      const ix=Array.from(item.indices.slice(j,j+3));
      if(ix.every(k=>proj[k]<-.15-slopeTol))continue;
      const pts3=ix.map(k=>pts[k]);
      assert(pts3.every(q=>q[2]<board-model.thickness-1));
      triangles.push(pts3);
    }
    candidates.push([item.id,triangles]);
  }
  assert.equal(count,parts.length===233?75:79);
  return {id,x,y,n,m,candidates,count};
}

function corners(geo,dr,dt,dz){
  const {x,y,n,m}=geo,values=(z)=>Array.isArray(z)?z:[z],points=[];
  for(const r of values(dr))for(const t of values(dt))for(const h of values(dz)){
    const P=[x+n*r-m*t,y+m*r+n*t,board+.5+h];
    assert(!inside(...P),'Detector reference inside plate');
    points.push(P);
  }
  return points;
}
function proof(geo,dr=0,dt=0,dz=0){
  const {n,m,candidates}=geo;
  const points=corners(geo,dr,dt,dz);
  const T=Math.max(...points.map(P=>Math.sqrt(A.dot(P,P)-radius*radius)));
  // The closest possible source in the study is farther than the
  // distance to first contact of any ray intersecting the sphere.
  const minZ=Math.min(...points.map(P=>P[2]*cos(maxTilt)-Math.hypot(P[0],P[1])*sin(maxTilt)));
  assert(minZ+radius-maxHeight>T);
  const stats={back:0,sphere:0,board:0,unresolved:0,depth:0};
  let first=null;
  function examine(tri,depth,id){
    if(first)return;
    stats.depth=Math.max(stats.depth,depth);
    const rays=points.flatMap(p=>tri.map(q=>A.minus(q,p)));
    if(rays.every(v=>v[0]*n+v[1]*m < -slopeTol)){stats.back++;return}
    // P may move within a box and Q within the face. Relax P and V=Q-P as
    // independent bounds. The following is linear in P and convex in V.
    if(rays.every(v=>points.every(P=>A.dot(P,v)+T*A.mag(v)<-slopeTol))){stats.sphere++;return}
    for(const f of [.5,.75,.25,.98,.02]){
      const z=board-f*model.thickness;
      // For either endpoint fixed, projecting the other onto this plane
      // is a linear fractional map with denominator of fixed sign. The
      // entire projection is in the convex hull of the vertex pairs.
      if(inBoard(points.flatMap(P=>tri.map(q=>from(P,q,(P[2]-z)/(P[2]-q[2])))))){stats.board++;return}
    }
    if(depth>=maxDepth){
      stats.unresolved++;
      first??={id,tri};
      return;
    }
    const longest=tri.map((q,i)=>A.mag(A.minus(q,tri[(i+1)%3])));
    const j=longest.indexOf(Math.max(...longest)),a=tri[j],b=tri[(j+1)%3],c=tri[(j+2)%3];
    const mid=from(a,b);
    examine([a,mid,c],depth+1,id);examine([mid,b,c],depth+1,id);
  }
  for(const [id,triangles] of candidates)for(const face of triangles)examine(face,0,id);
  return {stats,first};
}
module.exports={geometry,proof,model,view,original,world,inside,inBoard};

function audit(){
  const rows=[];
  for(const seat of ['long','small'])for(const [index,key] of ['straight','half'].entries()){
    const parts=A.trial(original,view,key,null,'service',seat==='small'?small:null);
    assert.equal(angles[index],view[key].yaw);
    for(const [i,w] of model.windows.entries()){
      const geo=geometry(w,i,angles[index],parts);
      let calls=0,deepest=0,unresolved=0;
      const nominal=proof(geo).stats;
      const continuous=proof(geo,[-.15,.15],[-.28,.28],[-.15,.15]).stats;
      assert.equal(continuous.unresolved,0,'Unresolved region in '+key+' '+w[0]);
      for(const r of [0,-.15,.15])for(const t of [0,-.28,.28])for(const z of [0,-.15,.15]){
        const {stats}=proof(geo,r,t,z);
        deepest=Math.max(deepest,stats.depth);
        unresolved+=stats.unresolved;calls++;
      }
      rows.push({key,seat,detector:w[0],objects:geo.count,candidateIds:geo.candidates.map(q=>q[0]),
          candidateTriangles:geo.candidates.reduce((v,q)=>v+q[1].length,0),nominal,continuous,
          lensPositions:calls,deepest,unresolved});
      assert.equal(unresolved,0,key+' '+w[0]+': shadow not excluded');
    }
  }
  return {ordered:model.ordered,head:modelHash(viewFile),small:modelHash(smallFile),radius_mm:radius,sourceHeightMax_mm:maxHeight,
          headTiltMax_deg:maxTilt,offsetSamples_mm:{r:[0,-.15,.15],t:[0,-.28,.28],z:[0,-.15,.15]},
          results:rows};
}
module.exports.audit=audit;
if(require.main===module){
  const result=audit(),file=path.join(folder,'支架光路复核.json');
  const bytes=Buffer.from(JSON.stringify(result,null,2)+'\n','utf8');
  if(process.argv.includes('--write'))fs.writeFileSync(file,bytes);
  assert(bytes.equals(fs.readFileSync(file)),'Regenerate support report');
  console.log('Verified both mounts, 8×27 window points per mount, '+result.results.length+
      ' groups plus full offset boxes. No unexplained foreground face in this ideal model.');
}
