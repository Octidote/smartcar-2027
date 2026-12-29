import assert from 'node:assert/strict';
import A from './assembly_view.js';

export function triangles(solid){
  const m=solid.getMesh(),verts=new Map(),pos=[],indices=[];
  const merged=new Map(Array.from(m.mergeFromVert,(k,i)=>[k,m.mergeToVert[i]]));
  for(let k of m.triVerts){
    while(merged.has(k))k=merged.get(k);
    if(!verts.has(k)){
      verts.set(k,pos.length/3);
      pos.push(...m.vertProperties.slice(m.numProp*k,m.numProp*k+3));
    }
    indices.push(verts.get(k));
  }
  return {pos,indices};
}
export function stl(solid,name){
  const mesh=triangles(solid),count=mesh.indices.length/3;
  const data=Buffer.alloc(84+50*count);
  data.write('Smartcar 2027 | stationary fit check | units mm',0,'ascii');
  data.writeUInt32LE(count,80);
  const seen=new Set();
  let minArea=Infinity;
  for(let i=0;i<count;i++){
    const [a,b,c]=mesh.indices.slice(3*i,3*i+3).map(k=>A.vertex(mesh,k));
    const n=A.cross(A.minus(b,a),A.minus(c,a));
    minArea=Math.min(minArea,A.mag(n)/2);
    const points=[a,b,c].map(v=>v.join(','));
    for(let j=0;j<3;j++){
      const edge=points[j]+'|'+points[(j+1)%3];
      assert(!seen.has(edge),name+' duplicate edge '+edge);
      seen.add(edge);
    }
    [...A.norm(n),...a,...b,...c].forEach((x,j)=>data.writeFloatLE(x,84+50*i+4*j));
  }
  assert(minArea>1e-9,name+' small face '+minArea);
  for(const s of seen)assert(seen.has(s.split('|').reverse().join('|')),name+' open edge');
  return {data,count};
}
