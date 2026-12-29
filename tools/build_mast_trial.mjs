/* Rigid fit check for a paired 0 / -22.5 degree mast bridge on the 240 x 2
 * QR-tab assembly. Works on a separate model. No EDA or firmware writes.
 * Node 24, manifold-3d 3.5.5 (same dependency as build_drive_mount.py). */
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
import A from './assembly_view.js';
import {triangles,stl} from './mesh_export.mjs';
const base=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const structure=path.join(base,'hardware/结构');
const library=process.argv.find(v=>v.startsWith('--library='))?.slice(10)||
  path.join(base,'tmp/motor-cad/node_modules/manifold-3d');
const read=p=>fs.readFileSync(p);
const sha=data=>createHash('sha256').update(data).digest('hex');
const version=JSON.parse(read(path.join(library,'package.json'))).version;
assert.equal(version,'3.5.5');
const {default:load}=await import(pathToFileURL(path.join(library,'manifold.js')).href);
const cad=await load();cad.setup();
const {Manifold:M,Mesh}=cad;
const source=read(path.join(structure,'四板扩边装配-240mm-2mm.glb'));
assert.equal(sha(source),'aff3aac514d3ea709b26b969093b851581f1243cd94e6e803ecd03477cdfb11b');
const model=A.decode(source.buffer.slice(source.byteOffset,source.byteOffset+source.byteLength));
const ids=A.span,sides=[-1,1];
const original=model.map(p=>{
  const m=new M(new Mesh({numProp:3,vertProperties:p.pos,triVerts:p.indices}));
  assert(m.status()==='NoError'&&m.volume()>0,p.name);
  return m;
});
assert.equal(original.length,180);
const out=path.join(structure,'固定头横梁试样');
const digits=n=>+n.toFixed(5);
const innerAxis=Object.freeze({x:-34,y:20.3,base:-32.1,top:101});
const rect=(a,b,c,d,e,f)=>M.cube([b-a,d-c,f-e]).translate([a,c,e]);
const cyl=(x,y,lo,hi,r,n=64)=>M.cylinder(hi-lo,r,r,n).translate([x,y,lo]);
const box=(x,y,z,l,w,h)=>M.cube([l,w,h],true).translate([x,y,z]);
const cut=(body,...holes)=>M.difference([body,...holes]);
const union=(...pieces)=>M.union(pieces);
const rotate=(part,angle)=>part.rotate([0,0,angle]);
const spin=([x,y],angle)=>{
  const a=angle*Math.PI/180,c=Math.cos(a),s=Math.sin(a);
  return [x*c-y*s,x*s+y*c];
};
const flip=(part,k)=>k===1?part:part.mirror([0,1,0]);
const nut=(x,y,lo,f=5.5,h=2.4)=>cut(cyl(x,y,lo,lo+h,f/Math.sqrt(3),6),
  cyl(x,y,lo-1,lo+h+1,1.52));
const sleeve=(k)=>cut(cyl(innerAxis.x,k*innerAxis.y,innerAxis.base,innerAxis.top,2.5),cyl(-34,k*20.3,-33,102,2));
const shank=(k)=>cyl(-34,k*20.3,-42,108,1.5);
const lowerBolt=(k)=>union(cyl(-31,21*k,-70.95,-69.3,2.85),cyl(-31,21*k,-69.31,-55.3,1.5));
const flatNut=(x,y,z)=>nut(0,0,z).rotate([0,0,30]).translate([x,y,0]);
const topTrap=(k)=>flatNut(-34,20.3*k,-40.4);
const baseTrap=(k)=>flatNut(-31,21*k,-58.2);
const clipNut=(k)=>nut(-34,20.3*k,105);


// Two independent captive nuts. Slots pass fully through the side so the
// frame and battery tray can be bolted from opposite ends without glue.
function foot(k){
  const base=rect(-35.8,-27.0,19.25,25.6,-65.3,-59.7);
  const low=rect(-35.8,-27.0,16.95,25.6,-59.95,-53.8);
  const high=rect(-38,-29.95,16.65,25.6,-44.2,-34.5);
  const web=M.hull([rect(-35.8,-27.0,16.95,25.6,-54.5,-53.8),
                    rect(-38,-29.95,16.65,25.6,-44.2,-43.7)]);
  const cutout=cut(union(base,low,web,high),
    cyl(-31,21,-66,-52.7,1.72),rect(-32.72,-29.28,18.9,21,-66,-59.95),rect(-33.95,-28.05,16,26,-58.2,-55.5),
    cyl(-34,20.3,-44.25,-33,1.72),rect(-36.95,-31.05,16,26,-40.7,-38));
  return flip(cutout,k);
}

// The beam's two original mast anchors at the PCB1 notches are unchanged
// at the frame. Above, a flat bridge closes the pockets of the inner holder.
// Both 10x20x6 holders and the complete exterior head turn together.
function bridge(angle){
  const main=rotate(rect(-19.35,19.35,-12.25,12.25,101,105),angle);
  const baseParts=[main],holes=[],stiffeners=[];
  for(const k of sides){
    const [a,b]=spin([-13.8,k*8.8],angle), [x,y]=spin([0,k*3.5],angle);
    const pad=cyl(-34,k*20.3,101,105,5.1);
    baseParts.push(M.hull([pad,cyl(a,b,101,105,5.1)]));
    holes.push(cyl(-34,k*20.3,96,106,1.72),cyl(x,y,96,106,1.72));
    const length=Math.hypot(a+34,b-k*20.3),t=5.25/length;
    const rib=cyl(-34+t*(a+34),k*20.3+t*(b-k*20.3),97.8,101.2,1.45);
    stiffeners.push(M.hull([rib,cyl(a,b,97.8,101.2,1.45)]),
      rotate(rect(-14.1,17,k>0?7.35:-10.25,k>0?10.25:-7.35,97.8,101.2),angle));
  }
  return cut(union(...baseParts,...stiffeners),...holes);
}
function centerScrew(k,yaw){
  // 4 mm plate + 1 mm spacer + 5.2 mm web. M3 x 14, nut on shell side.
  return rotate(union(cyl(0,3.5*k,99.35,101,2.85),cyl(0,3.5*k,100.99,115,1.5)),yaw);
}
const centerNut=(k,yaw)=>rotate(nut(0,k*3.5,111.2),yaw);
const outerScrew=k=>union(cyl(0,k*3.5,133.6,135.25,2.85),cyl(0,k*3.5,123.6,133.61,1.5));
const outerNut=k=>nut(0,k*3.5,124.4);
const tailSlots=[[0,0,20.4],[-8,10,9.9],[-8,-10,9.9]];
const solder=tailSlots.map(([x,y,w])=>box(x,y,-2.2,w,2.4,1.8));
const rawCarrier=original[163];
const carrier=checkMesh(cut(rawCarrier,...tailSlots.map(([x,y,w])=>
  box(x,y,-2.05,w+1.6,4,4))),'PCB4 carrier relief');
assert(carrier.volume()>.94*rawCarrier.volume());
const carrierMargin=Math.min(...solder.map(p=>p.minGap(carrier,3)));
assert(carrierMargin>.79);
const legacyMargin=Math.min(...solder.map(p=>p.minGap(rawCarrier,3)));
assert(legacyMargin>.19&&legacyMargin<.20);
console.log('PCB4 solder gap',legacyMargin,carrierMargin,'removed',rawCarrier.volume()-carrier.volume());
// Nominal bodies and holes only. Threaded interfaces are clearance envelopes.
function legacy(){
  const dx=13/133.1,dy=-9.3/133.1;
  return sides.map(k=>{
    const washer=cut(cyl(0,0,0,2,3.6,40),cyl(0,0,-1,3,2.05,40))
      .warp(v=>{v[2]*=1-(dx*v[0]+k*dy*v[1])/2;})
      .translate([-21+4*dx,k*(11+4*dy),105]);
    const plate=washer.intersect(original[75]).volume(), holder=washer.intersect(original[72]).volume();
    assert(plate>5&&holder>3);
    return {side:k,spacer_mm3:digits(plate),holder_mm3:digits(holder)};
  });
}
function maxRadius(part){
  const m=part.getMesh();let d=0;
  for(let i=0;i<m.vertProperties.length;i+=m.numProp)
    d=Math.max(d,Math.hypot(...m.vertProperties.slice(i,i+3)));
  return d;
}
function checkMesh(p,label){
  assert(p.status()==='NoError'&&p.volume()>0&&p.decompose().length===1,label);
  return p;
}

function separation(a,b,scope,limit=10){
  if(a.boundingBox().min.some((v,i)=>v>=b.boundingBox().max[i]+limit||a.boundingBox().max[i]+limit<=b.boundingBox().min[i]))return limit;
  const gap=a.minGap(b,limit);
  assert(Number.isFinite(gap),scope);
  if(gap<.0002){
    const v=a.intersect(b).volume();
    assert(Math.abs(v)<.0005,scope+' overlap '+v.toFixed(4)+' mm3');
  }
  return gap;
}
function makeParts(yaw){
  const items=[];
  function add(name,body,bond=[],color=[.07,.42,.57]){
    items.push({name,body:checkMesh(body,name),bond,color});
  }
  const steel=[.47,.56,.62],brass=[.73,.5,.17];
  add('壳内横梁',bridge(yaw),[72,75]);
  for(const k of sides){
    const t=k===1?'左':'右';
    add(t+'下转接块',foot(k),[6,160]);
    add(t+'直套管',sleeve(k),[6],brass);
    add(t+'上拉杆',shank(k),[],steel);
    add(t+'下短螺钉',lowerBolt(k),[160],steel);
    add(t+'上侧装螺母',topTrap(k),[],brass);
    add(t+'下侧装螺母',baseTrap(k),[],brass);
    add(t+'横梁顶螺母',clipNut(k),[],brass);
    add(t+'内磁座螺钉',centerScrew(k,yaw),[],steel);
    add(t+'内磁座螺母',centerNut(k,yaw),[72],brass);
    add(t+'外磁座螺钉',rotate(outerScrew(k),yaw),[67],steel);
    add(t+'外磁座螺母',rotate(outerNut(k),yaw),[69],brass);
  }
  return items;
}
function validate(yaw){
  const parts=makeParts(yaw);
  const rotateSet=new Set([...ids(24,62),67,...ids(69,75)]);
  const fixed=original.flatMap((p,i)=>[20,21,22,23,68].includes(i)||model[i].shell?[]:
    [{id:i,body:i===163?carrier:rotateSet.has(i)?rotate(p,yaw):p,name:model[i].name}]);
  const contacts=[],lowest=[];
  for(const [i,p] of parts.entries()){
    const shell=p.name.includes('外磁座')?p.body.boundingBox().min[2]-120:118-maxRadius(p.body);
    assert(shell>.5,p.name+' to shell '+shell);
    const close=[];
    for(const q of [...fixed,...parts.slice(0,i)]){
      const name=p.name+' / '+q.name;
      const gap=separation(p.body,q.body,name,6);
      if(gap<.0002&&q.id!==undefined){
        assert(p.bond.includes(q.id),name+' unintended contact');
        contacts.push(name);
      }
      if(gap<=2.5)close.push([q.name,digits(gap)]);
    }
    lowest.push({part:p.name,shell_mm:digits(shell),near_mm:close});
  }
  assert.equal(contacts.length,15);
  return {parts,fixed,lowest,contacts};
}
const variants=[0,-22.5].map(yaw=>({yaw,...validate(yaw)}));
function nearest(input,obstacles,ignore=[],limit=6){
  const hits=[];
  for(const [i,p] of input.entries())for(const q of obstacles){
    if(ignore.includes(q.id))continue;
    const v=p.minGap(q.body,limit+1);
    if(v<=limit)hits.push([q.name,i,digits(v),v<.0002?digits(p.intersect(q.body).volume()):0]);
  }
  return hits.sort((a,b)=>a[2]-b[2]);
}
function track(part,start,end){
  return M.hull([part.translate(start),part.translate(end)]);
}
function tests(v){
  const omit=[131,132,133,134,135,148,149,150,151,164,165,169,171,176,178];
  const obstacles=[...v.fixed.filter(p=>model[p.id].g!==3),...v.parts.filter(p=>!p.name.includes("外磁座")),...v.rear.objects];
  const tab=original[132];
  const loose=[original[131],tab,original[133],original[134],original[135],...solder];
  const stages=[[0,0,0],[0,0,18],[11,0,18],[11,36,18],[11,36,180]];
  const path_mm=[];
  function audit(a,label,allow=[],min=0){
    for(const [part,index,gap,volume] of a){
      assert(Math.abs(volume)<.0005,label+' intersects '+part+' #'+index+' '+volume);
      assert(allow.includes(part)||gap>=min,label+' near '+part+' '+gap);
    }
    return a.find(r=>!allow.includes(r[0]))?.slice(0,3)||null;
  }
  for(let i=1;i<stages.length;i++){
    const sweep=loose.map(item=>track(item,stages[i-1],stages[i]));
    const hits=nearest(sweep,obstacles,omit,10);
    path_mm.push({end:stages[i],nearest:audit(hits,'PCB4 route '+i,[],i===1?0:1),
                  excluding_board_support:audit(hits,'solder '+i,i===1?['Encoder adapter carrier']:[],1)});
    if(i===1){
      assert(hits[0][0]==='Encoder adapter carrier'&&hits[0][1]===0);
      assert(hits.filter(([,j])=>j>0).every(([,j,gap])=>gap>.18));
      path_mm.at(-1).min_tail_to_carrier_mm=hits.find(([,j])=>j>=5)[2];
    }
  }
  for(const k of sides){
    const a=topTrap(k),b=baseTrap(k);
    const nuts=[a,b].map(n=>track(n,[0,0,0],[0,k*15,0]));
    audit(nearest(nuts,[{body:foot(k),name:'foot'}],[],3),'trap loading');
  }
  const maximum=box(-19,0,-51.8,65,32,25);
  const max_pack=audit(nearest([maximum],v.parts,[],3),'pack',[],.6);
  const prior=nearest(loose.map(p=>track(p,[11,32,18],[11,32,180])),obstacles,omit,10);
  const str=[];for(const x of [-42,-21]){
    const rib=(u,y,z)=>box(u,y,z,10,1,.1);
    str.push(box(x,0,-68.55,10,43,1),box(x-(x===-42?1.7:0),0,-38.8,10,33,1));
    for(const k of sides){
      const rear=x===-42,dx=rear?-1.7:0;
      str.push(M.hull([rib(x,k*21.1,-68.55),rib(x,k*21.1,-65)]),
        M.hull([rib(x,k*21.1,-65),rib(x+dx,k*19.65,-59.3)]),
        M.hull([rib(x+dx,k*19.65,-59.3),rib(x+dx,k*16.5,-38.8)]));
    }
  }
  const strap=audit(nearest(str,[...v.parts,...v.fixed,...v.rear.objects],[],2),'strap',[],.04);
  const strap_mast=audit(nearest(str,v.parts,[],2),'strap anchors',[],.5);
  audit(nearest(str,[{body:maximum,name:'pack'}],[],1),'strap routing');
  const tools=[];
  for(const k of sides){
    const t=k===1?'左':'右';
    const socket=cyl(-34,20.3*k,105.1,156,5.2);
    const driver=cyl(-31,21*k,-110,-70.9,2.6);
    const socketGap=audit(nearest([socket],obstacles.filter(p=>p.name!==t+'上拉杆'&&p.name!==t+'横梁顶螺母'),[],8),
      'socket',['壳内横梁'],.5);
    const driverGap=audit(nearest([driver],obstacles.filter(p=>p.name!==t+'下短螺钉'),[],8),'driver',[],.5);
    tools.push({side:t,socketGap,driverGap});
  }
  const prior_route=audit(prior,'prior 32 mm');
  console.log(v.yaw,'degrees, PCB4 path min gaps mm',path_mm.map(d=>d.nearest[2]),'tail',path_mm[0].min_tail_to_carrier_mm);
  return {max_pack,strap,strap_mast,path_mm,prior_route,tools};
}
for(const v of variants){
  v.rear=retainers(v);
  v.audit={...tests(v),rear:v.rear.choices,core:coreTests(v)};
}

const floor=digits(-4.05-rawCarrier.boundingBox().min[2]);
assert(floor>=2.80);
const legacyComponentContact=legacy();
function checkRotated(v){
  const changed=v.fixed.filter(q=>q.id>=69&&q.id<=75||q.id===67||q.id>=24&&q.id<=62);
  const stay=v.fixed.filter(p=>!changed.includes(p));
  let minimum=null;
  for(const q of changed)for(const other of stay){
    const d=separation(q.body,other.body,q.name+' / '+other.name,25);
    if(!minimum||d<minimum.mm)minimum={a:q.name,b:other.name,mm:d};
  }
  assert(minimum.mm>2);
  return {...minimum,mm:digits(minimum.mm),cappedAt_mm:25};
}
function verifyInterfaces(v){
  const ma=v.parts;
  const lines=[];
  for(const k of [1,12]){
    const expectTouch=[[0,k+6],[0,k+1],[0,k+7],[k,k+4],[k,k+5]];
    for(const [x,y] of expectTouch){
      assert(ma[x].body.minGap(ma[y].body,1)<.0002,ma[x].name+' '+ma[y].name);
      lines.push([ma[x].name,ma[y].name]);
    }
  }
  return lines;
}
for(const v of variants){
  v.audit.fixedRemote=checkRotated(v);
  v.audit.bearing=verifyInterfaces(v);
}
console.log('Remaining local thickness',floor,'legacy',legacyComponentContact);
// Test only material actually removed. The centre of the carrier is a window.
const pocket=rawCarrier.subtract(carrier);
const bottom=rawCarrier.boundingBox().min[2];
const under=M.extrude(pocket.project(),-4.05-bottom).translate([0,0,bottom]);
assert(under.volume()>0);
assert(Math.abs(under.subtract(carrier).volume())<.001,'relief reaches other holes');
// Same print axis and same bore, flat-to-flat nut slot and wall as a lower block.
const gauge=cut(rect(-4,4,-4.5,4.5,0,8),cyl(0,0,-1,9,1.72),
  rect(-2.95,2.95,-5,5,2.65,5.35));
const headTrial=trialHead();
const solidFiles=[
  ['走带试片',headTrial.coupon,[0,0,0]],
  ['头部穿带底板',headTrial.deck,[0,0,0]],
  ['孔槽试片',gauge,[-90,0,0]],
  ['右转接块',variants[0].parts[1].body,[90,0,0]],
  ['左转接块',variants[0].parts[12].body,[-90,0,0]],
  ['直装横梁',variants[0].parts[0].body,[180,0,0]],
  ['半档横梁',variants[1].parts[0].body,[180,0,0]],
  ['PCB4留槽托架',carrier,[0,0,0]]
];

const pending=new Map(),manifest={};
for(const [label,p,turn] of solidFiles){
  const oriented=p.rotate(turn).simplify(.001),a=oriented.boundingBox();
  const v=checkMesh(oriented.translate(a.min.map(x=>-x)),label);
  const {data,count}=stl(v,label);
  assert(Math.abs(v.volume()-p.volume())/p.volume()<.0001,label+' simplified too far');
  const file=label+'.stl';
  manifest[file]={sha256:sha(data),faces:count,dimensions_mm:v.boundingBox().max.map(digits),
    volume_mm3:digits(v.volume()),rotationX:turn[0],rotatedOrigin_mm:a.min.map(digits)};
  pending.set(file,data);
}
console.log('STL triangles',Object.values(manifest).map(v=>v.faces));

function viewData(v){
  const objects=[];
  let next=180;
  function add({name,body,color},id,g){
    const {pos,indices}=triangles(body.simplify(.001));
    objects.push({id,g,label:name,name,color,pos:pos.map(digits),indices});
  }
  for(const [i,p] of v.parts.entries()){
    const key={0:68,1:20,2:21,12:22,13:23}[i]??next++;
    add(p,key,p.name.includes('外磁座')?3:2);
  }
  add({body:carrier,name:'PCB4 留槽托架',color:[.07,.42,.57]},163,11);
  assert.equal(next,198);
  function headAdd(name,body,color,id=next++){add({name,body:rotate(body,v.yaw),color},id,3)}
  headAdd('穿带底板',headTrial.deck,[.15,.38,.55],67);
  headTrial.strip.forEach((p,i)=>headAdd((i?'前':'后')+'绑带 · 单层',p,[.12,.85,.68]));
  headTrial.heads.forEach((p,i)=>headAdd('MH'+(i+1)+' 底部螺钉',p,[.70,.69,.51]));
  headAdd('绝缘垫 · 两条',headTrial.supports,[.80,.73,.43]);
  headTrial.ends.forEach((p,i)=>headAdd((i?'前':'后')+'带端可用占位',p,[.47,.57,.66]));
  assert.equal(next,207);
  for(const p of headTrial.caster.replacement)headAdd(p.name,p.body,[.12,.28,.35],p.id);
  for(const p of headTrial.caster.bolts)headAdd(p.name,p.body,p.name.includes('套管')?[.70,.43,.17]:[.53,.63,.71]);
  assert.equal(next,225);
  for(const p of headTrial.bottom.tails)headAdd(p.name,p.body,[.74,.62,.35]);
  assert.equal(next,229);
  for(const q of v.rear.objects)add({...q,color:[.61,.55,.37]},next++,2);
  assert.equal(next,233);
  return {yaw:v.yaw,objects};
}
const views={baseSHA256:sha(source),path:[[0,0,0],...variants[0].audit.path_mm.map(p=>p.end)],core:variants[0].audit.core.stages,straight:viewData(variants[0]),half:viewData(variants[1])};
const json=(data,spaces=0)=>Buffer.from(JSON.stringify(data,null,spaces)+'\n','utf8');
const viewFile=json(views);
pending.set('试装网格.json',viewFile);
const report={
  purpose:'240 × 2 mm 断电几何试装。螺纹按间隙圆柱，磁力、载荷、变形、温升、滚动与实物公差未验证。',
  inputSHA256:sha(source),viewerSHA256:sha(viewFile),manifold:version,stl:manifest,
  legacyWasherOverlap:legacyComponentContact,head:headTrial.audit,
  printedCarrier:{marginBefore_mm:digits(legacyMargin),marginAfter_mm:digits(carrierMargin),
    floor_mm:floor,removed_mm3:digits(pocket.volume()),tailBoxes:tailSlots},
  trials:variants.map(({yaw,contacts,lowest,audit})=>({yaw,contacts,lowest,audit})),
};
pending.set('复核.json',json(report,2));
if(process.argv.includes('--write')){
  fs.mkdirSync(out,{recursive:true});
  for(const [name,data] of pending)fs.writeFileSync(path.join(out,name),data);
}
for(const [name,data] of pending)assert(data.equals(read(path.join(out,name))),'out of date: '+name);
console.log('Verified',pending.size,'files',sha(viewFile).slice(0,12));

function trialHead(){
  const old=original[67],holder=original[69];
  const beams=[-7.5,7.5];
  const channels=beams.map(x=>box(x,0,133.4,7,27.2,1.2));
  const deck=checkMesh(cut(old,...channels),'grooved deck');
  const skins=[132.4,134.4].map(z=>box(0,0,z,40,24,.8));
  for(const skin of skins)assert(Math.abs(old.intersect(skin).volume()-deck.intersect(skin).volume())<.0001);
  function route(x,width,thickness,z){
    const bottom=box(x,0,z,width,27+thickness,thickness);
    const upper=box(x,-1,143.6+thickness/2,width,22+thickness,thickness);
    const legs=[];
    for(const k of sides){
      const toes=y=>box(x,y,143.6+thickness/2,width,thickness,thickness);
      const under=box(x,k*13.5,z,width,thickness,thickness);
      const top=box(x,k*13.5,135.2,width,thickness,thickness);
      legs.push(M.hull([under,top]),M.hull([top,toes(-1+k*(11+thickness/2))]));
    }
    return union(bottom,upper,...legs);
  }
  const oldPath=[-7.5,6.5].map(x=>route(x,8,.5,131.75));
  const strip=beams.map(x=>checkMesh(route(x,6,.5,133.40),'strip'));
  const contact=oldPath.map(p=>digits(p.intersect(holder).volume()));
  const head=[...variants[0].fixed.filter(p=>p.id!==67&&model[p.id].g===3),...variants[0].parts.filter(p=>p.name.includes('外磁座'))];
  const supports=union(rect(-18,-4,-11.7,9.9,134.8,135.6),rect(4,16,-11.7,9.9,134.8,135.6));
  // Reserve the free ends on the -Y side. No extra thickness on top.
  const ends=beams.map(x=>box(x,-13.8,139,6.2,2.6,5.8));
  const headGaps=nearest(strip,[...head,{name:'deck',body:deck},{name:'liner',body:supports}],[],2);
  assert(headGaps.every(([name,i,gap,volume])=>Math.abs(volume)<.001&&(name==='Head cell envelope'||gap>=.34)));
  assert(contact.every(overlap=>overlap>38));
  for(const [name,,gap,vol] of nearest([deck,supports],head,[],1))
    assert(Math.abs(vol)<.001,name+' deck overlap');
  const heads=[39,40,41,42].map(i=>{const [x,y]=model[i].center;
    return union(cyl(x,y,130.5,132,2.4),cyl(x,y,131.99,138,1.25));
  });
  const underPCB=nearest(heads,[{name:'deck',body:deck},...head],[],.8);
  assert(underPCB.every(([name,i,gap,v])=>Math.abs(v)<.001&&
        (name==='deck'||name.includes('standoff')||gap>=.15)));
  const endGaps=nearest(ends,[...head,{name:'deck',body:deck}],[],4);
  assert(endGaps.every(([name,i,gap])=>gap>=.49));
  const drivers=[39,40,41,42].map(i=>{const [x,y]=model[i].center;return cyl(x,y,105,130.51,1.5)});
  const driverGaps=nearest(drivers,head,[],3);
  assert(driverGaps.every(([,i,gap])=>gap>.6));
  const screwLimits=nearest([supports],head.filter(p=>p.name.includes('外磁座')),[],3);
  assert(screwLimits.every(([,i,gap])=>gap>=1.1));
  const coupon=cut(rect(-6,6,-16,16,0,2.8),rect(-3.5,3.5,-13.6,13.6,.8,2),
    ...sides.map(k=>box(0,k*13.5,1.4,9.5,2.2,4)));
  const caster=casterMount([...head,...[...strip,...ends,supports,...heads].map((body,j)=>({body,name:'head item '+j}))],deck);
  const bottom=underside(deck,head,caster,supports,ends,strip,heads);
  return {deck,strip,heads,ends,supports,coupon,caster,bottom,audit:{bottom:bottom.report,caster:caster.candidates,contact,headGaps,screwLimits,underPCB,endGaps,driverGaps,
    deltaVolume_mm3:digits(deck.volume()-old.volume())}};
}


function casterMount(head,deck){
  // Work on the fixture datum. Match manufacturer thickness at z=10.1.
  // The nominal cup in the drawing is only a bound. Local fastener space
  // is checked separately on the exact STEP source, never inferred from it.
  const step=JSON.parse(read(path.join(out,'滚珠座复核.json')));
  assert.equal(step.stepSHA256,'859916355cb72f3a018573e6979bdb4892d103816774da0d846ffe501fe42fd8');
  const sine=26/120,cosine=Math.sqrt(1-sine*sine);
  const tilt=Math.asin(sine)*180/Math.PI;
  const datum=step.dimensions.nominalShoulder;
  const hi=134.8/cosine+3.1;
  const bolts=[],replacement=[],candidates=[];
  const refs=[...head.filter(p=>![25,26,30,31,35,36].includes(p.id)),
    {name:'tape deck',body:deck}];
  const check=(item,items,label)=>{
    const hits=nearest([item],items,[],3);
    for(const [n,,d,volume] of hits)assert(Math.abs(volume)<.0005,label+' '+n+' '+d+' volume '+volume);
    return hits;
  };
  for(const i of [0,1,2]){
    const pose=p=>p.rotate([0,tilt,120*i]);
    const flange=pose(cut(box(0,0,120+(datum+10.1)/2,12.065,19.05,10.1-datum),
      ...sides.map(k=>cyl(0,6.731*k,128,131,1.143))));
    // Mask out local screw slots in the illustrated cylindrical housing.
    const cup=pose(cut(cyl(0,0,121.5,120+datum,6.0325),
      cyl(0,0,121,130,4.8625),...sides.flatMap(k=>[cyl(0,6.731*k,121,129,1.765),
        cyl(0,6.731*k,121,120+datum-4.97,2.10)])));
    replacement.push({body:flange,id:25+i*5,name:'法兰孔示意 '+(i+1)},
      {body:cup,id:26+i*5,name:'滚珠座简图 '+(i+1)});
    for(const k of sides){
      const y=6.75*k,base=120+datum;
      const tag=(i+1)+(k>0?' B':' A');
      const screw=(radius,length,rise)=>pose(union(cyl(0,y,base-rise-2,base-rise,radius),
        cyl(0,y,base-rise-.01,base+length-rise,1)));
      const sleeve=pose(cut(cyl(0,y,base-5,base,1.5),cyl(0,y,base-5.1,base+.1,1.1)));
      const m2=pose(cut(cyl(0,y,hi,hi+1.6,4/Math.sqrt(3),6),cyl(0,y,hi-1,hi+2,1.03)));
      const socket=pose(cyl(0,y,hi+.1,175,3));
      const wrench=pose(cyl(0,y,98,base-1.99,1.08));
      const a=screw(1.5,16,0),b=screw(1.9,20,5);
      const bodyChecks=[...refs,...replacement,...bolts];
      const upper=check(socket,bodyChecks.filter(q=>q.id!==43&&!(q.id>=45&&q.id<=62)),'upper');
      const lower=check(wrench,bodyChecks,'lower');
      const close=[a,b,sleeve,m2].map((part,j)=>check(part,bodyChecks,tag+' '+j).slice(0,6));
      for(const [x,y] of [[a,m2],[b,m2],[sleeve,b],[sleeve,m2]])separation(x,y,'mating');
      bolts.push({body:b,name:'滚珠 '+tag+' 螺钉'},{body:sleeve,name:'滚珠 '+tag+' 套管'},
        {body:m2,name:'滚珠 '+tag+' 螺母'});
      candidates.push({tag,upper,lower,close});
    }
  }
  return {candidates,bolts,replacement};
}

function underside(deck,head,caster,supports,ends,strip,heads){
  const map=JSON.parse(read(path.join(out,'板底焊点.json')));
  assert.equal(map.probe,'3154caa1a9bd91911b1a1cbf4035d5eb3e09e7028ea3d6bb1a32acbb77197f77');
  const labels=['J1','J201','J202','J203','J301','R206'];
  const tails=[],byGroup={};
  const obstacles=[...head.filter(q=>![25,26,30,31,35,36,43,45,46].includes(q.id)),
    {name:'deck',body:deck},{name:'liner',body:supports},...caster.bolts,...caster.replacement,
    ...strip.map((body,i)=>({name:'strap '+(i+1),body})),...ends.map((body,i)=>({name:'ends '+(i+1),body})),
    ...heads.map((body,i)=>({name:'post '+(i+1),body}))];
  const heights=[2.2,2.2,2.2,2.2,2.2,1];
  for(const [j,group] of labels.entries()){
    const pads=Object.entries(map.pins).filter(([k])=>k.startsWith(group+'_'));
    const height=heights[j],z=144.8;
    const solids=pads.map(([,p])=>p.shape==='C'?cyl(p.x,p.y,z-height,z,p.w/2+.15):
      box(p.x,p.y,z-height/2,p.w+.3,p.h+.3,height));
    const p=group==='R206'?M.hull(solids):union(...solids);
    const near=nearest([p],obstacles,[],12);
    assert(near.length);
    if(j>1)assert(near.every(([,i,gap])=>gap>.2),group+JSON.stringify(near));
    byGroup[group]={height,near:near.slice(0,6)};
    const v=near.filter(([,i,gap,overlap])=>Math.abs(overlap)>.001);
    if(j<2)assert(v.length);
    else tails.push({name:group+' 背面包络',body:p});
  }
  const copper=Object.entries(map.pins).filter(([n])=>n.startsWith('J201_')).map(([,p])=>
    box(p.x,p.y,144.8-(3.4-1.6062)/2,.64,.64,3.4-1.6062));
  const pinTest=nearest(copper,obstacles,[],1.8);
  const raisedPins=nearest(copper.map(p=>p.translate([0,0,2])),obstacles,[],2.5);
  assert(pinTest[0][0]==='strap 2'&&pinTest[0][1]===0&&pinTest[0][3]>.29);
  assert(raisedPins[0][2]>.9&&raisedPins[0][2]<.92);
  console.log('Assumed tails and R206',Object.entries(byGroup).map(([k,v])=>[k,v.near[0]]),pinTest);
  return {tails,report:{byGroup,pinTest,raisedPins}};
}

function retainers(v){
  const obstacles=[...v.fixed,...v.parts];
  const top=-26.8969;
  const choices=[],objects=[];
  for(const k of sides){
    const label=k>0?'左':'右';
    const bolt=union(cyl(-42,22.4*k,top-12,top+.01,1.5),cyl(-42,22.4*k,top,top+1.65,2.85));
    const bottom=flatNut(-42,k*22.4,-36.9);
    const tool=cyl(-42,k*22.4,top+1.55,145,1.7);
    const spanner=cyl(-42,k*22.4,-87,-34.6,3.8);
    const assembled=nearest([bolt,bottom],obstacles,[],2);
    assert(assembled.every(x=>Math.abs(x[3])<.0005),'rear clip fastener collision');
    const removed=[160,143,144,4,5,136,137,138,139,140,141,142,76,77,78,79];
    const subassembly=nearest([tool,spanner],obstacles,removed,2);
    assert(subassembly.every(q=>Math.abs(q[3])<.0005),'rear clip tool blocked');
    const blocked=nearest([tool,spanner],obstacles,[],1).filter(q=>q[3]>.0005);
    assert(blocked.some(t=>t[0]==='Lower battery tray'));
    separation(bolt,bottom,'rear retainer');
    choices.push({assembled,subassembly,blocked});
    objects.push({name:label+'后压片 M3',body:bolt},{name:label+'后压片螺母',body:bottom});
  }
  return {choices,objects};
}
function coreTests(v){
  const parked=[19,131,132,133,134,135,148,149,150,151,164,165,169,171,176,178];
  const obstacles=[...v.fixed.filter(p=>model[p.id].g!==3),...v.parts.filter(p=>!p.name.includes("外磁座")),...v.rear.objects];
  const module=box(-15,.6,-22.2969,38.5,20.5,10.5);
  function path(stages,omit=parked,part=module){
    return stages.slice(1).map((p,i)=>nearest([track(part,stages[i],p)],obstacles,omit,10).slice(0,3));
  }
  const prior=[[0,0,0],[0,0,8],[-22,0,8],[-22,0,35]];
  const legacy=path([...prior,[-22,0,53]]);
  const alternate=[...prior,[13,0,35],[13,41,35],[13,41,170]];
  const route=path(alternate);
  const leaveAll=path(prior.slice(0,2),[19])[0];
  const tab=path(prior,parked.filter(j=>j!==132)).at(-1);
  const rise=path([[0,0,0],[0,0,15]])[0];
  const bigger=path([[0,0,0],[0,0,0]],parked,box(-15,.6,-19.2969,50.5,30.5,16.5))[0];
  assert(leaveAll.some(q=>q[3]>0)&&tab.some(q=>q[3]>0)&&rise.some(q=>q[3]>0));
  assert(legacy.at(-1).filter(q=>q[3]>1&&q[0].includes('J401')).length===2);
  assert(bigger.some(q=>q[3]>1));
  assert(route.every((arr,k)=>arr[0][2]>(k===0?.55:1.4)));
  return {stages:alternate,route,leaveAll,tab,rise,bigger,legacy};
}

// Optional low-load mounts. Preserve the 25 mm pitch of the pull fixture,
// the original web height and existing deck, shim and M3 bolts. Units mm.
function lightMount(inside){
  const H=inside?9.2:10.8;
  const structure=union(rect(-7,7,-7.5,7.5,0,H),
    ...sides.map(k=>box(k*12.5,0,H/2,13.4,13.4,H)));
  // Open nut recesses on the flat print face. Flat spacing 5.9 mm.
  const holes=sides.flatMap(k=>[
    rect(k*12.5-5.3,k*12.5+5.3,-5.3,5.3,1,H+1),
    cyl(0,k*3.5,-1,H+1,1.72),
    cyl(0,k*3.5,-1,H-5.2,5.9/Math.sqrt(3),6)
  ]);
  const body=checkMesh(cut(structure,...holes),'small pocket housing');
  const place=q=>inside?q.rotate([180,0,0]).translate([0,0,115.2]):q.translate([0,0,121.2]);
  const thickness=H-3.6,cap=checkMesh(cut(rect(-5,5,-5,5,0,thickness),
                  cyl(0,0,-1,thickness+1,1.6)),'spacer');
  const name=inside?'壳内':'壳外',id=inside?72:69,g=inside?2:3;
  const placed=[{name:name+'小磁座',body:place(body),id,g,color:[.05,.52,.54]}];
  for(const [j,k] of sides.entries()){
    const label=name+(k>0?'前':'后');
    const closed=box(k*12.5,0,2,10,10,2);
    const pad=box(k*12.5,0,3.3,9.5,9.5,.6);
    const plug=cap.translate([k*12.5,0,3.6]);
    const maxBlank=box(k*12.5,0,2.05,10.1,10.1,2.1);
    const swept=track(maxBlank,[0,0,0],[0,0,H]);
    assert(separation(body,swept,'dummy from open face')<.0001);
    assert(separation(body,track(plug,[0,0,0],[0,0,H]),'insert')>.28);
    assert(separation(plug,maxBlank,'max rigid face',2)>.49);
    const color=k===1?[1,.47,.11]:[.19,.38,.92];
    placed.push({name:label+' 10×10×2 假块',body:place(closed),id:id+j+1,g,color},
      {name:label+' 缓冲片',body:place(pad),id:(inside?237:233)+j*2,g,color:[.87,.8,.47]},
      {name:label+' 限位塞',body:place(plug),id:(inside?238:234)+j*2,g,color:[.57,.77,.63]});
    const head=nut(0,k*3.5,H-7.6);
    const push=track(head,[0,0,0],[0,0,-H]);
    assert(separation(body,push,'nut loading')<.0001);
  }
  return {body,cap,placed,H,name};
}
function lightChecks(v,all){
  const retained=A.trial(model,views,v.yaw===0?'straight':'half');
  const fixed=retained.filter(q=>!q.shell&&!(q.id>=69&&q.id<=74)).map(q=>{
    const solid=new M(new Mesh({numProp:3,vertProperties:q.pos,triVerts:q.indices}));
    assert(solid.status()==='NoError'&&solid.volume()>0,q.name);
    return {name:q.name,id:q.id,body:solid};
  });
  const additions=all.flatMap(a=>a.placed).sort((p,q)=>p.id-q.id)
      .map(q=>({...q,body:rotate(q.body,v.yaw)}));
  const report=[],objects=[];
  for(const [i,q] of additions.entries()){
    const hits=[];
    for(const r of [...fixed,...additions.slice(0,i)]){
      const gap=separation(q.body,r.body,q.name+' / '+r.name,2.2);
      if(gap<2)hits.push([r.id,r.name,digits(gap)]);
    }
    const inset=q.g===3?q.body.boundingBox().min[2]-120:118-maxRadius(q.body);
    assert(inset>=1,q.name+' '+inset);
    const {pos,indices}=triangles(q.body);
    objects.push({id:q.id,g:q.g,label:q.name,name:q.name,color:q.color,pos:pos.map(digits),indices});
    report.push({id:q.id,name:q.name,minShell_mm:digits(inset),near:hits});
  }
  const contacts=id=>report.find(q=>q.id===id).near.filter(k=>k[2]<.0001).map(k=>k[0]);
  for(const [id,required] of [[69,[67,188,197]],[72,[75,186,195]],[70,[69]],[71,[69]],
      [73,[72]],[74,[72]],[233,[70]],[234,[67,233]],[235,[71]],[236,[67,235]],
      [237,[73]],[238,[75,237]],[239,[74]],[240,[75,239]]]){
    assert.deepEqual(contacts(id),required,'unexpected interface '+id);
  }
  return {report,objects};
}
function makeLight(){
  const parts=[lightMount(false),lightMount(true)],stlInfo={},generated=new Map();
  function output(name,q){
    const data=stl(q,name);
    const file=name+'.stl',d=q.boundingBox();
    generated.set(file,data.data);
    stlInfo[file]={sha256:sha(data.data),faces:data.count,volume_mm3:digits(q.volume()),lo:d.min.map(digits),hi:d.max.map(digits)};
  }
  for(const q of parts){
    output(q.name+'小磁座',q.body);
    output(q.name+'限位塞',q.cap);
  }
  output('软垫厚度试片',rect(-4,4,-4,4,0,.6));
  output('无磁试块',rect(-5,5,-5,5,0,2));
  const a=lightChecks(variants[0],parts),b=lightChecks(variants[1],parts);
  const grid=json({reference:sha(viewFile),straight:a.objects,half:b.objects});
  const mass=Object.entries(stlInfo).slice(0,4).reduce((sum,[k,f])=>sum+f.volume_mm3*(k.includes('塞')?2:1),0);
  const doc={purpose:'仅作无电几何试装。模型含假块，不代表实测拉力或允许带动力。',
    pocket_mm:[10.6,10.6],pitch_mm:25,faceSeparation_mm:8,
    trialSolid_cm3:digits(mass/1000),stl:stlInfo,straight:a.report,half:b.report,viewer:sha(grid)};
  generated.set('方片网格.json',grid);
  generated.set('小磁座复核.json',json(doc,2));
  const target=path.join(structure,'小磁座试样');
  if(process.argv.includes('--write')){
    fs.mkdirSync(target,{recursive:true});
    for(const [file,data] of generated)fs.writeFileSync(path.join(target,file),data);
  }
  for(const [file,data] of generated)assert(data.equals(read(path.join(target,file))),file);
  console.log('Flat trial',doc.trialSolid_cm3,'cm3; CAD interfaces checked at both angles');
}
makeLight();
