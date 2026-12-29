/* One dry-fit spacer for a 24 x 22 x 20 mm inert test block, at either
 * existing station. The two straps and the cradle stay fixed. No load rating.
 * Local X and Y are symmetric. Print on the continuous 1 mm face, ribs up. */
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {triangles,stl} from './mesh_export.mjs';

export function dualSpacer(setup){
  const {M,box,scan,obstacle,ties,strapX,midSpacer,properties,round,fit,inputs,version,publish}=setup;
  const name='后中两档20mm共用试配垫.stl',floor=-96.3,t=20;
  const positions={rear:-18.75,center:-11.75};
  const xs=[-9.45,-4.55,-2.45,2.45,4.55,9.45],wall=1.2,rib=1.6;
  const cap=M.union([box(0,0,.5,23.6,21.6,1),
    ...xs.map(x=>box(x,0,1.5,rib,21.6,3)),
    ...[-10.2,10.2].map(y=>box(0,y,1.5,22.8,wall,3))]);
  const volume=23.6*21.6+2*(xs.length*rib*(21.6-2*wall)+2*22.8*wall);
  assert(Math.abs(cap.volume()-volume)<.0001 && cap.decompose().length===1);
  const {data,count}=stl(cap,name),old=fit.find(q=>q.h===20);
  const report={inputs,version,name,sha256:createHash('sha256').update(data).digest('hex'),faces:count,
    physical_validation:false,power_approved:false,volume_mm3:round(cap.volume()),
    solid_grams:round(cap.volume()*.00127),rear_original_grams:old.grams,
    rib_centers_mm:xs,rib_width_mm:rib,wall_mm:wall,dimensions_mm:[23.6,21.6,3],strap_x_mm:strapX,
    stations:{}};
  assert(report.solid_grams<=old.grams);
  for(const [station,x] of Object.entries(positions)){
    const isMid=station==='center';
    const spacer=isMid?midSpacer:obstacle(78);
    const placed=cap.rotate([180,0,0]).translate([x,0,floor+23]);
    const steel=box(x,0,floor+t/2,24,22,t);
    const stack=M.union([steel,placed]);
    const envelope=box(x,0,floor+11.5,24,22,23);
    // Both fit inside the already checked 23 mm full block.
    assert(stack.subtract(envelope).volume()<.0001);
    const scratch=scan(stack,[77,78],5);
    assert(!scratch.some(row=>row.overlap_mm3>.0001));
    const g1=spacer.minGap(stack,5),g2=obstacle(79).minGap(stack,10);
    assert(g1>.099 && g2>.099);
    const at=properties(triangles(placed),station,placed).at;
    assert(Math.abs(at[0]-x)<1e-5&&Math.abs(at[1])<1e-5);
    assert(steel.minGap(placed,.5)<1e-5 && steel.intersect(placed).volume()<1e-6);
    // Verify a continuous column of rib material over the whole usable width,
    // directly beneath each strap, not only the two nominal contact surfaces.
    const columns=ties.map((tie,i)=>{
      const local=round(strapX[i]-x);
      assert(xs.includes(local));
      const column=box(strapX[i],0,floor+21.5,rib,21.6,3);
      assert(column.subtract(placed).volume()<.0001);
      assert(tie.intersect(stack).volume()<1e-5 && tie.minGap(placed,.1)<1e-5);
      return local;
    });
    report.stations[station]={at,block_center_mm:[x,0,floor+t/2],columns,
      spacer_gap_mm:round(Math.min(g1,g2)),touches_both_straps:true,scratch};
  }
  publish(name,data);
  publish('两档共用垫检查.json',JSON.stringify(report,null,2)+'\n');
  return report;
}
