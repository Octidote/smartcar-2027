/* A removable paper coupon for hand-push tests. No production STL/BOM changes. */
import assert from 'node:assert/strict';

export function reflectorTrial({inputs,version,parts,box,obstacle,scan,M,ties,midStock,midSpacer,round}){
  const strip={x:-25,y:0,top:-99.5,dx:14,dy:84,thickness:.5};
  const bond={dx:14,dy:24}, tolerance=1;
  const {x,y,top,dx,dy,thickness:h}=strip;
  const [x0,x1]=[x-dx/2,x+dx/2], b=dy/2;
  // The enlarged prism contains *every* pure translation in the square.
  // Do not infer the effect of curl, tilt or loose ties from this check.
  function check(t){
    const envelope=box(x,y,top-h/2,dx+2*t,dy+2*t,h);
    const contact=box(x,y,top+.05,bond.dx+2*t,bond.dy+2*t,.1);
    const supported=contact.intersect(obstacle(76)).volume();
    assert(Math.abs(supported-contact.volume())<1e-5,'Footprint touches a strap slot');
    const close=scan(envelope,[],16);
    const near=id=>close.find(o=>o.id===id).gap_mm;
    assert(near(76)===0 && close.every(e=>Math.abs(e.overlap_mm3)<.00001 && (e.id===76||e.gap_mm>0)));
    const radius=Math.hypot(Math.max(-x0,x1)+t,b+t,top-h);
    const vertical=box(x,y,(top-h-120)/2,dx+2*t,dy+2*t,120+top-h);
    assert(!scan(vertical,[],.1).length,'Blocked underside');
    const gap=shape=>round(shape.minGap(envelope,20));
    const g={xy_mm:t,inner_shell_mm:round(118-radius),cradle_area_mm2:bond.dx*bond.dy,
      straps_mm:gap(ties),tire_mm:Math.min(near(0),near(2)),rear_mount_mm:near(94),
      caster_mm:near(108),rear_stock_mm:near(77),center_stock_mm:gap(midStock),
      center_spacer_mm:gap(midSpacer),underneath_clear:true};
    assert(g.straps_mm>1.5&&g.inner_shell_mm>4&&g.tire_mm>11&&g.rear_mount_mm>5&&
      g.caster_mm>9&&g.rear_stock_mm>=3.19&&g.center_stock_mm>=3.19&&g.center_spacer_mm>=3.19);
    return g;
  }
  const front={x:52,y:0,top:-81.5,dx:14,dy:96,thickness:.5};
  const tongue={fold_x:14,reach:31,width:16,tab:14};
  function frontTrial(t){
    const {x,y,top,dx,dy,thickness:h}=front;
    const {fold_x:f,width:w,reach:l,tab:k}=tongue;
    assert.equal(f+l,x-dx/2);
    // 14 mm end folds DOWN against the cradle front face. Account for the
    // full folded height and up to 1 mm outward mounting error. No inward
    // translation past the rigid front face is possible.
    const bottom=top-h,plate=box(x,y,top-h/2,dx+2*t,dy+2*t,h+2*t);
    const stem=box(f+(l+t)/2,0,top-h/2,l+t,w+2*t,h+2*t);
    const tab=box(f+(h+t)/2,0,bottom+(h-k)/2,h+t,w+2*t,k+h+2*t);
    const contact=box(f-.05,0,bottom+(h-k)/2,.1,w+2*t,k+h+2*t);
    assert(Math.abs(contact.intersect(obstacle(76)).volume()-contact.volume())<1e-5);
    const env=M.union([plate,stem,tab]);
    const near=scan(env,[],16);
    assert(near[0].id===76 && near.every(a=>Math.abs(a.overlap_mm3)<.001 && (a.id===76||a.gap_mm>0)));
    const gap=id=>near.find(a=>a.id===id).gap_mm;
    const maxR=Math.max(Math.hypot(x+dx/2+t,dy/2+t,bottom-t),
      Math.hypot(f+h+t,w/2+t,bottom-k-t));
    // Body pitched by up to 15 degrees. The local "down" cone is widened
    // conservatively to a 2D wedge projected in X. Exclude the fixture itself.
    const depth=121+bottom+t,dxPitch=depth*Math.tan(Math.PI/12);
    const cone=M.hull([box(x,y,bottom+t,dx+2*t,dy+2*t,.002),
      box(x,y,-121,dx+2*t+2*dxPitch,dy+2*t,.002)]);
    assert(!scan(cone,[],.1).length);
    const a={xy_mm:t,z_mm:t,inner_shell_mm:round(118-maxR),tire_mm:Math.min(gap(0),gap(2)),
      screw_mm:gap(271),nut_mm:gap(272),straps_mm:round(env.minGap(ties,40)),
      mid_stock_mm:round(env.minGap(midStock,40)),mid_spacer_mm:round(env.minGap(midSpacer,40)),
      support_face_mm2:k*w,underneath_clear:true};
    assert(a.inner_shell_mm>4.4&&a.tire_mm>6&&a.nut_mm>3.8&&a.mid_stock_mm>6&&
      a.mid_spacer_mm>6&&a.screw_mm>3.9&&a.straps_mm>15);
    return a;
  }
  return {version,inputs,object_count:parts.length,physical_validation:false,strip,bond,
    front,tongue,front_checks:[frontTrial(0),frontTrial(tolerance)],
    datum:'C 14°, unpowered mock-up only, inner body XYZ in mm, positive X forward',
    envelope_checks:[check(0),check(tolerance)]};
}
